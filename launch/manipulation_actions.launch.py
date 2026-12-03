"""Unified manipulation action servers, with manual lifecycle/backend activation."""
import os
import subprocess

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue

from sura_manipulation_launch import DESCRIPTION_ARGUMENTS, RobotSettings


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    def enabled(name):
        return arg(name).lower() == "true"
    settings = RobotSettings(arg)
    namespace = settings.namespace
    bimanual = settings.layout == "dual"
    tip_offset = enabled("zip_tie_tip_offset") and bool(settings.arms)
    robot = {"robot_description_semantic": settings.description_parameter(semantic=True)}
    source_node = arg("robot_description_source_node").strip()
    if source_node:
        node_name = "/" + source_node.strip("/")
        document = yaml.safe_load(subprocess.check_output(
            ["ros2", "param", "dump", node_name], text=True,
            timeout=float(arg("robot_description_timeout")))) or {}
        parameters = document.get(node_name, document.get(node_name.strip("/"), {}))
        urdf = parameters.get("ros__parameters", {}).get("robot_description", "")
        if not isinstance(urdf, str) or not urdf.strip():
            raise RuntimeError(f"Missing robot_description on {node_name}")
        robot["robot_description"] = ParameterValue(urdf, value_type=str)
    else:
        robot["robot_description"] = settings.description_parameter()
    limits = settings.moveit_file("joint_limits_file")
    kinematics = settings.moveit_file("kinematics_file")
    common = {"robot_namespace": namespace, "moveit_namespace": arg("moveit_namespace"),
              "use_sim_time": enabled("use_sim_time"), "execution_backend": arg("execution_backend"),
              "arm_manager_namespace": settings.manager_namespace, "arm_topic_prefix": settings.arm_topic_prefix,
              "current_state_timeout": float(arg("current_state_timeout")),
              "planning_scene_publish_rate": float(arg("planning_scene_publish_rate"))}
    joint = dict(common, default_planning_time=float(arg("default_planning_time")),
                 default_goal_tolerance=float(arg("default_goal_tolerance")),
                 controller_wait_timeout=float(arg("controller_wait_timeout")),
                 execution_feedback_rate=float(arg("execution_feedback_rate")),
                 joint_states_topic=arg("joint_states_topic") or settings.joint_states_topic,
                 predefined_poses_file=arg("predefined_poses_file") or settings.config_path("predefined_poses"))
    if settings.arms and (enabled("launch_joint") or (bimanual and enabled("launch_bimanual_joint"))):
        joint.update(settings.joint_parameters())
    for name in ("left_task_action", "right_task_action"):
        if arg(name):
            joint[name] = arg(name)
    pipelines = [settings.moveit_file(name) for name in ("planning_pipelines_file", "ompl_planning_file")]
    actions = []
    marker_parameters = {"robot_namespace": namespace, "use_sim_time": enabled("use_sim_time")}
    marker_tools = {}
    facing_task_prefix = f"{settings.manager_topic}/task_priority/tasks"
    if tip_offset:
        pose_task = "right_pose" if bimanual else "left_pose"
        actions.append(Node(package="topic_tools", executable="relay",
            name="zip_tie_tip_offset", output="screen",
            arguments=[settings.topic("brida/tip_pose"), f"{settings.task(pose_task)}/offset"],
            parameters=[{"use_sim_time": enabled("use_sim_time")}]))
    if enabled("launch_marker_visualization"):
        actions.append(Node(package="sura_manipulation_actions",
            executable="manipulation_marker_visualization.py",
            namespace=namespace, output="screen",
            parameters=[{"use_sim_time": enabled("use_sim_time")}]))
    def server(executable, parameters):
        actions.append(LifecycleNode(package="sura_manipulation_actions", executable=executable,
            name=executable.replace("_action_server", "_lifecycle_action_server"),
            namespace="", output="screen", parameters=parameters))
    if settings.arms and enabled("launch_joint"):
        server("plan_joint_trajectory_action_server", [robot, *pipelines, limits, kinematics, joint])
    if bimanual and enabled("launch_bimanual_joint"):
        server("plan_bimanual_joint_trajectory_action_server", [robot, *pipelines, limits, kinematics,
            dict(joint, group_name=arg("bimanual_group_name") or settings.bimanual_group)])
    for flag, executable, config_arg, config_name, reference_key in (
        ("launch_cartesian", "plan_cartesian_trajectory_action_server", "cartesian_planner_config_file",
         "single_arm_cartesian_planner", "reference_frame"),
        ("launch_bimanual_cartesian", "plan_bimanual_cartesian_trajectory_action_server", "planner_config_file",
         "bimanual_cartesian_planner", "relative_reference_frame"),
    ):
        if not settings.arms or not enabled(flag) or (flag == "launch_bimanual_cartesian" and not bimanual):
            continue
        config = settings.planner_config(arg(config_arg) or settings.config_path(config_name))
        config.update(common)
        if flag == "launch_cartesian":
            if enabled("predictive_local_planner"):
                config["local_planner.enabled"] = True
            if tip_offset:
                config["local_planner.require_tip_offset"] = True
        config["planning.default_planning_time"] = float(arg("default_planning_time"))
        config["execution.controller_wait_timeout"] = float(arg("controller_wait_timeout"))
        config["execution.feedback_rate"] = float(arg("execution_feedback_rate"))
        for name, parameter in (("joint_states_topic", "joint_states_topic"),
            ("planning_scene_input_topic", "planning_scene_input_topic"), ("fixed_frame", "visualization.fixed_frame")):
            if arg(name):
                config[parameter] = arg(name)
        reference = arg("relative_reference_frame") if reference_key == "relative_reference_frame" else ""
        if reference or arg("reference_frame"):
            config[reference_key] = reference or arg("reference_frame")
        for side, arm in settings.arms.items():
            endpoint = arg(f"{side}_task_action")
            if endpoint and f"arms.{arm}.task_action" in config:
                config[f"arms.{arm}.task_action"] = endpoint
        mode = "bimanual" if flag == "launch_bimanual_cartesian" else "cartesian"
        if mode == "bimanual":
            pair = config.get("active_pair", config["pair_names"][0])
            selected = config[f"pairs.{pair}.arms"]
            pair_prefix = f"pairs.{pair}"
            manager = config.get(f"{pair_prefix}.task_manager_service", "")
            manager_suffix = "/controller_manager/list_controllers"
            controller_ns = (manager[:-len(manager_suffix)] if manager.endswith(manager_suffix)
                             else settings.manager_topic)
            facing_task_prefix = f"{controller_ns}/task_priority/tasks"
            facing_tasks_key = f"{pair_prefix}.facing_tasks"
            tasks = config.get(facing_tasks_key,
                               ["Facing_pointing", "Facing_roll", "Facing_distance", "Facing_max_distance"])
            if not tasks:
                # Humble launch cannot pass an empty list in an inline parameter dictionary.
                tasks = [config.get(f"{pair_prefix}.facing_task", "EndEffectors_Facing")]
            config[facing_tasks_key] = tasks
            facing_topic = f"{facing_task_prefix}/{tasks[0]}"
            marker_parameters["facing.offset_max_age"] = config.get("facing.offset_max_age", 0.5)
            for arm, side in zip(selected, ("left", "right")):
                offset = f"arms.{arm}.facing_offset_topic"
                marker_parameters[offset] = config.get(offset, f"{facing_topic}/{side}_offset")
                use_offset = f"arms.{arm}.facing_use_offset_topic"
                marker_parameters[use_offset] = f"{facing_topic}/{side}_use_offset"
        else:
            selected = config["arm_names"][:1]
        marker_parameters.update({
            f"{mode}.arm_names": selected,
            f"{mode}.tool_frames": [config[f"arms.{arm}.tip_frame"] for arm in selected],
            f"{mode}.reference_frame": config.get(reference_key,
                f"{namespace}/base_link".lstrip("/") if mode == "bimanual" else "world_ned"),
        })
        # Planning markers follow the controlled point of each pose task (use_offset): same topics as the planner.
        for arm in config["arm_names"]:
            marker_tools[arm] = config[f"arms.{arm}.tip_frame"]
            target_topic = config.get(f"arms.{arm}.pose_target_topic", "")
            if target_topic.endswith("/target"):
                task_topic = target_topic[:-len("/target")]
                marker_parameters[f"arms.{arm}.pose_offset_topic"] = config.get(
                    f"arms.{arm}.pose_offset_topic", task_topic + "/offset")
                marker_parameters[f"arms.{arm}.pose_use_offset_topic"] = task_topic + "/use_offset"
        server(executable, [robot, limits, kinematics, config])
    if bimanual and enabled("zip_tie_facing_offsets"):
        actions.append(Node(package="sura_manipulation_actions", executable="facing_offset_relay.py",
            name="zip_tie_facing_offsets", output="screen", parameters=[{
                "task_topic_prefix": facing_task_prefix,
                "tip_pose_topic": settings.topic("brida/tip_pose"),
                "head_insertion_pose_topic": settings.topic("brida/head_insertion_pose"),
                "insertion_shift": float(arg("facing_insertion_shift")),
                "use_sim_time": enabled("use_sim_time"),
            }]))
    if enabled("launch_planning_markers") and marker_tools:
        marker_parameters["arm_names"] = list(marker_tools)
        for arm, tool in marker_tools.items():
            marker_parameters[f"arms.{arm}.tip_frame"] = tool
        actions.append(Node(package="task_priority_kinematic_control_rqt", executable="planning_marker_server",
            name="planning_marker_server", output="screen", parameters=[marker_parameters]))
    if settings.arms and enabled("launch_hybrid"):
        if source_node:
            raise RuntimeError("Remote robot_description is supported by the unified action servers; "
                               "launch_hybrid must remain false.")
        arguments = dict(
            settings.description_arguments,
            robot_namespace=namespace, description_profile=arg("description_profile"),
            moveit_namespace=arg("moveit_namespace"), execution_backend=arg("execution_backend"),
            use_sim_time=arg("use_sim_time"), use_rviz="false",
            predefined_poses_file=joint["predefined_poses_file"], joint_states_topic=joint["joint_states_topic"])
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(settings.share, "launch", "manipulation_hybrid_planning_actions.launch.py")),
            launch_arguments=arguments.items()))
    if enabled("use_rviz"):
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2_manipulation", output="screen",
            arguments=["-d", arg("rviz_config_file") or settings.rviz_config("manipulation_planning.rviz")],
            parameters=[robot, limits, kinematics, {"use_sim_time": enabled("use_sim_time")}]))
    if enabled("use_rqt"):
        actions.append(Node(package="rqt_gui", executable="rqt_gui", output="screen",
            arguments=["--standalone", "task_priority_kinematic_control_rqt/TaskPriorityPanel"],
            parameters=[{"use_sim_time": enabled("use_sim_time")}]))
    return actions


def generate_launch_description():
    defaults = {
        **DESCRIPTION_ARGUMENTS,
        "robot_namespace": "cirtesub", "moveit_namespace": "moveit", "execution_backend": "controller",
        "predefined_poses_file": "", "planner_config_file": "",
        "predictive_local_planner": "false",
        "zip_tie_tip_offset": "false",
        "zip_tie_facing_offsets": "false",
        "facing_insertion_shift": "0.11",
        "cartesian_planner_config_file": "",
        "left_task_action": "", "right_task_action": "", "bimanual_group_name": "",
        "default_planning_time": "5.0", "default_goal_tolerance": "0.02", "controller_wait_timeout": "5.0",
        "execution_feedback_rate": "10.0", "current_state_timeout": "2.0", "planning_scene_publish_rate": "10.0",
        "reference_frame": "", "relative_reference_frame": "", "fixed_frame": "", "joint_states_topic": "", "planning_scene_input_topic": "",
        "robot_description_source_node": "", "robot_description_timeout": "10.0",
        "use_sim_time": "false", "use_rviz": "false", "use_rqt": "false",
        "rviz_config_file": "",
        "launch_joint": "true", "launch_bimanual_joint": "true", "launch_cartesian": "true", "launch_bimanual_cartesian": "true", "launch_hybrid": "false",
        "launch_marker_visualization": "true",
        "launch_planning_markers": "true",
    }
    return LaunchDescription([*[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
                              OpaqueFunction(function=_setup)])
