"""Unified manipulation action servers, with manual lifecycle/backend activation."""
import os
import subprocess
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def _render(value, namespace):
    if isinstance(value, str):
        if not namespace:
            value = value.replace("${robot_namespace}/", "")
        return value.replace("${robot_namespace}", namespace).replace("//", "/")
    if isinstance(value, dict):
        return {key: _render(item, namespace) for key, item in value.items()}
    if isinstance(value, list):
        return [_render(item, namespace) for item in value]
    return value


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    def enabled(name):
        return arg(name).lower() == "true"
    namespace = arg("robot_namespace").strip("/")
    prefix = f"/{namespace}" if namespace else ""
    share = get_package_share_directory("sura_manipulation_actions")
    moveit_share = get_package_share_directory(arg("moveit_config_package"))
    robot = {}
    for parameter, package, filename, arguments in (
        ("robot_description", "robot_description_package", "robot_description_file", "xacro_arguments"),
        ("robot_description_semantic", "robot_description_semantic_package", "robot_description_semantic_file", "srdf_xacro_arguments"),
    ):
        source_node = arg("robot_description_source_node").strip()
        if parameter == "robot_description" and source_node:
            node_name = "/" + source_node.strip("/")
            document = yaml.safe_load(subprocess.check_output(
                ["ros2", "param", "dump", node_name], text=True,
                timeout=float(arg("robot_description_timeout")))) or {}
            parameters = document.get(node_name, document.get(node_name.strip("/"), {}))
            urdf = parameters.get("ros__parameters", {}).get("robot_description", "")
            if not isinstance(urdf, str) or not urdf.strip():
                raise RuntimeError(f"Missing robot_description on {node_name}")
            robot[parameter] = ParameterValue(urdf, value_type=str)
        else:
            path = os.path.join(get_package_share_directory(arg(package)), arg(filename))
            robot[parameter] = ParameterValue(Command([
                FindExecutable(name="xacro"), " ", path, " ", _render(arg(arguments), namespace)]), value_type=str)
    limits = os.path.join(moveit_share, arg("joint_limits_file"))
    kinematics = os.path.join(moveit_share, arg("kinematics_file"))
    common = {"robot_namespace": namespace, "moveit_namespace": arg("moveit_namespace"),
              "use_sim_time": enabled("use_sim_time"), "execution_backend": arg("execution_backend"),
              "current_state_timeout": float(arg("current_state_timeout")),
              "planning_scene_publish_rate": float(arg("planning_scene_publish_rate"))}
    left_task = arg("left_task_action") or f"{prefix}/alpha/controller/task_priority/tasks/left_joint_trajectory/follow_joint_trajectory"
    right_task = arg("right_task_action") or f"{prefix}/alpha/controller/task_priority/tasks/right_joint_trajectory/follow_joint_trajectory"
    joint = dict(common, default_planning_time=float(arg("default_planning_time")),
                 default_goal_tolerance=float(arg("default_goal_tolerance")),
                 controller_wait_timeout=float(arg("controller_wait_timeout")),
                 execution_feedback_rate=float(arg("execution_feedback_rate")),
                 left_task_action=left_task, right_task_action=right_task,
                 predefined_poses_file=arg("predefined_poses_file"))
    if arg("joint_states_topic"):
        joint["joint_states_topic"] = arg("joint_states_topic")
    pipelines = [os.path.join(moveit_share, arg(name)) for name in ("planning_pipelines_file", "ompl_planning_file")]
    actions = []
    marker_parameters = {"robot_namespace": namespace, "use_sim_time": enabled("use_sim_time")}
    marker_tools = {}
    if enabled("zip_tie_tip_offset"):
        actions.append(Node(package="topic_tools", executable="relay",
            name="zip_tie_tip_offset", output="screen",
            arguments=[f"{prefix}/brida/tip_pose",
                       f"{prefix}/alpha/controller/task_priority/tasks/right_pose/offset"],
            parameters=[{"use_sim_time": enabled("use_sim_time")}]))
    if enabled("zip_tie_facing_offsets"):
        facing_topic = f"{prefix}/alpha/controller/task_priority/tasks/EndEffectors_Facing"
        for side, source in (("right", "tip_pose"), ("left", "head_insertion_pose")):
            actions.append(Node(
                package="topic_tools", executable="relay",
                name=f"zip_tie_facing_{side}_offset", output="screen",
                arguments=[f"{prefix}/brida/{source}", f"{facing_topic}/{side}_offset"],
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
    if enabled("launch_joint"):
        server("plan_joint_trajectory_action_server", [robot, *pipelines, limits, kinematics, joint])
    if enabled("launch_bimanual_joint"):
        server("plan_bimanual_joint_trajectory_action_server", [robot, *pipelines, limits, kinematics,
            dict(joint, group_name=arg("bimanual_group_name"))])
    for flag, executable, config_arg, reference_key in (
        ("launch_cartesian", "plan_cartesian_trajectory_action_server", "cartesian_planner_config_file", "reference_frame"),
        ("launch_bimanual_cartesian", "plan_bimanual_cartesian_trajectory_action_server", "planner_config_file", "relative_reference_frame"),
    ):
        if not enabled(flag):
            continue
        with open(arg(config_arg), encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if (not isinstance(document, dict) or not isinstance(document.get("/**"), dict)
                or not isinstance(document["/**"].get("ros__parameters"), dict)):
            raise ValueError(f"{config_arg} must contain /**: ros__parameters:")
        config = _render(document["/**"]["ros__parameters"], namespace)
        config.update(common)
        if flag == "launch_cartesian":
            if enabled("predictive_local_planner"):
                config["local_planner.enabled"] = True
            if enabled("zip_tie_tip_offset"):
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
        for arm, endpoint, explicit in (("alpha_left", left_task, arg("left_task_action")),
                                      ("alpha_right", right_task, arg("right_task_action"))):
            if explicit and f"arms.{arm}.task_action" in config:
                config[f"arms.{arm}.task_action"] = endpoint
        mode = "bimanual" if flag == "launch_bimanual_cartesian" else "cartesian"
        if mode == "bimanual":
            pair = config.get("active_pair", config["pair_names"][0])
            selected = config[f"pairs.{pair}.arms"]
            pair_prefix = f"pairs.{pair}"
            manager = config.get(f"{pair_prefix}.task_manager_service", "")
            manager_suffix = "/controller_manager/list_controllers"
            controller_ns, separator, _ = manager.rpartition(manager_suffix)
            if not separator:
                controller_ns = f"{prefix}/controller"
            task = config.get(f"{pair_prefix}.facing_task", "EndEffectors_Facing")
            facing_topic = f"{controller_ns}/task_priority/tasks/{task}"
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
    if enabled("launch_planning_markers") and (enabled("launch_cartesian") or enabled("launch_bimanual_cartesian")):
        marker_parameters["arm_names"] = list(marker_tools)
        for arm, tool in marker_tools.items():
            marker_parameters[f"arms.{arm}.tip_frame"] = tool
        actions.append(Node(package="task_priority_kinematic_control_rqt", executable="planning_marker_server",
            name="planning_marker_server", output="screen", parameters=[marker_parameters]))
    if enabled("launch_hybrid"):
        if arg("robot_description_source_node").strip():
            raise RuntimeError("Remote robot_description is supported by the unified action servers; "
                               "launch_hybrid must remain false.")
        arguments = {name: arg(name) for name in ("robot_namespace", "robot_description_package", "robot_description_file",
            "robot_description_semantic_package", "robot_description_semantic_file", "execution_backend", "use_sim_time")}
        arguments.update(xacro_arguments=_render(arg("xacro_arguments"), namespace), use_rviz="false",
                         joint_states_topic=arg("joint_states_topic") or f"{prefix}/alpha/joint_states")
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "manipulation_hybrid_planning_actions.launch.py")), launch_arguments=arguments.items()))
    if enabled("use_rviz"):
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2_manipulation", output="screen",
            arguments=["-d", arg("rviz_config_file")], parameters=[robot, limits, kinematics, {"use_sim_time": enabled("use_sim_time")}]))
    if enabled("use_rqt"):
        actions.append(Node(package="rqt_gui", executable="rqt_gui", output="screen",
            arguments=["--standalone", "task_priority_kinematic_control_rqt/TaskPriorityPanel"],
            parameters=[{"use_sim_time": enabled("use_sim_time")}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory("sura_manipulation_actions")
    defaults = {
        "robot_namespace": "cirtesub", "moveit_namespace": "moveit", "execution_backend": "controller",
        "robot_description_package": "cirtesub_description", "robot_description_file": "urdf/cirtesub_dual_alpha.urdf.xacro",
        "robot_description_semantic_package": "cirtesub_description", "robot_description_semantic_file": "moveit2/cirtesub_dual_alpha.srdf.xacro",
        "xacro_arguments": "robot_name:=${robot_namespace} environment:=sim arms:=dual use_sim:=true alpha_desired_joint_states_topic:=/${robot_namespace}/alpha/desired_joint_states alpha_joint_states_topic:=/${robot_namespace}/stonefish/alpha/joint_states alpha_normalized_joint_states_topic:=/${robot_namespace}/alpha/joint_states",
        "srdf_xacro_arguments": "robot_name:=${robot_namespace} floating_base:=true world_frame:=world_ned", "moveit_config_package": "cirtesub_description",
        "planning_pipelines_file": "moveit2/planning_pipelines.yaml", "ompl_planning_file": "moveit2/ompl_planning.yaml",
        "joint_limits_file": "moveit2/joint_limits.yaml", "kinematics_file": "moveit2/kinematics.yaml",
        "predefined_poses_file": os.path.join(share, "config", "predefined_poses.yaml"),
        "planner_config_file": os.path.join(share, "config", "bimanual_cartesian_planner.yaml"),
        "predictive_local_planner": "false",
        "zip_tie_tip_offset": "false",
        "zip_tie_facing_offsets": "false",
        "cartesian_planner_config_file": os.path.join(share, "config", "single_arm_cartesian_planner.yaml"),
        "left_task_action": "", "right_task_action": "", "bimanual_group_name": "dual_alpha",
        "default_planning_time": "5.0", "default_goal_tolerance": "0.02", "controller_wait_timeout": "5.0",
        "execution_feedback_rate": "10.0", "current_state_timeout": "2.0", "planning_scene_publish_rate": "10.0",
        "reference_frame": "", "relative_reference_frame": "", "fixed_frame": "", "joint_states_topic": "", "planning_scene_input_topic": "",
        "robot_description_source_node": "", "robot_description_timeout": "10.0",
        "use_sim_time": "false", "use_rviz": "false", "use_rqt": "false",
        "rviz_config_file": os.path.join(share, "rviz", "manipulation_planning.rviz"),
        "launch_joint": "true", "launch_bimanual_joint": "true", "launch_cartesian": "true", "launch_bimanual_cartesian": "true", "launch_hybrid": "false",
        "launch_marker_visualization": "true",
        "launch_planning_markers": "true",
    }
    return LaunchDescription([*[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
                              OpaqueFunction(function=_setup)])
