"""Standalone Cartesian planning with the robot's arm layout."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from lifecycle_msgs.msg import Transition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState

from sura_manipulation_launch import DESCRIPTION_ARGUMENTS, RobotSettings


def _setup(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    settings = RobotSettings(argument)
    if not settings.arms:
        return []
    planner_mode = argument("planner_mode")
    if planner_mode == "auto":
        bimanual = settings.layout == "dual" and settings.description_package != "g1_bringup"
    else:
        bimanual = planner_mode == "bimanual"
    config_name = "bimanual_cartesian_planner" if bimanual else "single_arm_cartesian_planner"
    config_file = argument("planner_config_file") or settings.config_path(config_name)
    config = settings.planner_config(config_file)
    backend = argument("execution_backend")
    if not backend:
        backend = config["execution_backend"] if settings.description_package == "g1_bringup" else "controller"
    config.update(
        robot_namespace=settings.namespace,
        moveit_namespace=argument("moveit_namespace"),
        execution_backend=backend,
        arm_manager_namespace=settings.manager_namespace,
        arm_topic_prefix=settings.arm_topic_prefix,
        use_sim_time=argument("use_sim_time").lower() == "true",
    )
    if settings.description_package == "g1_bringup" and not bimanual:
        config["description_profile"] = "g1"
    reference = "relative_reference_frame" if bimanual else "reference_frame"
    for launch_name, parameter_name in (
        ("fixed_frame", "visualization.fixed_frame"),
        (reference, reference),
        ("joint_states_topic", "joint_states_topic"),
        ("planning_scene_input_topic", "planning_scene_input_topic"),
    ):
        if argument(launch_name):
            config[parameter_name] = argument(launch_name)

    arms = config["arm_names"] if settings.description_package == "g1_bringup" else config["arm_names"][:1]
    facing_marker = {}
    if bimanual:
        arms, _, facing_marker = settings.configure_facing(config)
    parameters = [
        {
            "robot_description": settings.description_parameter(),
            "robot_description_semantic": settings.description_parameter(semantic=True),
        },
        settings.moveit_file("joint_limits_file"),
        settings.moveit_file("kinematics_file"),
        config,
    ]
    planner = "plan_bimanual_cartesian_trajectory" if bimanual else "plan_cartesian_trajectory"
    node = LifecycleNode(
        package="sura_manipulation_actions",
        executable=f"{planner}_action_server",
        name=f"{planner}_lifecycle_action_server",
        namespace="", output="screen", parameters=parameters,
    )
    actions = [node]
    if argument("autostart").lower() == "true":
        actions = [
            RegisterEventHandler(OnProcessStart(
                target_action=node,
                on_start=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE,
                ))],
            )),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="configuring", goal_state="inactive",
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                ))],
            )),
            node,
        ]
    shared_markers = argument("launch_shared_marker_nodes").lower() == "true"
    if shared_markers and argument("launch_planning_markers").lower() == "true":
        mode = "bimanual" if bimanual else "cartesian"
        marker_parameters = {
            "robot_namespace": settings.namespace,
            "use_sim_time": config["use_sim_time"],
            f"{mode}.reference_frame": config[reference],
            f"{mode}.arm_names": arms,
            f"{mode}.tool_frames": [config[f"arms.{arm}.tip_frame"] for arm in arms],
            **facing_marker,
        }
        if settings.description_package == "g1_bringup":
            # The server creates both sessions and expects one selected arm for Cartesian goals.
            pose_config = settings.planner_config(settings.config_path("single_arm_cartesian_planner"))
            marker_parameters.update({
                "description_profile": "g1",
                "arm_names": config["arm_names"],
                "cartesian.reference_frame": pose_config["reference_frame"] if bimanual else config[reference],
                "cartesian.arm_names": config["arm_names"][:1],
                "cartesian.tool_frames": [config[f"arms.{arm}.tip_frame"] for arm in config["arm_names"][:1]],
                "bimanual.reference_frame": config[reference],
            })
            for arm in config["arm_names"]:
                marker_parameters[f"arms.{arm}.tip_frame"] = config[f"arms.{arm}.tip_frame"]
        actions.append(Node(
            package="task_priority_kinematic_control_rqt",
            executable="planning_marker_server", name="planning_marker_server",
            output="screen", parameters=[marker_parameters]))
    if shared_markers and argument("launch_marker_visualization").lower() == "true":
        actions.insert(0, Node(
            package="sura_manipulation_actions",
            executable="manipulation_marker_visualization.py",
            namespace=settings.namespace, output="screen",
            parameters=[{"use_sim_time": config["use_sim_time"]}],
        ))
    if argument("use_rviz").lower() == "true":
        fallback = ("bimanual_cartesian_planning.rviz" if bimanual
                    else "manipulation_planning.rviz")
        rviz_config = argument("rviz_config_file") or settings.rviz_config(fallback)
        actions.append(Node(
            package="rviz2", executable="rviz2",
            name="rviz2_bimanual_cartesian" if bimanual else "rviz2_cartesian",
            output="screen", arguments=["-d", rviz_config],
            parameters=parameters,
        ))
    return actions


def generate_launch_description():
    defaults = {
        **DESCRIPTION_ARGUMENTS,
        "robot_namespace": "cirtesub",
        "moveit_namespace": "moveit",
        "execution_backend": "",
        "planner_mode": "auto",
        "autostart": "false",
        "planner_config_file": "",
        "fixed_frame": "",
        "reference_frame": "",
        "relative_reference_frame": "",
        "joint_states_topic": "",
        "planning_scene_input_topic": "",
        "use_sim_time": "false",
        "use_rviz": "false",
        "launch_shared_marker_nodes": "true",
        "launch_marker_visualization": "true",
        "launch_planning_markers": "true",
        "rviz_config_file": "",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=_setup),
    ])
