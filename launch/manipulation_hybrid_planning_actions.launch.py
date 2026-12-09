from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from sura_manipulation_launch import DESCRIPTION_ARGUMENTS, RobotSettings


def _as_float(context, launch_config):
    return float(launch_config.perform(context))


def _hybrid_container(context, settings, side, descriptions, moveit_files, joint_states_topic):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = LaunchConfiguration("use_sim_time")
    local_planning_frequency = LaunchConfiguration("local_planning_frequency")
    stop_before_collision = arg("stop_before_collision").lower() == "true"

    arm = settings.arms[side]
    namespace = f"hybrid_planning_{side}"
    global_solution_topic = f"/{namespace}/global_trajectory"
    global_planning_action_name = f"/{namespace}/global_planning_action"
    local_planning_action_name = f"/{namespace}/local_planning_action"
    hybrid_planning_action_name = f"/{namespace}/run_hybrid_planning"
    moveit_namespace = arg("moveit_namespace").strip("/")
    scene_topic = "/".join(filter(None, (moveit_namespace, "monitored_planning_scene")))
    planning_scene_topic = settings.topic(scene_topic)
    local_solution = settings.controller(arm)
    if arg("execution_backend") == "task":
        local_solution = settings.task(f"{side}_joint_trajectory")

    common_hybrid_planning_param = {
        "use_sim_time": use_sim_time,
        "global_solution_topic": global_solution_topic,
        "global_planning_action_name": global_planning_action_name,
        "local_planning_action_name": local_planning_action_name,
        "hybrid_planning_action_name": hybrid_planning_action_name,
    }

    global_planner_param = {
        "global_planner_name": "moveit_hybrid_planning/MoveItPlanningPipeline",
        "global_planning_action_name": global_planning_action_name,
        "planning_scene_monitor_options": {
            "name": "planning_scene_monitor",
            "robot_description": "robot_description",
            "joint_state_topic": joint_states_topic,
            "attached_collision_object_topic": "/attached_collision_object",
            "publish_planning_scene_topic": "/planning_scene",
            "monitored_planning_scene_topic": f"/{namespace}/planning_scene",
            "wait_for_initial_state_timeout": 10.0,
        },
        "planning_pipelines": {
            "pipeline_names": ["ompl"],
        },
        "plan_request_params": {
            "planning_attempts": 1,
            "planning_pipeline": "ompl",
            "planner_id": "ompl",
            "max_velocity_scaling_factor": _as_float(
                context, LaunchConfiguration("max_velocity_scaling_factor")
            ),
            "max_acceleration_scaling_factor": _as_float(
                context, LaunchConfiguration("max_acceleration_scaling_factor")
            ),
        },
    }

    local_planner_param = {
        "robot_description": "robot_description",
        "trajectory_operator_plugin_name": "moveit_hybrid_planning/SimpleSampler",
        "local_constraint_solver_plugin_name": "moveit_hybrid_planning/ForwardTrajectory",
        "local_planning_frequency": _as_float(context, local_planning_frequency),
        "global_solution_topic": global_solution_topic,
        "local_solution_topic": f"{local_solution}/joint_trajectory",
        "local_solution_topic_type": "trajectory_msgs/msg/JointTrajectory",
        "publish_joint_positions": True,
        "publish_joint_velocities": False,
        "group_name": arm,
        "monitored_planning_scene": planning_scene_topic,
        "collision_object_topic": "/collision_object",
        "joint_states_topic": joint_states_topic,
        "stop_before_collision": stop_before_collision,
    }

    hybrid_planning_manager_param = {
        "planner_logic_plugin_name": "moveit_hybrid_planning/SinglePlanExecution",
        "global_planning_action_name": global_planning_action_name,
        "local_planning_action_name": local_planning_action_name,
        "hybrid_planning_action_name": hybrid_planning_action_name,
    }

    return ComposableNodeContainer(
        name=f"{namespace}_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            ComposableNode(
                package="moveit_hybrid_planning",
                plugin="moveit::hybrid_planning::GlobalPlannerComponent",
                name="global_planner",
                namespace=namespace,
                parameters=[
                    common_hybrid_planning_param,
                    global_planner_param,
                    descriptions,
                    *moveit_files,
                ],
            ),
            ComposableNode(
                package="moveit_hybrid_planning",
                plugin="moveit::hybrid_planning::LocalPlannerComponent",
                name="local_planner",
                namespace=namespace,
                parameters=[
                    common_hybrid_planning_param,
                    local_planner_param,
                    descriptions,
                    moveit_files[0],
                ],
            ),
            ComposableNode(
                package="moveit_hybrid_planning",
                plugin="moveit::hybrid_planning::HybridPlanningManager",
                name="hybrid_planning_manager",
                namespace=namespace,
                parameters=[
                    common_hybrid_planning_param,
                    hybrid_planning_manager_param,
                ],
            ),
        ],
        output="screen",
    )


def _launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    settings = RobotSettings(arg)
    if not settings.arms:
        return []
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    joint_states_topic = arg("joint_states_topic") or settings.joint_states_topic
    descriptions = {
        "robot_description": settings.description_parameter(),
        "robot_description_semantic": settings.description_parameter(semantic=True),
    }
    moveit_files = [settings.moveit_file(name) for name in (
        "kinematics_file", "planning_pipelines_file", "ompl_planning_file", "joint_limits_file")]

    poses_file = arg("predefined_poses_file") or settings.config_path("predefined_poses")
    rviz_config = arg("rviz_config_file") or settings.rviz_config("manipulation_planning.rviz")
    containers = [
        _hybrid_container(context, settings, side, descriptions, moveit_files, joint_states_topic)
        for side in settings.arms
    ]
    return [
        *containers,
        Node(
            package="sura_manipulation_actions",
            executable="hybrid_plan_joint_trajectory_action_server",
            name="hybrid_plan_joint_trajectory_action_server",
            namespace="",
            output="screen",
            parameters=[
                descriptions,
                *moveit_files,
                {
                    **settings.joint_parameters(),
                    "robot_namespace": settings.namespace,
                    "moveit_namespace": arg("moveit_namespace"),
                    "use_sim_time": use_sim_time,
                    "default_planning_time": float(arg("default_planning_time")),
                    "default_goal_tolerance": float(arg("default_goal_tolerance")),
                    "execution_backend": arg("execution_backend"),
                    "hybrid_result_timeout": float(arg("hybrid_result_timeout")),
                    "predefined_poses_file": poses_file,
                    **{
                        f"{side}_hybrid_action": f"/hybrid_planning_{side}/run_hybrid_planning"
                        for side in settings.arms
                    },
                    "joint_states_topic": joint_states_topic,
                    "max_velocity_scaling_factor": float(arg("max_velocity_scaling_factor")),
                    "max_acceleration_scaling_factor": float(
                        arg("max_acceleration_scaling_factor")),
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_manipulation_hybrid",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[descriptions, {"use_sim_time": use_sim_time}],
            condition=IfCondition(use_rviz),
        ),
    ]


def generate_launch_description():
    defaults = {
        **DESCRIPTION_ARGUMENTS,
        "robot_namespace": "cirtesub", "moveit_namespace": "moveit",
        "use_sim_time": "false", "use_rviz": "false", "rviz_config_file": "",
        "default_planning_time": "5.0", "default_goal_tolerance": "0.02",
        "execution_backend": "controller", "hybrid_result_timeout": "15.0",
        "local_planning_frequency": "10.0", "stop_before_collision": "true",
        "max_velocity_scaling_factor": "0.05", "max_acceleration_scaling_factor": "0.05",
        "joint_states_topic": "", "predefined_poses_file": "",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=_launch_setup),
    ])
