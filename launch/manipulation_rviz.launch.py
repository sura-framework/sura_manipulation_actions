from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sura_manipulation_launch import DESCRIPTION_ARGUMENTS, RobotSettings


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    settings = RobotSettings(arg)
    moveit_files = [
        settings.moveit_file(name) for name in (
            "planning_pipelines_file", "ompl_planning_file", "joint_limits_file", "kinematics_file")
    ]
    return [Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_manipulation",
        output="screen",
        arguments=["-d", arg("rviz_config") or settings.rviz_config("manipulation_planning.rviz")],
        parameters=[
            {
                "robot_description": settings.description_parameter(),
                "robot_description_semantic": settings.description_parameter(semantic=True),
                "use_sim_time": arg("use_sim_time").lower() == "true",
            },
            *moveit_files,
        ],
    )]


def generate_launch_description():
    defaults = {
        **DESCRIPTION_ARGUMENTS, "robot_namespace": "cirtesub", "rviz_config": "",
        "use_sim_time": "false",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=_setup),
    ])
