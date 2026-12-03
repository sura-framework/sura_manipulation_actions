"""Check the launch parameters for the Alpha and Bravo arm layouts."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

import sura_manipulation_launch as profiles


PACKAGE = Path(__file__).resolve().parents[1]


def load_unified_launch():
    spec = importlib.util.spec_from_file_location(
        "manipulation_actions_launch", PACKAGE / "launch/manipulation_actions.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def launch_actions(monkeypatch, tmp_path):
    launch = load_unified_launch()

    def share(package):
        return str(PACKAGE if package == "sura_manipulation_actions" else tmp_path / package)

    monkeypatch.setattr(profiles, "get_package_share_directory", share)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "log"))
    monkeypatch.setattr(launch, "Node", dict)
    monkeypatch.setattr(launch, "LifecycleNode", dict)

    def actions(namespace, description_profile="", **overrides):
        context = LaunchContext()
        context.launch_configurations.update(
            robot_namespace=namespace, description_profile=description_profile,
            zip_tie_tip_offset="true", zip_tie_facing_offsets="true", **overrides)
        for action in launch.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        return {action["name"]: action for action in launch._setup(context) if "name" in action}

    return actions


def parameters(actions, planner):
    return actions[f"plan_{planner}_trajectory_lifecycle_action_server"]["parameters"][-1]


def relay_destinations(actions):
    relays = [action for action in actions.values() if action["package"] == "topic_tools"]
    return {relay["arguments"][1] for relay in relays}


def test_cirtesub_defaults(launch_actions, monkeypatch):
    monkeypatch.setattr(profiles, "_load_profile", lambda namespace, profile: ({}, {}))
    actions = launch_actions("cirtesub")
    manager = "/cirtesub/alpha/controller"
    assert parameters(actions, "joint")["joint_states_topic"] == "/cirtesub/alpha/joint_states"
    assert parameters(actions, "joint")["left_group_name"] == "alpha_left"
    assert parameters(actions, "joint")["right_controller_action"] == (
        f"{manager}/alpha_right_joint_trajectory_controller/follow_joint_trajectory")
    assert parameters(actions, "bimanual_joint")["group_name"] == "dual_alpha"
    cartesian = parameters(actions, "cartesian")
    assert cartesian["arms.alpha_right.pose_target_topic"] == (
        f"{manager}/task_priority/tasks/right_pose/target")
    assert cartesian["arms.alpha_left.tip_frame"] == "cirtesub/alpha_left/standard_jaws_tool"
    assert parameters(actions, "bimanual_cartesian")["pairs.dual_alpha.task_manager_service"] == (
        f"{manager}/controller_manager/list_controllers")
    assert f"{manager}/task_priority/tasks/right_pose/offset" in relay_destinations(actions)


@pytest.mark.parametrize("layout", ["dual", "single"])
def test_girona_profile(layout, launch_actions, monkeypatch, tmp_path):
    arm_names = ["bravo_left", "bravo_right"] if layout == "dual" else ["bravo"]
    suffix = "dual" if layout == "dual" else "uji"
    xacro = f"urdf/girona500_{suffix}_bravo.urdf.xacro"
    srdf = f"moveit2/girona500_{suffix}_bravo.srdf.xacro"
    profile = {
        "description": {"package": "girona500_description", "xacro": xacro},
        "gcs": {"srdf": srdf, "moveit_package": "girona500_description", "moveit_dir": "moveit2"},
        "ros2_control": {"params_package": "girona500_description", "params": "controllers.yaml"},
    }
    arms = {
        "layout": layout, "family": "bravo", "prefixes": [f"{arm}/" for arm in arm_names],
        "manager_namespace": "bravo/controller", "topic_prefix": "bravo",
    }
    monkeypatch.setattr(profiles, "_load_profile", lambda namespace, name: (profile, arms))
    manager = "/girona500/bravo/controller"
    share = tmp_path / "girona500_description"
    share.mkdir()
    with (share / "controllers.yaml").open("w") as stream:
        yaml.safe_dump({
            f"{manager}/{arm}_joint_trajectory_controller": {"ros__parameters": {
                "joints": [f"girona500/{arm}/joint{i}" for i in range(1, 7)],
            }} for arm in arm_names
        }, stream)

    profile_name = "single_bravo" if layout == "single" else ""
    actions = launch_actions("girona500", profile_name)
    joint = parameters(actions, "joint")
    assert joint["left_arm_name"] == arm_names[0]
    assert joint["left_joint_names"] == [f"girona500/{arm_names[0]}/joint{i}" for i in range(1, 7)]
    assert joint["left_controller_action"] == (
        f"{manager}/{arm_names[0]}_joint_trajectory_controller/follow_joint_trajectory")
    assert joint["left_task_action"] == (
        f"{manager}/task_priority/tasks/left_joint_trajectory/follow_joint_trajectory")
    assert joint["joint_states_topic"] == "/girona500/bravo/joint_states"
    assert (share / "moveit2/kinematics.yaml").as_posix() in (
        actions["plan_joint_trajectory_lifecycle_action_server"]["parameters"])

    cartesian = parameters(actions, "cartesian")
    assert cartesian["arm_names"] == arm_names
    for side, arm in zip(("left", "right"), arm_names):
        assert cartesian[f"arms.{arm}.tip_frame"] == f"girona500/{arm}/tool"
        assert cartesian[f"arms.{arm}.manager_service"] == (
            f"{manager}/controller_manager/list_controllers")
        assert cartesian[f"arms.{arm}.pose_target_topic"] == (
            f"{manager}/task_priority/tasks/{side}_pose/target")
    assert cartesian["local_planner.require_tip_offset"]
    assert cartesian["execution.coordinated_action"] == (
        f"{manager}/task_priority/follow_cartesian_trajectory")

    if layout == "single":
        assert joint["right_arm_name"] == ""
        assert relay_destinations(actions) == {f"{manager}/task_priority/tasks/left_pose/offset"}
        assert not any("bimanual" in name for name in actions)
    else:
        assert parameters(actions, "bimanual_joint")["group_name"] == "dual_bravo"
        bimanual = parameters(actions, "bimanual_cartesian")
        assert bimanual["pairs.dual_bravo.task_action"] == (
            f"{manager}/task_priority/tasks/bimanual_joint_trajectory/follow_joint_trajectory")
        assert relay_destinations(actions) == {
            f"{manager}/task_priority/tasks/right_pose/offset",
            f"{manager}/task_priority/tasks/EndEffectors_Facing/left_offset",
            f"{manager}/task_priority/tasks/EndEffectors_Facing/right_offset",
        }
