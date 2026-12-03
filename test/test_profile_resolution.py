"""Check the launch parameters for the Alpha and Bravo arm layouts."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

import sura_manipulation_launch as profiles


PACKAGE = Path(__file__).resolve().parents[1]


def load_launch(filename):
    spec = importlib.util.spec_from_file_location(
        "manipulation_actions_launch", PACKAGE / "launch" / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def launch_actions(monkeypatch, tmp_path):
    def share(package):
        return str(PACKAGE if package == "sura_manipulation_actions" else tmp_path / package)

    monkeypatch.setattr(profiles, "get_package_share_directory", share)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "log"))

    def actions(namespace, description_profile="", filename="manipulation_actions.launch.py",
                **overrides):
        launch = load_launch(filename)
        monkeypatch.setattr(launch, "Node", dict)
        monkeypatch.setattr(launch, "LifecycleNode", dict)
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
    bimanual = parameters(actions, "bimanual_cartesian")
    assert bimanual["pairs.dual_alpha.task_manager_service"] == (
        f"{manager}/controller_manager/list_controllers")
    assert bimanual["pairs.dual_alpha.facing_tasks"] == [
        "Facing_pointing", "Facing_roll", "Facing_distance"]
    assert bimanual["pairs.dual_alpha.facing_guard_tasks"] == ["Facing_max_distance"]
    assert f"{manager}/task_priority/tasks/right_pose/offset" in relay_destinations(actions)
    relay = actions["zip_tie_facing_offsets"]
    assert relay["executable"] == "facing_offset_relay.py"
    assert relay["parameters"][0] == {
        "task_topic_prefix": f"{manager}/task_priority/tasks",
        "tip_pose_topic": "/cirtesub/brida/tip_pose",
        "head_insertion_pose_topic": "/cirtesub/brida/head_insertion_pose",
        "unshifted_tasks": ["Facing_max_distance"],
        "insertion_shift": 0.11,
        "use_sim_time": False,
    }
    marker = actions["planning_marker_server"]["parameters"][0]
    assert marker["arms.alpha_left.facing_offset_topic"] == (
        f"{manager}/task_priority/tasks/Facing_pointing/left_offset")
    assert marker["arms.alpha_right.facing_use_offset_topic"] == (
        f"{manager}/task_priority/tasks/Facing_pointing/right_use_offset")


@pytest.mark.parametrize("fallback", [None, "custom_pointing"])
def test_facing_fallback_keeps_the_planner_and_markers_on_the_same_task(
        launch_actions, monkeypatch, fallback):
    monkeypatch.setattr(profiles, "_load_profile", lambda namespace, profile: ({}, {}))
    read_config = profiles.RobotSettings.planner_config

    def planner_config(settings, filename):
        params = read_config(settings, filename)
        if "pair_names" in params:
            pair = params.get("active_pair", params["pair_names"][0])
            params[f"pairs.{pair}.facing_tasks"] = []
            if fallback is not None:
                params[f"pairs.{pair}.facing_task"] = fallback
            else:
                params.pop(f"pairs.{pair}.facing_task", None)
        return params

    monkeypatch.setattr(profiles.RobotSettings, "planner_config", planner_config)
    actions = launch_actions("cirtesub", facing_insertion_shift="0.13")
    assert actions["zip_tie_facing_offsets"]["parameters"][0]["insertion_shift"] == 0.13
    bimanual = parameters(actions, "bimanual_cartesian")
    task = fallback or "Facing_pointing"
    assert bimanual["pairs.dual_alpha.facing_tasks"] == [task]
    marker = actions["planning_marker_server"]["parameters"][0]
    assert marker["arms.alpha_right.facing_offset_topic"] == (
        f"/cirtesub/alpha/controller/task_priority/tasks/{task}/right_offset")


@pytest.mark.parametrize("filename", [
    "manipulation_actions.launch.py", "manipulation_cartesian_actions.launch.py",
])
@pytest.mark.parametrize("guards", [[], ["separation_guard"]])
def test_facing_marker_uses_the_first_follower(launch_actions, monkeypatch, filename, guards):
    monkeypatch.setattr(profiles, "_load_profile", lambda namespace, profile: ({}, {}))
    read_config = profiles.RobotSettings.planner_config

    def planner_config(settings, filename):
        params = read_config(settings, filename)
        if "pair_names" in params:
            params["pairs.dual_alpha.facing_tasks"] = [*guards, "custom_pointing"]
            params["pairs.dual_alpha.facing_guard_tasks"] = guards
        return params

    monkeypatch.setattr(profiles.RobotSettings, "planner_config", planner_config)
    actions = launch_actions("cirtesub", filename=filename)
    bimanual = parameters(actions, "bimanual_cartesian")
    assert bimanual["pairs.dual_alpha.facing_tasks"] == ["custom_pointing"]
    assert bimanual["pairs.dual_alpha.facing_guard_tasks"] == (guards or [""])
    marker = actions["planning_marker_server"]["parameters"][0]
    assert marker["arms.alpha_right.facing_use_offset_topic"] == (
        "/cirtesub/alpha/controller/task_priority/tasks/custom_pointing/right_use_offset")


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
        assert "zip_tie_facing_offsets" not in actions
    else:
        assert parameters(actions, "bimanual_joint")["group_name"] == "dual_bravo"
        bimanual = parameters(actions, "bimanual_cartesian")
        assert bimanual["pairs.dual_bravo.task_action"] == (
            f"{manager}/task_priority/tasks/bimanual_joint_trajectory/follow_joint_trajectory")
        assert relay_destinations(actions) == {f"{manager}/task_priority/tasks/right_pose/offset"}
        relay = actions["zip_tie_facing_offsets"]["parameters"][0]
        assert relay["task_topic_prefix"] == f"{manager}/task_priority/tasks"
