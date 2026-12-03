"""Pose composition tests without spinning ROS."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
import pytest
import rclpy
import rclpy.node


path = Path(__file__).resolve().parents[1] / "scripts/facing_offset_relay.py"
spec = importlib.util.spec_from_file_location("facing_offset_relay", path)
relay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(relay)


@pytest.mark.parametrize("quaternion, expected", [
    ((0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 2.89)),
    ((0.0, 2.0, 0.0, 2.0), (0.89, 2.0, 3.0)),
])
def test_shift_follows_the_tip_z_axis_and_preserves_pose_metadata(quaternion, expected):
    tip = PoseStamped()
    tip.header.frame_id = "right_tool"
    tip.header.stamp.sec = 123
    tip.header.stamp.nanosec = 456
    tip.pose.position.x, tip.pose.position.y, tip.pose.position.z = 1.0, 2.0, 3.0
    (tip.pose.orientation.x, tip.pose.orientation.y,
     tip.pose.orientation.z, tip.pose.orientation.w) = quaternion

    shifted = relay.shifted_tip_pose(tip, 0.11)

    assert shifted.header == tip.header
    assert shifted.pose.orientation == tip.pose.orientation
    p = shifted.pose.position
    assert (p.x, p.y, p.z) == pytest.approx(expected)
    assert (tip.pose.position.x, tip.pose.position.y, tip.pose.position.z) == (1.0, 2.0, 3.0)


def test_default_relay_shifts_only_the_tracking_tasks(monkeypatch):
    publishers = {}
    subscriptions = {}

    class FakeNode:
        def __init__(self, _name):
            pass

        def declare_parameter(self, _name, default):
            return SimpleNamespace(value=default)

        def create_publisher(self, _type, topic, _depth):
            publishers[topic] = Mock()
            return publishers[topic]

        def create_subscription(self, _type, topic, callback, _depth):
            subscriptions[topic] = callback

        def destroy_node(self):
            pass

    monkeypatch.setattr(rclpy.node, "Node", FakeNode)
    for method in ("init", "spin", "try_shutdown"):
        monkeypatch.setattr(rclpy, method, Mock())
    relay.main()
    tip = PoseStamped()
    tip.pose.orientation.w = 1.0
    head = PoseStamped()
    subscriptions["brida/head_insertion_pose"](head)
    subscriptions["brida/tip_pose"](tip)
    tasks = ["Facing_pointing", "Facing_roll", "Facing_distance", "Facing_max_distance"]
    prefix = "task_priority/tasks"
    assert set(publishers) == {
        f"{prefix}/{task}/{side}_offset" for task in tasks for side in ("left", "right")
    }
    for task in tasks:
        publishers[f"{prefix}/{task}/left_offset"].publish.assert_called_once_with(head)
        published = publishers[f"{prefix}/{task}/right_offset"].publish.call_args.args[0]
        assert published.pose.position.z == pytest.approx(
            0.0 if task == "Facing_max_distance" else -0.11)
