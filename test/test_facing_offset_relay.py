"""Pose composition tests without spinning ROS."""

import importlib.util
from pathlib import Path

from geometry_msgs.msg import PoseStamped
import pytest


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
