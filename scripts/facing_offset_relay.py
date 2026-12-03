#!/usr/bin/env python3
"""Relay the zip tie poses to facing tasks, shifting the controlled tip point."""

from copy import deepcopy
from math import hypot, isfinite


def shifted_tip_pose(message, insertion_shift):
    """Compose a PoseStamped with a translation along its negative local Z axis."""
    q = message.pose.orientation
    norm = hypot(q.x, q.y, q.z, q.w)
    if not isfinite(norm) or norm < 1e-6:
        raise ValueError("Invalid tip pose orientation")
    x, y, z, w = (component / norm for component in (q.x, q.y, q.z, q.w))
    shifted = deepcopy(message)
    position = shifted.pose.position
    position.x -= insertion_shift * 2.0 * (x * z + w * y)
    position.y -= insertion_shift * 2.0 * (y * z - w * x)
    position.z -= insertion_shift * (1.0 - 2.0 * (x * x + y * y))
    return shifted


def main(args=None):
    """Run the ROS node."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node

    class FacingOffsetRelay(Node):
        def __init__(self):
            super().__init__("facing_offset_relay")
            prefix = self.declare_parameter(
                "task_topic_prefix", "task_priority/tasks").value.rstrip("/")
            shifted = self.declare_parameter(
                "shifted_tasks", ["Facing_pointing", "Facing_roll", "Facing_distance"]).value
            unshifted = self.declare_parameter(
                "unshifted_tasks", ["Facing_max_distance", "EndEffectors_Facing"]).value
            self.shift = self.declare_parameter("insertion_shift", 0.11).value
            if not isfinite(self.shift) or self.shift < 0.0:
                raise ValueError("insertion_shift must be finite and nonnegative")
            tip = self.declare_parameter("tip_pose_topic", "brida/tip_pose").value
            head = self.declare_parameter(
                "head_insertion_pose_topic", "brida/head_insertion_pose").value

            def publishers(tasks, side):
                return [self.create_publisher(PoseStamped, f"{prefix}/{task}/{side}_offset", 1)
                        for task in tasks]

            self.left = publishers(dict.fromkeys([*shifted, *unshifted]), "left")
            self.right = publishers(unshifted, "right")
            self.shifted_right = publishers(shifted, "right")
            self.create_subscription(PoseStamped, head, self.relay_head, 1)
            self.create_subscription(PoseStamped, tip, self.relay_tip, 1)

        def relay_head(self, message):
            for publisher in self.left:
                publisher.publish(message)

        def relay_tip(self, message):
            for publisher in self.right:
                publisher.publish(message)
            if self.shifted_right:
                try:
                    shifted = shifted_tip_pose(message, self.shift)
                except ValueError as error:
                    self.get_logger().warning(str(error), throttle_duration_sec=2.0)
                    return
                for publisher in self.shifted_right:
                    publisher.publish(shifted)

    rclpy.init(args=args)
    node = None
    try:
        node = FacingOffsetRelay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
