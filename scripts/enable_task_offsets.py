#!/usr/bin/env python3
"""Turn on the controlled-point offsets of task priority tasks once the controller is up."""

import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node


def main(args=None):
    """Set every listed boolean parameter to true on the controller node, then exit."""
    rclpy.init(args=args)
    node = Node("enable_task_offsets")
    controller = node.declare_parameter("controller_node", "").value.rstrip("/")
    names = list(node.declare_parameter("parameters", [""]).value)
    timeout = float(node.declare_parameter("timeout", 120.0).value)
    names = [name for name in names if name]
    try:
        if not controller or not names:
            node.get_logger().error("controller_node and parameters are required")
            return
        client = node.create_client(SetParameters, f"{controller}/set_parameters")
        if not client.wait_for_service(timeout_sec=timeout):
            node.get_logger().error(f"{controller} not available after {timeout:.0f} s; offsets not enabled")
            return
        # The controller rejects an offset until its first sample arrives, and the relays
        # may still be starting: retry the rejected parameters until the timeout.
        deadline = time.monotonic() + timeout
        pending = {name: "set_parameters did not answer" for name in names}
        while pending and rclpy.ok():
            requested = list(pending)
            request = SetParameters.Request(parameters=[
                Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True))
                for name in requested])
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if future.result() is not None:
                for name, result in zip(requested, future.result().results):
                    if result.successful:
                        del pending[name]
                        node.get_logger().info(f"{name} = true")
                    else:
                        pending[name] = result.reason
            if not pending or time.monotonic() >= deadline:
                break
            time.sleep(1.0)
        for name, reason in pending.items():
            node.get_logger().error(f"{name} rejected: {reason}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
