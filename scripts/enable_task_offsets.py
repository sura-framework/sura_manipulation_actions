#!/usr/bin/env python3
"""Turn on the controlled-point offsets of task priority tasks once the controller is up."""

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
        request = SetParameters.Request(parameters=[
            Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True))
            for name in names])
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        if future.result() is None:
            node.get_logger().error("set_parameters did not answer; offsets not enabled")
            return
        for name, result in zip(names, future.result().results):
            if result.successful:
                node.get_logger().info(f"{name} = true")
            else:
                node.get_logger().error(f"{name} rejected: {result.reason}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
