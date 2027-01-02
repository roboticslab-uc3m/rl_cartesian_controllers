#!/usr/bin/env python3

import argparse
import sys

import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers, SwitchController

def call_service(node, client, request, timeout_sec=30.0):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)

    if not future.done():
        return None

    return future.result()

def do_work(node):
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm", type=str, default=None)
    parsed_args, _ = parser.parse_known_args()

    if parsed_args.arm is not None:
        if parsed_args.arm not in ["left", "right", "both"]:
            node.get_logger().fatal("Invalid argument for --arm: %s" % parsed_args.arm)
            return 1

        if parsed_args.arm == "left":
            default_controllers = ["arm_left_controller", "gripper_left_controller"]
        elif parsed_args.arm == "right":
            default_controllers = ["arm_right_controller", "gripper_right_controller"]
        else:
            default_controllers = [
                "arm_left_controller",
                "gripper_left_controller",
                "arm_right_controller",
                "gripper_right_controller",
            ]
    else:
        default_controllers = ["arm_controller", "gripper_controller"]

    manager_list = node.create_client(
        ListControllers,
        "/controller_manager/list_controllers",
    )

    manager_switch = node.create_client(
        SwitchController,
        "/controller_manager/switch_controller",
    )

    if not manager_list.wait_for_service(timeout_sec=30.0):
        node.get_logger().fatal("controller_manager list_controllers service not available")
        return 1
    if not manager_switch.wait_for_service(timeout_sec=30.0):
        node.get_logger().fatal("controller_manager switch_controller service not available")
        return 1

    list_response = call_service(node, manager_list, ListControllers.Request())

    if list_response is None:
        node.get_logger().fatal("Timed out while listing controllers")
        return 1

    stop_controllers = [
        controller.name
        for controller in list_response.controller
        if controller.name.startswith("rl_tiago_controller")
        and controller.state == "active"
    ]

    request = SwitchController.Request()
    request.activate_controllers = default_controllers
    request.deactivate_controllers = stop_controllers
    request.strictness = SwitchController.Request.STRICT

    node.get_logger().info("Switching controllers...")
    switch_response = call_service(node, manager_switch, request)

    if switch_response is None:
        node.get_logger().fatal("Timed out while switching controllers")
        return 1

    if not switch_response.ok:
        node.get_logger().fatal("Failed to switch controllers")
        return 1

    node.get_logger().info("...done.")
    return 0

def main(args=None):
    rclpy.init(args=args)
    node = Node("stop_tiago")

    try:
        return do_work(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
