#!/usr/bin/env python3

import argparse
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from play_motion2_msgs.action import PlayMotion2
from play_motion2_msgs.msg import Motion
from play_motion2_msgs.srv import AddMotion
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import SwitchController

def register_motions(node, motion_keys):
    client = node.create_client(AddMotion, "/play_motion2/add_motion")

    if not client.wait_for_service(timeout_sec=30.0):
        node.get_logger().fatal("play_motion2 add_motion service not available")
        return 1

    for key in motion_keys:
        prefix = "motions.%s" % key
        joints = node.declare_parameter(prefix + ".joints", Parameter.Type.STRING_ARRAY).value
        positions = node.declare_parameter(prefix + ".positions", Parameter.Type.DOUBLE_ARRAY).value
        times = node.declare_parameter(prefix + ".times_from_start", Parameter.Type.DOUBLE_ARRAY).value
        name = node.declare_parameter(prefix + ".meta.name", Parameter.Type.STRING).value
        usage = node.declare_parameter(prefix + ".meta.usage", Parameter.Type.STRING).value
        description = node.declare_parameter(prefix + ".meta.description", Parameter.Type.STRING).value

        motion = Motion()
        motion.key = key
        motion.name = name
        motion.usage = usage
        motion.description = description
        motion.joints = joints
        motion.positions = positions
        motion.times_from_start = times

        request = AddMotion.Request()
        request.motion = motion
        request.overwrite = True

        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)

        if not future.done() or not future.result().success:
            node.get_logger().fatal("Failed to add play_motion2 motion: %s" % key)
            return 1

    node.get_logger().info("Registered play_motion2 motions")
    return 0

def wait_for_message(node, topic, message_type, timeout=None):
    future = Future()
    subscription = node.create_subscription(
        message_type,
        topic,
        lambda msg: future.done() or future.set_result(msg),
        10,
    )

    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    node.destroy_subscription(subscription)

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
            limb = "left arm"
            motion_name = "extend_left"
            motion_keys = ["extend_left"]
            default_controllers = ["arm_left_controller", "gripper_left_controller"]
            rl_controllers = ["rl_tiago_controller_left"]
        elif parsed_args.arm == "right":
            limb = "right arm"
            motion_name = "extend_right"
            motion_keys = ["extend_right"]
            default_controllers = ["arm_right_controller", "gripper_right_controller"]
            rl_controllers = ["rl_tiago_controller_right"]
        else:
            limb = "both arms"
            motion_name = "extend"
            motion_keys = ["extend", "extend_left", "extend_right"]

            default_controllers = [
                "arm_left_controller",
                "gripper_left_controller",
                "arm_right_controller",
                "gripper_right_controller",
            ]

            rl_controllers = [
                "rl_tiago_controller_left",
                "rl_tiago_controller_right",
            ]
    else:
        limb = "arm"
        motion_name = "extend"
        motion_keys = ["extend"]
        default_controllers = ["arm_controller", "gripper_controller"]
        rl_controllers = ["rl_tiago_controller"]

    if register_motions(node, motion_keys) != 0:
        return 1

    node.get_logger().info("Waiting for play_motion...")
    action_client = ActionClient(node, PlayMotion2, "/play_motion2")

    if not action_client.wait_for_server(timeout_sec=30.0):
        node.get_logger().fatal("play_motion action server not available")
        return 1

    node.get_logger().info("...connected.")

    if wait_for_message(node, "/joint_states", JointState, timeout=30.0) is None:
        node.get_logger().fatal("Joint states not available")
        return 1

    time.sleep(3.0)

    node.get_logger().info("Extend %s..." % limb)

    goal = PlayMotion2.Goal()
    goal.motion_name = motion_name
    goal.skip_planning = False

    goal_future = action_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, goal_future, timeout_sec=10.0)

    if not goal_future.done() or not goal_future.result().accepted:
        node.get_logger().fatal("Play motion goal was not accepted")
        return 1

    result_future = goal_future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=10.0)

    if not result_future.done():
        node.get_logger().fatal("Timed out while extending the arm")
        return 1

    result = result_future.result().result

    if not result.success:
        node.get_logger().fatal("Failed to extend the arm: %s" % result.error)
        return 1

    node.get_logger().info("Arm extended.")

    manager = node.create_client(SwitchController, "/controller_manager/switch_controller")

    if not manager.wait_for_service(timeout_sec=30.0):
        node.get_logger().fatal("controller_manager switch_controller service not available")
        return 1

    request = SwitchController.Request()
    request.activate_controllers = rl_controllers
    request.deactivate_controllers = default_controllers
    request.strictness = SwitchController.Request.STRICT

    node.get_logger().info("Switching controllers...")
    response_future = manager.call_async(request)
    rclpy.spin_until_future_complete(node, response_future, timeout_sec=30.0)

    if not response_future.done():
        node.get_logger().fatal("Timed out while switching controllers")
        return 1

    if not response_future.result().ok:
        node.get_logger().fatal("Failed to switch controllers")
        return 1

    node.get_logger().info("...done.")
    return 0

def main(args=None):
    rclpy.init(args=args)
    node = Node("init_tiago")

    try:
        return do_work(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
