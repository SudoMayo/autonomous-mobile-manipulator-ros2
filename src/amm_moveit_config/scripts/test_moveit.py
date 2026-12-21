#!/usr/bin/env python3
"""Verify MoveIt 2 OMPL planning and Gazebo trajectory execution via /move_action."""
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint


class MoveItTester(Node):
    def __init__(self):
        super().__init__("moveit_tester")
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("Waiting for MoveIt 2 /move_action server...")
        self.client.wait_for_server()
        self.get_logger().info("Connected to MoveIt 2 /move_action!")

    def move_joints(self, group_name: str, joint_targets: dict, vel_scale=0.6) -> bool:
        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = vel_scale
        goal.request.max_acceleration_scaling_factor = vel_scale

        constraints = Constraints()
        for name, val in joint_targets.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False

        self.get_logger().info(f"Planning & executing '{group_name}' -> {joint_targets}")
        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("MoveIt 2 goal rejected!")
            return False

        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        err = res_future.result().result.error_code.val
        if err == 1:
            self.get_logger().info(f"SUCCESS: '{group_name}' reached target (error_code=1)")
            return True
        self.get_logger().error(f"FAILED: '{group_name}' error_code={err}")
        return False


def main():
    rclpy.init()
    tester = MoveItTester()
    ok = True
    ok &= tester.move_joints("arm", {
        "arm_base_joint": 0.0,
        "arm_shoulder_joint": 0.65,
        "arm_elbow_joint": 1.30,
        "arm_wrist_joint": 1.19,
    })
    ok &= tester.move_joints("gripper", {
        "left_finger_joint": 0.040,
        "right_finger_joint": 0.040,
    })
    ok &= tester.move_joints("gripper", {
        "left_finger_joint": 0.020,
        "right_finger_joint": 0.020,
    })
    ok &= tester.move_joints("arm", {
        "arm_base_joint": 0.0,
        "arm_shoulder_joint": -0.30,
        "arm_elbow_joint": 1.35,
        "arm_wrist_joint": 0.55,
    })
    tester.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
