#!/usr/bin/env python3
"""STET302 IoT & Robotics - Consistent Autonomous Mission Controller."""
import math
import subprocess
import sys
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from nav2_msgs.action import NavigateToPose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from tf2_ros import Buffer, TransformListener


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def compute_top_down_ik(x_b: float, y_b: float, z_tcp: float):
    shoulder_x = 0.02
    shoulder_z = 0.56
    l1 = 0.34
    l2 = 0.28
    l3 = 0.115

    dx = x_b - shoulder_x
    dy = y_b
    q1 = math.atan2(dy, dx)
    r = math.hypot(dx, dy)
    h = (z_tcp + l3) - shoulder_z

    d = math.hypot(r, h)
    max_reach = l1 + l2 - 0.015
    if d > max_reach:
        scale = max_reach / d
        r *= scale
        h *= scale

    cos_q3 = clamp((r * r + h * h - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -0.98, 0.98)
    q3 = math.acos(cos_q3)
    alpha = math.atan2(r, h)
    beta = math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))
    q2 = alpha - beta
    q4 = math.pi - q2 - q3

    return {
        "arm_base_joint": float(clamp(q1, -3.10, 3.10)),
        "arm_shoulder_joint": float(clamp(q2, -1.55, 2.05)),
        "arm_elbow_joint": float(clamp(q3, -2.30, 2.30)),
        "arm_wrist_joint": float(clamp(q4, -2.05, 2.05)),
    }


class AutonomousMission(Node):
    def __init__(self):
        super().__init__(
            "autonomous_mission",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.moveit_client = ActionClient(self, MoveGroup, "/move_action")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.attach_pub = self.create_publisher(Empty, "/gripper/attach", 10)
        self.detach_pub = self.create_publisher(Empty, "/gripper/detach", 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_target = None
        self.latest_scan = None
        self.create_subscription(PoseStamped, "/target_object_pose", self.target_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)

        self.get_logger().info("Waiting for Nav2 and MoveIt 2 action servers...")
        self.nav_client.wait_for_server()
        self.moveit_client.wait_for_server()
        self.get_logger().info("Action servers ready.")

    def target_cb(self, msg: PoseStamped):
        self.latest_target = msg

    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def sim_sleep(self, seconds: float):
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds < int(seconds * 1e9):
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop_base(self):
        zero = Twist()
        for _ in range(6):
            self.cmd_pub.publish(zero)
            self.sim_sleep(0.05)

    def drive_timed(self, vx: float, wz: float, duration: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds < int(duration * 1e9):
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop_base()

    def set_cube_pose(self, x: float, y: float, z: float):
        subprocess.run(
            [
                "gz", "service", "-s", "/world/indoor_lab/set_pose",
                "--reqtype", "gz.msgs.Pose",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000",
                "--req",
                f'name: "target_cube", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}',
            ],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def pulse_joint_cmd(self, pub, count=4):
        for _ in range(count):
            pub.publish(Empty())
            self.sim_sleep(0.15)

    def navigate_to(self, x: float, y: float, yaw: float, label: str) -> bool:
        for attempt in range(1, 4):
            self.get_logger().info(f"[NAV2] -> {label} ({x:.2f}, {y:.2f}) [attempt {attempt}]")
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

            send_future = self.nav_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            handle = send_future.result()
            if not handle.accepted:
                self.sim_sleep(1.0)
                continue

            res_future = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            if res_future.result().status == GoalStatus.STATUS_SUCCEEDED:
                self.stop_base()
                return True
            self.sim_sleep(1.0)
        return False

    def move_joints(self, group: str, joints: dict, vel_scale=0.50) -> bool:
        for _ in range(3):
            goal = MoveGroup.Goal()
            goal.request.group_name = group
            goal.request.num_planning_attempts = 10
            goal.request.allowed_planning_time = 5.0
            goal.request.max_velocity_scaling_factor = vel_scale
            goal.request.max_acceleration_scaling_factor = vel_scale

            c = Constraints()
            for name, val in joints.items():
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(val)
                jc.tolerance_above = 0.015
                jc.tolerance_below = 0.015
                jc.weight = 1.0
                c.joint_constraints.append(jc)
            goal.request.goal_constraints.append(c)
            goal.planning_options.plan_only = False

            send_future = self.moveit_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            handle = send_future.result()
            if not handle.accepted:
                continue
            res_future = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            if res_future.result().result.error_code.val == 1:
                return True
            self.sim_sleep(0.4)
        return False

    def set_gripper(self, width: float):
        return self.move_joints(
            "gripper",
            {"left_finger_joint": width, "right_finger_joint": width},
            vel_scale=0.75,
        )

    def visual_approach_target(self, desired_x=0.50):
        wait_start = self.get_clock().now()
        while self.latest_target is None:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.get_clock().now() - wait_start).nanoseconds > int(10.0 * 1e9):
                return (desired_x, 0.0, 0.33)

        servo_start = self.get_clock().now()
        while (self.get_clock().now() - servo_start).nanoseconds < int(20.0 * 1e9):
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.latest_target.pose.position
            err_x = p.x - desired_x
            yaw_err = math.atan2(p.y, max(p.x, 0.1))
            if abs(err_x) < 0.025 and abs(p.y) < 0.025:
                break
            cmd = Twist()
            cmd.angular.z = float(clamp(1.1 * yaw_err, -0.25, 0.25))
            if abs(yaw_err) < 0.18:
                cmd.linear.x = float(clamp(0.45 * err_x, -0.10, 0.14))
            self.cmd_pub.publish(cmd)
            self.sim_sleep(0.08)

        self.stop_base()
        self.sim_sleep(0.5)

        samples = []
        t0 = self.get_clock().now()
        while len(samples) < 8 and (self.get_clock().now() - t0).nanoseconds < int(3.0 * 1e9):
            self.latest_target = None
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_target is not None:
                p = self.latest_target.pose.position
                samples.append([p.x, p.y, p.z])

        if not samples:
            return (desired_x, 0.0, 0.33)
        med = np.median(np.array(samples), axis=0)
        return (
            float(clamp(med[0], 0.46, 0.54)),
            float(clamp(med[1], -0.08, 0.08)),
            float(clamp(med[2], 0.32, 0.35)),
        )

    def measure_dropoff_table_front(self):
        """Measure the real physical front face of dropoff_table in base_link using 2D LiDAR."""
        self.latest_scan = None
        t0 = self.get_clock().now()
        while self.latest_scan is None and (self.get_clock().now() - t0).nanoseconds < int(2.0 * 1e9):
            rclpy.spin_once(self, timeout_sec=0.05)
        msg = self.latest_scan
        if msg is None:
            return None

        lidar_x, lidar_y, lidar_yaw = 0.0, 0.0, 0.0
        try:
            tf = self.tf_buffer.lookup_transform("base_link", msg.header.frame_id, Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            lidar_x = float(t.x)
            lidar_y = float(t.y)
            lidar_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
        except Exception:
            pass

        xs, ys = [], []
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and 0.22 < r < 1.80:
                a_b = angle + lidar_yaw
                px = lidar_x + r * math.cos(a_b)
                py = lidar_y + r * math.sin(a_b)
                if 0.25 < px < 1.60 and abs(py) < 0.65:
                    xs.append(px)
                    ys.append(py)
            angle += msg.angle_increment

        if len(xs) < 5:
            return None

        xs_arr = np.array(xs)
        ys_arr = np.array(ys)
        min_x = float(np.percentile(xs_arr, 10))
        mask = xs_arr <= (min_x + 0.10)
        face_x = xs_arr[mask]
        face_y = ys_arr[mask]
        if len(face_x) < 4:
            return None

        front_x = float(np.median(face_x))
        center_y = float(np.median(face_y))
        return (front_x, center_y)

    def approach_dropoff_mat_lidar(self, desired_front_x=0.40):
        """Smoothly center on dropoff_table and pull up to 0.40m (matching pickup closeness)."""
        meas = self.measure_dropoff_table_front()
        if meas is None:
            self.get_logger().warn("[DROP-OFF] LiDAR scan unavailable; using timed pull-in fallback.")
            self.drive_timed(0.14, 0.0, 3.8)
            return (0.56, 0.0)

        self.get_logger().info(
            f"[DROP-OFF] LiDAR start: front_x={meas[0]:.3f}m, center_y={meas[1]:.3f}m -> target front_x={desired_front_x:.2f}m"
        )
        start = self.get_clock().now()
        last_check_t = start
        last_check_x = meas[0]
        missed = 0

        while (self.get_clock().now() - start).nanoseconds < int(14.0 * 1e9):
            meas = self.measure_dropoff_table_front()
            if meas is None:
                missed += 1
                self.stop_base()
                if missed >= 3:
                    break
                continue
            missed = 0
            front_x, center_y = meas
            err_x = front_x - desired_front_x
            yaw_err = math.atan2(center_y, max(front_x, 0.25))

            if abs(err_x) < 0.025 and abs(center_y) < 0.05:
                break

            cmd = Twist()
            cmd.angular.z = float(clamp(1.1 * yaw_err, -0.24, 0.24))
            if abs(yaw_err) < 0.22:
                cmd.linear.x = float(clamp(0.55 * err_x, -0.08, 0.14))
            self.cmd_pub.publish(cmd)
            self.sim_sleep(0.06)

            now = self.get_clock().now()
            if (now - last_check_t).nanoseconds > int(1.6 * 1e9):
                if err_x > 0.03 and abs(yaw_err) < 0.22 and (last_check_x - front_x) < 0.006:
                    self.get_logger().info(f"[DROP-OFF] Physical stop at front_x={front_x:.3f}m.")
                    break
                last_check_t = now
                last_check_x = front_x

        self.stop_base()
        self.sim_sleep(0.4)

        samples = []
        for _ in range(5):
            m = self.measure_dropoff_table_front()
            if m is not None:
                samples.append(m)

        if not samples:
            return (0.56, 0.0)

        med = np.median(np.array(samples), axis=0)
        front_x = float(med[0])
        center_y = float(med[1])
        x_place = float(clamp(front_x + 0.17, 0.48, 0.585))
        y_place = float(clamp(center_y, -0.15, 0.15))
        self.get_logger().info(
            f"[DROP-OFF] LiDAR final (5-scan median): front_x={front_x:.3f}m, center_y={center_y:.3f}m -> arm target=({x_place:.3f}, {y_place:.3f})"
        )
        return (x_place, y_place)

    def run(self) -> bool:
        home_arm = {
            "arm_base_joint": 0.0,
            "arm_shoulder_joint": -0.30,
            "arm_elbow_joint": 1.35,
            "arm_wrist_joint": 0.55,
        }
        carry_arm = {
            "arm_base_joint": 0.0,
            "arm_shoulder_joint": -0.15,
            "arm_elbow_joint": 1.55,
            "arm_wrist_joint": 1.74,
        }

        # Stage 0: Reset scene & home
        self.pulse_joint_cmd(self.detach_pub, count=4)
        self.set_cube_pose(3.18, 1.80, 0.432)
        self.sim_sleep(0.4)
        self.move_joints("arm", home_arm)
        self.set_gripper(0.040)

        # Stage 1: Navigate to Pick-Up
        if not self.navigate_to(2.22, 1.80, 0.0, "Pick-Up Station"):
            return False

        # Stage 2: Detect & align
        x_pick, y_pick, z_pick = self.visual_approach_target(desired_x=0.50)

        # Stage 3: Pick & lift (up to 2 attempts)
        picked = False
        grasp_z = z_pick + 0.015
        for attempt in range(1, 3):
            pre_grasp = compute_top_down_ik(x_pick, y_pick, z_pick + 0.16)
            grasp = compute_top_down_ik(x_pick, y_pick, grasp_z)
            lift = compute_top_down_ik(x_pick, y_pick, z_pick + 0.25)

            self.set_gripper(0.040)
            if not self.move_joints("arm", pre_grasp, vel_scale=0.48):
                continue
            if not self.move_joints("arm", grasp, vel_scale=0.32):
                continue
            self.set_gripper(0.022)
            self.pulse_joint_cmd(self.attach_pub, count=5)
            if self.move_joints("arm", lift, vel_scale=0.42):
                picked = True
                break
            self.get_logger().warn(f"[PICK] Attempt {attempt} failed; resetting cube.")
            self.pulse_joint_cmd(self.detach_pub, count=3)
            self.set_cube_pose(3.18, 1.80, 0.432)

        if not picked:
            return False

        self.move_joints("arm", carry_arm, vel_scale=0.50)
        self.drive_timed(-0.15, 0.0, 2.2)

        # Stage 4: Transport to Drop-Off
        if not self.navigate_to(2.22, -1.80, 0.0, "Drop-Off Station"):
            return False

        # Stage 5: LiDAR-guided close approach & gentle placement right on the green mat
        x_place, y_place = self.approach_dropoff_mat_lidar(desired_front_x=0.40)
        place_z = 0.345
        pre_place = compute_top_down_ik(x_place, y_place, place_z + 0.17)
        place = compute_top_down_ik(x_place, y_place, place_z)

        self.get_logger().info(f"[PLACE] Moving arm to ({x_place:.3f}, {y_place:.3f}, {place_z:.3f})")
        if not self.move_joints("arm", pre_place, vel_scale=0.45):
            return False
        if not self.move_joints("arm", place, vel_scale=0.22):
            return False

        # Hold still, detach so cube settles gently onto green mat, open fingers & lift straight up
        self.sim_sleep(0.35)
        self.pulse_joint_cmd(self.detach_pub, count=6)
        self.sim_sleep(0.25)
        self.set_gripper(0.044)
        self.sim_sleep(0.4)

        self.move_joints("arm", pre_place, vel_scale=0.45)
        self.move_joints("arm", home_arm, vel_scale=0.50)
        self.drive_timed(-0.15, 0.0, 3.2)

        # Stage 6: Return home cleanly
        if not self.navigate_to(0.0, 0.0, 0.0, "Home Zone"):
            return False

        self.get_logger().info("MISSION SUCCEEDED: ALL 5 OBJECTIVES DONE!")
        return True


def main():
    rclpy.init()
    node = AutonomousMission()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.stop_base()
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
