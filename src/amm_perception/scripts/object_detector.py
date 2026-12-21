#!/usr/bin/env python3
"""RGB-D red target object detector with 3D deprojection and TF2 pose output."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
import tf2_ros


def transform_point(p_xyz, tf_stamped):
    t = tf_stamped.transform.translation
    q = tf_stamped.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rot = np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),       2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w),       2.0 * (y * z + x * w),       1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)
    return rot @ np.array(p_xyz, dtype=float) + np.array([t.x, t.y, t.z], dtype=float)


class TargetObjectDetector(Node):
    def __init__(self):
        super().__init__("target_object_detector")
        self.declare_parameter("half_object_depth", 0.0275)
        self.declare_parameter("min_contour_area", 100.0)
        self.half_depth = float(self.get_parameter("half_object_depth").value)
        self.min_area = float(self.get_parameter("min_contour_area").value)

        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None
        self.cam_frame = "camera_optical_frame"
        self.latest_depth = None
        self.latest_depth_enc = None
        self.last_log_ns = 0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, "/camera/camera_info", self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_raw", self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.rgb_cb, qos_profile_sensor_data)

        self.pose_base_pub = self.create_publisher(PoseStamped, "/target_object_pose", 10)
        self.pose_map_pub = self.create_publisher(PoseStamped, "/target_object_pose_map", 10)
        self.marker_pub = self.create_publisher(Marker, "/target_object_marker", 10)
        self.debug_pub = self.create_publisher(Image, "/perception/debug_image", 10)

        self.get_logger().info("TargetObjectDetector started. Waiting for RGB-D frames...")

    def info_cb(self, msg: CameraInfo):
        self.fx = float(msg.k[0])
        self.fy = float(msg.k[4])
        self.cx = float(msg.k[2])
        self.cy = float(msg.k[5])
        if msg.header.frame_id:
            self.cam_frame = msg.header.frame_id

    def depth_cb(self, msg: Image):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.latest_depth_enc = msg.encoding
        except Exception as exc:
            self.get_logger().warn(f"Depth decode failed: {exc}")

    def rgb_cb(self, msg: Image):
        if self.fx is None or self.latest_depth is None:
            return

        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # Red target mask (wraps around HSV hue 0 / 180)
        mask1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        debug_img = bgr.copy()

        if not contours:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8"))
            return

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < self.min_area:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8"))
            return

        m = cv2.moments(largest)
        if m["m00"] <= 1e-6:
            return
        u = int(m["m10"] / m["m00"])
        v = int(m["m01"] / m["m00"])
        bx, by, bw, bh = cv2.boundingRect(largest)

        # Extract robust median depth from eroded object mask
        obj_mask = np.zeros(mask.shape, dtype=np.uint8)
        cv2.drawContours(obj_mask, [largest], -1, 255, thickness=-1)
        eroded = cv2.erode(obj_mask, np.ones((3, 3), np.uint8), iterations=1)
        sample_mask = eroded if np.count_nonzero(eroded) >= 15 else obj_mask

        depth_vals = self.latest_depth[sample_mask > 0].astype(np.float64)
        if self.latest_depth_enc == "16UC1":
            depth_vals = depth_vals / 1000.0
        valid = depth_vals[np.isfinite(depth_vals) & (depth_vals > 0.12) & (depth_vals < 4.0)]
        if valid.size == 0:
            return

        z_cam = float(np.median(valid)) + self.half_depth
        x_cam = (u - self.cx) * z_cam / self.fx
        y_cam = (v - self.cy) * z_cam / self.fy

        now_msg = self.get_clock().now().to_msg()

        # Transform to base_link
        try:
            tf_base = self.tf_buffer.lookup_transform("base_link", self.cam_frame, rclpy.time.Time())
            p_base = transform_point([x_cam, y_cam, z_cam], tf_base)
        except Exception as exc:
            self.get_logger().warn(f"TF lookup base_link <- {self.cam_frame} failed: {exc}")
            return

        pose_base = PoseStamped()
        pose_base.header.stamp = now_msg
        pose_base.header.frame_id = "base_link"
        pose_base.pose.position.x = float(p_base[0])
        pose_base.pose.position.y = float(p_base[1])
        pose_base.pose.position.z = float(p_base[2])
        pose_base.pose.orientation.w = 1.0
        self.pose_base_pub.publish(pose_base)

        # Publish RViz2 3D Marker
        marker = Marker()
        marker.header = pose_base.header
        marker.ns = "target_object"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = pose_base.pose
        marker.scale.x = 0.06
        marker.scale.y = 0.06
        marker.scale.z = 0.06
        marker.color.r = 1.0
        marker.color.g = 0.1
        marker.color.b = 0.1
        marker.color.a = 0.9
        self.marker_pub.publish(marker)

        # Also transform to map frame for global verification
        p_map_str = "N/A"
        try:
            tf_map = self.tf_buffer.lookup_transform("map", self.cam_frame, rclpy.time.Time())
            p_map = transform_point([x_cam, y_cam, z_cam], tf_map)
            pose_map = PoseStamped()
            pose_map.header.stamp = now_msg
            pose_map.header.frame_id = "map"
            pose_map.pose.position.x = float(p_map[0])
            pose_map.pose.position.y = float(p_map[1])
            pose_map.pose.position.z = float(p_map[2])
            pose_map.pose.orientation.w = 1.0
            self.pose_map_pub.publish(pose_map)
            p_map_str = f"({p_map[0]:.3f}, {p_map[1]:.3f}, {p_map[2]:.3f})"
        except Exception:
            pass

        # Annotate debug camera image
        cv2.rectangle(debug_img, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
        cv2.drawMarker(debug_img, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 14, 2)
        label = f"base_link: ({p_base[0]:.2f}, {p_base[1]:.2f}, {p_base[2]:.2f})m"
        cv2.putText(debug_img, label, (max(10, bx - 40), max(25, by - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8"))

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_log_ns > 2_000_000_000:
            self.last_log_ns = now_ns
            self.get_logger().info(
                f"DETECTED target_cube | base_link=({p_base[0]:.3f}, {p_base[1]:.3f}, {p_base[2]:.3f}) "
                f"| map={p_map_str} | area={area:.0f}px"
            )


def main():
    rclpy.init()
    node = TargetObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
