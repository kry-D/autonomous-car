#!/usr/bin/env python3
"""Render the simulated vehicle and align its lidar with odometry in RViz2."""
from math import atan2, cos, isfinite, sin

import signal
import struct
from collections import deque
from copy import copy
from time import monotonic

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField
from display_geometry import scan_segments
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

TOPIC = "/model/project_car"
BODY_FRAME = "project_car/rviz_body"
from mission_track import LIDAR_OFFSET

LIDAR_X = LIDAR_OFFSET
LIDAR_Z = 0.74

# Positions and sizes in the vehicle frame. The light front edge shows its heading.
BODY_PARTS = (
    ((-0.15, 0.0, 0.16), (2.02, 1.00, 0.50), (0.28, 0.56, 0.97)),
    ((-0.31, 0.0, 0.45), (0.89, 0.78, 0.14), (0.44, 0.72, 1.00)),
    ((0.13, 0.0, 0.50), (0.17, 0.74, 0.08), (0.10, 0.23, 0.38)),
    ((0.80, 0.0, 0.41), (0.12, 0.89, 0.08), (0.91, 0.96, 1.00)),
    *(((x, y, -0.02), (0.61, 0.25, 0.61), (0.07, 0.09, 0.13))
      for x in (-0.957, 0.554) for y in (-0.625, 0.625)),
    ((LIDAR_X, 0.0, LIDAR_Z), (0.17, 0.17, 0.11), (1.00, 0.52, 0.31)),
)


class VehicleDisplay(Node):
    def __init__(self):
        super().__init__("rviz_vehicle")
        self.odom = None
        self.yaw = 0.0
        self.raw_pose = None
        self.origin = (0.0, 0.0, 0.0)
        self.rebase_requested = None
        self.rebase_ready = False
        self.tf = TransformBroadcaster(self)
        self.mount_tf = StaticTransformBroadcaster(self)
        self.mount_frames = set()
        self.first_odom_s = None
        self.pose_history = deque(maxlen=600)
        self.pending_scan = None
        self.preview_check_at = 0.0
        self.preview_allowed = False
        self.preview_at = 0.0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, f"{TOPIC}/vehicle", qos)
        self.ray_pub = self.create_publisher(MarkerArray, "/car/lidar_rays",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.odom_pub = self.create_publisher(Odometry, f"{TOPIC}/odometry", 10)
        self.create_subscription(Odometry, f"{TOPIC}/odometry_raw", self.on_odometry, 10)
        self.create_service(Trigger, "/car/rebase_odometry", self.rebase_odometry)
        self.preview = self.create_publisher(Image, "/car/stop_view", qos_profile_sensor_data)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_view = self.create_publisher(LaserScan, "/car/scan_view", latest)
        self.cloud_view = self.create_publisher(PointCloud2, "/car/lidar_points", latest)
        self.create_subscription(Image, "/car/camera", self.on_preview,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, "/car/scan", self.on_scan, latest)

    def on_odometry(self, odom):
        if not odom.header.frame_id:
            return
        first = self.odom is None
        if first:
            self.first_odom_s = self.stamp_s(odom.header.stamp)
        pose = odom.pose.pose
        q = pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        pos = pose.position
        self.raw_pose = pos.x, pos.y, yaw
        if self.rebase_requested is not None:
            age = monotonic() - self.rebase_requested
            motion = odom.twist.twist
            if age > 8:
                self.rebase_requested = None
            elif (abs(motion.linear.x) < 0.01 and abs(motion.linear.y) < 0.01
                  and abs(motion.angular.z) < 0.02):
                self.origin = self.raw_pose
                self.pose_history.clear()
                self.pending_scan = None
                self.first_odom_s = self.stamp_s(odom.header.stamp)
                self.rebase_requested = None
                self.rebase_ready = True
        ox, oy, origin_yaw = self.origin
        dx, dy = pos.x - ox, pos.y - oy
        c, s = cos(origin_yaw), sin(origin_yaw)
        pos.x, pos.y = c * dx + s * dy, -s * dx + c * dy
        self.yaw = atan2(sin(yaw - origin_yaw), cos(yaw - origin_yaw))
        q.x = q.y = 0.0
        q.z, q.w = sin(self.yaw / 2), cos(self.yaw / 2)
        self.odom = odom
        stamp=odom.header.stamp
        sample=(stamp.sec*10**9+stamp.nanosec,pos.x,pos.y,pos.z,self.yaw)
        if self.pose_history and self.pose_history[-1][0]==sample[0]:
            self.pose_history[-1]=sample
        else:
            self.pose_history.append(sample)
        self.odom_pub.publish(odom)
        self.send_transform(BODY_FRAME, odom.header.stamp)
        self.publish_ready_scan()
        if first:
            markers = MarkerArray()
            for identifier, (position, size, color) in enumerate(BODY_PARTS):
                marker = Marker()
                marker.header.frame_id = BODY_FRAME
                marker.ns = "vehicle"
                marker.id = identifier
                marker.type = Marker.CYLINDER if identifier == len(BODY_PARTS) - 1 else Marker.CUBE
                marker.action = Marker.ADD
                marker.frame_locked = True
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
                marker.pose.orientation.w = 1.0
                marker.scale.x, marker.scale.y, marker.scale.z = size
                marker.color.r, marker.color.g, marker.color.b = color
                marker.color.a = 1.0
                markers.markers.append(marker)
            self.marker_pub.publish(markers)

    def on_preview(self, image):
        # Query the DDS graph once a second, not on every camera frame.
        now = monotonic()
        if now >= self.preview_check_at:
            self.preview_check_at = now + 1.0
            self.preview_allowed = self.count_publishers("/car/stop_view") == 1
        if self.preview_allowed and now >= self.preview_at and self.preview.get_subscription_count():
            self.preview_at = now + 0.2
            self.preview.publish(image)

    def rebase_odometry(self, _request, response):
        response.success = self.rebase_ready
        if self.rebase_ready:
            self.rebase_ready = False
            response.message = "Odometry origin reset from a stationary sample"
        else:
            if self.rebase_requested is None:
                self.rebase_requested = monotonic()
            response.message = "Waiting for stationary odometry after reset"
        return response

    @staticmethod
    def stamp_s(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_scan(self, scan):
        if not scan.header.frame_id:
            return
        if scan.header.frame_id not in self.mount_frames:
            mount = TransformStamped()
            mount.header.frame_id = BODY_FRAME
            mount.child_frame_id = scan.header.frame_id
            mount.transform.translation.x = LIDAR_X
            mount.transform.translation.z = LIDAR_Z
            mount.transform.rotation.w = 1.0
            self.mount_tf.sendTransform(mount)
            self.mount_frames.add(scan.header.frame_id)
        self.pending_scan = scan
        self.publish_ready_scan()

    def publish_ready_scan(self):
        scan = self.pending_scan
        if scan is None or self.odom is None:
            return
        start = self.stamp_s(scan.header.stamp)
        # LaserScan can require a transform at the last ray as well as the
        # first. Forward only after dynamic body TF spans that entire interval.
        end_ns = (scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
                  + round(max(0.0, scan.time_increment) * max(0, len(scan.ranges) - 1) * 10**9))
        if start < self.first_odom_s:
            self.pending_scan = None
            return
        stamp = self.odom.header.stamp
        if stamp.sec * 10**9 + stamp.nanosec < end_ns:
            return
        self.pending_scan = None
        self.scan_view.publish(scan)
        segments=scan_segments(scan,self.pose_history,LIDAR_X,LIDAR_Z)
        cloud=PointCloud2()
        cloud.header=copy(scan.header)
        cloud.header.frame_id=self.odom.header.frame_id
        cloud.height=1
        cloud.width=len(segments)
        cloud.fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1)
                      for i,name in enumerate(("x","y","z"))]
        cloud.is_bigendian=False
        cloud.point_step=12
        cloud.row_step=12*cloud.width
        cloud.is_dense=True
        cloud.data=b"".join(struct.pack("<fff",*point) for _,point in segments)
        self.cloud_view.publish(cloud)
        if not self.ray_pub.get_subscription_count():
            return
        rays = Marker()
        rays.header=copy(cloud.header)
        rays.ns = "lidar"
        rays.type = Marker.LINE_LIST
        rays.action = Marker.ADD
        rays.frame_locked = False
        rays.pose.orientation.w = 1.0
        rays.scale.x = 0.036
        rays.color.r, rays.color.g, rays.color.b, rays.color.a = 0.35, 0.82, 1.0, 0.55
        rays.lifetime.nanosec = 250_000_000
        for origin,point in segments[::3]:
            rays.points.extend((Point(x=origin[0],y=origin[1],z=origin[2]),
                                Point(x=point[0],y=point[1],z=point[2])))
        if not rays.points:
            rays.action = Marker.DELETE
        self.ray_pub.publish(MarkerArray(markers=[rays]))

    def send_transform(self, child_frame, stamp, forward=0.0, height=0.0):
        odom = self.odom
        position = odom.pose.pose.position
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = odom.header.frame_id
        transform.child_frame_id = child_frame
        translation = transform.transform.translation
        translation.x = position.x + forward * cos(self.yaw)
        translation.y = position.y + forward * sin(self.yaw)
        translation.z = position.z + height
        transform.transform.rotation.z = sin(self.yaw / 2)
        transform.transform.rotation.w = cos(self.yaw / 2)
        self.tf.sendTransform(transform)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VehicleDisplay()
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
