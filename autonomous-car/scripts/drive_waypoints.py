#!/usr/bin/env python3
"""Drive the marked Gazebo route using simulated GNSS, odometry, a camera and lidar."""
from argparse import ArgumentParser
import json
import signal
from decision_status import motion_state, snapshot
from std_msgs.msg import String
from drive_checks import scan_points, sign_matches_map, standstill_since, sample_current, matches_finish
from math import atan2, cos, hypot, isfinite, pi, radians, sin
from time import monotonic

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, LaserScan, NavSatFix

import cv2
from lane_detector import detect_centerline
from markings import classify_marking
from rosgraph_msgs.msg import Clock
from mission_track import (
    PASSING_LANE_Y, RIGHT_LANE_Y, STOP_HOLD_X, STOP_XY, TURN_DIRECTIONS,
    TURN_START, LIDAR_OFFSET, branch_yaw, mission_waypoints,
)
from stop_detector import stop_candidates

TOPIC = "/model/project_car"
WAYPOINTS = ((2.0, 0.0, 0.08), (4.0, 0.6, 0.12))
GPS_ORIGIN = (31.5, 34.999894739)
GPS_TARGETS = ((31.5, 34.999915791, 0.08), (31.500005411, 34.999936843, 0.12))


def gps_offset(latitude, longitude):
    """Convert degrees to local east and north metres around the track start."""
    lat0, lon0 = map(radians, GPS_ORIGIN)
    lat, lon = radians(latitude), radians(longitude)
    a, e2 = 6378137.0, 0.00669437999014
    w = (1 - e2 * sin(lat0) ** 2) ** 0.5
    east = a / w * cos(lat0) * wrap_angle(lon - lon0)
    north = a * (1 - e2) / w ** 3 * (lat - lat0)
    return east, north


def wrap_angle(angle):
    return atan2(sin(angle), cos(angle))


class RouteDriver(Node):
    def __init__(self, scenario, turn_direction):
        super().__init__("drive_waypoints")
        self.scenario = scenario
        self.last_command = (None, None)
        self.stop_reason = ""
        self.bypass_blocked = False
        self.lane_check = None
        self.detour_side = None
        self.final_stationary = None
        self.status_key = None
        self.next_status = 0.0
        self.status_num = 0
        self.turn_direction = turn_direction
        self.marking = "unknown"
        self.mark_candidate = "unknown"
        self.mark_hits = 0
        self.marking_decision = None
        self.solid_hits = 0
        self.solid_confirmed = False
        self.gps_fix = None
        self.use_gps = scenario in ("gps", "mission", "marking")
        self.use_stop = scenario in ("baseline", "stop", "mission")
        self.use_avoidance = scenario in ("obstacle", "blocked", "mission", "marking")
        self.waypoints = WAYPOINTS
        if scenario == "mission":
            self.waypoints = mission_waypoints(turn_direction)
        elif scenario == "marking":
            self.waypoints = ((26.0, RIGHT_LANE_Y, 0.22),)
        elif self.use_gps:
            self.waypoints = tuple((*gps_offset(lat, lon), tolerance) for lat, lon, tolerance in GPS_TARGETS)
        elif self.use_avoidance:
            self.waypoints = ((12.0, 0.0, 0.20),)
        self.detouring = False
        self.branch_bypass = None
        self.mission_bypass = None
        self.mission_paths = []
        self.completed_detours = 0
        self.gps_xy = None
        self.scan = None
        self.stop_hits = 0
        self.holding = False
        self.still_since = None
        self.stamps = {}
        self.arrivals = {}
        self.started_sim = None
        self.pending = None
        self.clock_s = None
        self.clock_wall = None
        self.sensor_wait_since = None
        self.sensor_wait_sim = None
        self.missing_inputs = ()
        self.last_camera_stamp = None
        self.camera_warm_hits = 0
        self.camera_warm_ready = False
        self.next_path_view = 0.0
        self.next_preview = 0.0
        self.stop_confirmed_at = None
        self.stop_confirmed = False
        self.stop_completed = False
        self.first_stop_range = None
        self.camera = CvBridge()
        self.odom = None
        self.create_subscription(LaserScan, "/car/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, "/car/gps", self.on_gps, qos_profile_sensor_data)
        latest_image = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, "/car/camera", self.on_image, latest_image)
        self.annotated = self.create_publisher(Image, "/car/stop_view", qos_profile_sensor_data)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.command = self.create_publisher(Twist, f"{TOPIC}/cmd_vel", 10)
        self.subscription = self.create_subscription(
            Odometry, f"{TOPIC}/odometry", self.on_odometry, 10
        )
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "/car/decision_status", path_qos)
        self.route_pub = self.create_publisher(Path, f"{TOPIC}/route", path_qos)
        self.actual_pub = self.create_publisher(Path, f"{TOPIC}/trajectory",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.trajectory = Path()
        self.timer = self.create_timer(0.05, self.step)
        self.pose = None
        self.start_wait = monotonic()
        self.started = None
        self.goal = 0
        self.exit_code = None
        self.emit_status(monotonic())
        self.get_logger().info("Waiting for odometry and the command bridge")

    def on_clock(self, message):
        clock = message.clock.sec + message.clock.nanosec * 1e-9
        if self.clock_s is None or clock > self.clock_s:
            self.clock_s, self.clock_wall = clock, monotonic()

    def send_command(self, cmd):
        self.command.publish(cmd)
        self.last_command = (cmd.linear.x, cmd.angular.z)

    def accept(self, name, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp <= self.stamps.get(name, -1):
            return False
        self.stamps[name] = stamp
        self.arrivals[name] = monotonic()
        return True

    def on_odometry(self, message):
        previous = self.stamps.get("odom")
        if not message.header.frame_id or not self.accept("odom", message):
            return
        if previous is not None and self.stamps["odom"] - previous > 0.25:
            self.still_since = None
        pose = message.pose.pose
        if not all(map(isfinite, (pose.position.x, pose.position.y, pose.orientation.x,
                                  pose.orientation.y, pose.orientation.z, pose.orientation.w,
                                  message.twist.twist.linear.x, message.twist.twist.linear.y,
                                  message.twist.twist.angular.z))):
            self.arrivals.pop("odom", None)
            if self.started is not None and self.pending is None:
                self.halt(1, "Invalid odometry", "Odometry reported invalid values.")
            return
        self.odom = message
        q = pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = pose.position.x, pose.position.y, yaw
        if self.holding or self.pending:
            twist = message.twist.twist
            self.still_since = standstill_since(self.still_since, self.stamps["odom"],
                                                hypot(twist.linear.x, twist.linear.y), twist.angular.z)
        if self.trajectory.header.frame_id != message.header.frame_id:
            self.trajectory = Path()
            self.publish_route(message.header)
        self.trajectory.header = message.header
        if self.trajectory.poses:
            last = self.trajectory.poses[-1].pose.position
            if hypot(pose.position.x - last.x, pose.position.y - last.y) < 0.02:
                return
        sample = PoseStamped()
        sample.header = message.header
        sample.pose = pose
        self.trajectory.poses.append(sample)
        # Keep the trajectory in memory and bound visualization
        # serialization and DDS traffic. Camera/control callbacks must not wait
        # for thousands of poses to be copied into RViz on every odometry tick.
        now = monotonic()
        if now >= self.next_path_view and self.actual_pub.get_subscription_count():
            self.next_path_view = now + 0.2
            view = Path()
            view.header = self.trajectory.header
            view.poses = self.trajectory.poses[::5]
            if view.poses[-1] is not self.trajectory.poses[-1]:
                view.poses.append(self.trajectory.poses[-1])
            self.actual_pub.publish(view)

    def publish_route(self, header):
        route = Path()
        route.header = header
        origin_y = RIGHT_LANE_Y if self.scenario in ("mission", "marking") else 0.0
        waypoints = self.waypoints
        if self.branch_bypass:
            side = TURN_DIRECTIONS[self.turn_direction]
            goal_x, goal_y, _ = waypoints[-1]
            start = self.branch_bypass[0]
            samples = [start + (side * goal_y - start) * i / 24 for i in range(25)]
            waypoints = (*waypoints[:-1], *(
                (goal_x - side * (self.mission_lane_y(p, self.branch_bypass) - RIGHT_LANE_Y), side * p, 0)
                for p in samples))
        for x, y, _ in ((0.0, origin_y, 0.0), *self.mission_paths, *waypoints):
            marker = PoseStamped()
            marker.header = header
            marker.pose.position.x = x
            marker.pose.position.y = y - origin_y
            marker.pose.orientation.w = 1.0
            route.poses.append(marker)
        self.route_pub.publish(route)

    def on_gps(self, message):
        if message.status.status < 0 or not all(map(isfinite, (message.latitude, message.longitude))):
            return
        if not self.accept("gps", message):
            return
        self.gps_fix = message.latitude, message.longitude
        self.gps_xy = gps_offset(*self.gps_fix)

    def on_scan(self, message):
        if not self.accept("scan", message):
            return
        self.scan = scan_points(message.ranges, message.range_min, message.range_max,
                                message.angle_min, message.angle_increment, getattr(message, "angle_max", None))
        if self.scan is None and self.pending is None:
            self.halt(1, "Invalid lidar scan", "Lidar coverage unavailable: too few rays, invalid angular coverage, or invalid readings. Driving is disabled.")

    def on_image(self, message):
        # Check the clock before committing either the watermark or freshness.
        # Before /clock arrives no frame can be proved current; the next valid
        # frame remains eligible even after a bogus first timestamp.
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.clock_s is None or not -0.35 <= self.clock_s - stamp <= 0.5:
            return False
        previous_camera_stamp = self.last_camera_stamp
        previous_camera_wall = self.arrivals.get("image")
        if not self.accept("image", message):
            return False
        if self.holding and self.last_camera_stamp is not None and stamp - self.last_camera_stamp > 1.0:
            self.still_since = None
        if self.last_camera_stamp is not None:
            gap = stamp - self.last_camera_stamp
            if gap > 0.25:
                self.solid_hits = self.mark_hits = 0
                self.marking = "unknown"
            # Rendering may skip several 15 Hz frames. Require three mapped
            # detections, but use the same 0.5 s horizon as camera freshness.
            if gap > 0.5:
                self.stop_hits = 0
        self.last_camera_stamp = stamp
        frame = self.camera.imgmsg_to_cv2(message, "bgr8")
        if self.scenario in ("marking", "mission"):
            label = classify_marking(frame)
            self.mark_hits = self.mark_hits + 1 if label == self.mark_candidate else 1
            self.mark_candidate = label
            self.marking = label if self.mark_hits >= 3 else "unknown"
        boxes = list(stop_candidates(frame))
        box = boxes[0] if boxes else None
        qualified = bool(box and box[2] >= 80)
        if self.scenario == "mission":
            match = next((candidate for candidate in boxes if self.pose is not None
                          and sign_matches_map(candidate, frame.shape[1], self.gps_xy, self.pose[2], STOP_XY)), None)
            qualified = match is not None
            box = match or box
        if box:
            if (self.scenario in ("stop", "mission") and self.started and self.first_stop_range is None
                    and (self.scenario != "mission" or self.gps_xy is not None)):
                px, py = self.gps_xy if self.scenario == "mission" else self.pose[:2]
                yaw = self.pose[2]
                sign_x, sign_y = STOP_XY if self.scenario == "mission" else (4.3, -0.95)
                self.first_stop_range = hypot(sign_x - px - 0.889 * cos(yaw),
                                              sign_y - py - 0.889 * sin(yaw))
                self.get_logger().info(
                    f"First STOP contour: estimated horizontal range {self.first_stop_range:.2f} m")
            x, y, width, height = box
            cv2.rectangle(frame, (x, y), (x + width, y + height), (0, 255, 0), 2)
            cv2.putText(frame, "STOP", (x, max(16, y - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 0), 1)
        self.stop_hits = self.stop_hits + 1 if qualified else 0
        if self.stop_hits >= 3:
            self.stop_confirmed_at = self.gps_xy if self.scenario == "mission" else None
            self.stop_confirmed = True
        if self.scenario == "mission" and self.goal == len(self.waypoints) - 1:
            self.read_centerline(frame)
        if self.scenario == "marking":
            cv2.putText(frame, self.marking_decision or self.marking, (15, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        now = monotonic()
        if now >= self.next_preview and self.annotated.get_subscription_count():
            self.next_preview = now + 0.2
            annotated = self.camera.cv2_to_imgmsg(frame, "bgr8")
            annotated.header = message.header
            self.annotated.publish(annotated)
        if self.started is None:
            stable = (previous_camera_stamp is not None and previous_camera_wall is not None
                      and stamp - previous_camera_stamp <= 0.5
                      and self.arrivals["image"] - previous_camera_wall < 2.5)
            self.camera_warm_hits = min(3, self.camera_warm_hits + 1) if stable else 1
            self.camera_warm_ready = self.camera_warm_hits >= 3
        return True

    def read_centerline(self, frame):
        contour = detect_centerline(frame)
        self.solid_hits = self.solid_hits + 1 if contour is not None else 0
        if contour is not None:
            cv2.drawContours(frame, [contour], -1, (255, 235, 25), 2)
        confirmed_now = self.solid_hits >= 3 and not self.solid_confirmed
        if confirmed_now:
            self.solid_confirmed = True
            self.get_logger().info("Solid centerline confirmed by camera")
        if self.solid_confirmed:
            cv2.putText(frame, "SOLID CENTERLINE", (20, 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.72, (255, 235, 25), 2)
    def stale_inputs(self, now):
        required = ["odom", "scan"]
        if self.use_stop or self.scenario == "marking":
            required.append("image")
        if self.use_gps:
            required.append("gps")
        if self.clock_s is None or now - self.clock_wall >= 2.5:
            return ("clock",)
        return tuple(name for name in required
                     if (name == "scan" and self.scan is None)
                     or (name == "image" and self.started is None and not self.camera_warm_ready)
                     or not sample_current(self.stamps, self.arrivals, [name], self.clock_s, now))

    def detour_mission(self, x, y, yaw):
        # Check occupancy against the marked lanes, even when the car is angled.
        forward_x, forward_y = cos(yaw), sin(yaw)
        points = [((0.889 + forward) * forward_x - lateral * forward_y,
                   y + (0.889 + forward) * forward_y + lateral * forward_x)
                  for forward, lateral in self.scan]
        detection_range = 8.4 if self.scenario == "mission" else 6.7
        blocked = [dx for dx, track_y in points
                   if 0 < dx <= detection_range and abs(track_y - RIGHT_LANE_Y) < 0.92]
        if not blocked:
            return False
        near = min(blocked)
        self.lane_check = None
        if self.marking == "solid":
            self.marking_decision = "stop_solid"
            self.halt(0 if self.scenario == "marking" else 1, "Marking decision: stop_solid",
                      "The camera confirmed a solid centerline. Crossing is prohibited.", bypass_blocked=True)
            return True
        occupied = any(0 < dx <= near + 1.2 and 0.20 < track_y < 3.55 for dx, track_y in points)
        self.lane_check = {"side": "left", "occupied": occupied, "at_s": self.clock_s}
        if occupied:
            if self.scenario == "marking":
                self.marking_decision = "stop_occupied"
            self.halt(0 if self.scenario == "marking" else 1, f"Stopped: left passing lane occupied at ({x:.3f}, {y:.3f})", "Lidar detected obstacles in the current lane and the left passing corridor.", bypass_blocked=True)
            return True
        if self.scenario == "marking":
            self.marking_decision = "pass_" + self.marking
        obstacle_x = x + near
        return_end = obstacle_x + (10.3 if self.scenario == "mission" else 9.0)
        self.mission_bypass = (x, obstacle_x - 0.7, obstacle_x + 2.5, return_end)
        end_x = self.mission_bypass[-1]
        self.mission_paths.extend(
            (point, self.mission_lane_y(point, self.mission_bypass), 0.0)
            for point in (x + (end_x - x) * i / 24 for i in range(25))
        )
        self.detouring = True
        self.publish_route(self.odom.header)
        self.get_logger().info(f"Detour selected (left) at x={x:.2f}")
        return False

    @staticmethod
    def mission_lane_y(x, bypass=None):
        if bypass is None:
            return RIGHT_LANE_Y
        begin, passing, returning, end = bypass
        if end is None and x >= passing:
            return PASSING_LANE_Y
        if x < passing:
            progress = max(0.0, (x - begin) / (passing - begin))
        elif x < returning:
            progress = 1.0
        else:
            progress = max(0.0, (end - x) / (end - returning))
        blend = (1 - cos(pi * progress)) / 2
        return RIGHT_LANE_Y + (PASSING_LANE_Y - RIGHT_LANE_Y) * blend

    def mission_turn_target(self, x, y):
        side = TURN_DIRECTIONS[self.turn_direction]
        exit_x, exit_y, _ = self.waypoints[-2]
        radius = exit_x - TURN_START
        progress = max(0.0, min(pi / 2, atan2(x - TURN_START, radius - side * (y - RIGHT_LANE_Y))))
        lookahead = 1.35
        remaining = radius * (pi / 2 - progress)
        if lookahead < remaining:
            angle = progress + lookahead / radius
            return (TURN_START + radius * sin(angle),
                    RIGHT_LANE_Y + side * radius * (1 - cos(angle)))
        return exit_x, exit_y + side * (lookahead - remaining)

    def avoid_branch_obstacle(self, x, y, yaw):
        side = TURN_DIRECTIONS[self.turn_direction]
        goal_x, goal_y, _ = self.waypoints[-1]
        along = side * y
        lateral = RIGHT_LANE_Y - side * (x - goal_x)
        heading = yaw - branch_yaw(self.turn_direction)
        c, s = cos(heading), sin(heading)

        def project(forward, offset):
            return (along + (LIDAR_OFFSET + forward) * c - offset * s,
                    lateral + (LIDAR_OFFSET + forward) * s + offset * c)

        points = [project(f, l) for f, l in self.scan if f > 0]
        if self.branch_bypass:
            if lateral < 0 and self.marking == "solid":
                self.halt(1, "Stopped: solid centerline",
                          "The camera confirmed a solid centerline. Bypass aborted.", bypass_blocked=True)
                return True
            if any(along < p < along + 2.5
                   and abs(l - self.mission_lane_y(p, self.branch_bypass)) < 0.82
                   for p, l in points):
                self.halt(1, "Obstacle on the selected bypass",
                          "Lidar detected an obstacle on the bypass path.", bypass_blocked=True)
                return True
            return False

        ahead = [(f, l) for f, l in self.scan if 0 < f <= 4.4 and abs(l) < 0.8]
        if not ahead:
            return False
        near, ray_lateral = min(ahead)
        obstacle, _ = project(near, ray_lateral)
        occupied = any(along < p <= min(side * goal_y, obstacle + 2.5)
                       and 0.20 < l < 3.55 for p, l in points)
        self.lane_check = {"side": "left", "occupied": occupied, "at_s": self.clock_s}
        expected = matches_finish(self.scan, (x, y), yaw, self.turn_direction, ahead)
        result = 0 if expected and self.stop_completed and along >= 7.0 else 1
        if occupied:
            reason = (f"Stopped at end barrier ({x:.3f}, {y:.3f}); lidar clearance {near:.2f} m"
                      if expected else "Stopped: passing lane occupied")
            self.halt(result, reason, "Lidar detected obstacles in both lanes.", bypass_blocked=True)
            return True
        if self.marking == "solid":
            reason = (f"Stopped for right-lane obstacle at ({x:.3f}, {y:.3f}); solid centerline, lidar clearance {near:.2f} m"
                      if expected else "Stopped: solid centerline")
            self.halt(result, reason, "The camera confirmed a solid centerline. Crossing is prohibited.",
                      bypass_blocked=True)
            return True

        passing = obstacle - 0.7
        returning = obstacle + 2.5
        if passing - along < 3.0:
            self.halt(1, "Insufficient distance for bypass",
                      "There is not enough room to change lanes before the obstacle.", bypass_blocked=True)
            return True
        end = returning + 6.0
        # At the end of the test road there may only be room to pass.
        self.branch_bypass = (along, passing, returning, end if end <= side * goal_y else None)
        self.detouring = True
        self.publish_route(self.odom.header)
        self.get_logger().info("Branch detour selected: passing lane clear; no confirmed solid centerline")
        return False

    def avoid_obstacle(self, x, y, yaw):
        if self.scan and any(0 < forward < 0.48 and abs(lateral) < 0.74
                             for forward, lateral in self.scan):
            self.halt(1, "Stopped: obstacle inside clearance", "An obstacle is inside the lidar safety clearance.")
            return True
        if self.scenario == "mission" and self.goal == len(self.waypoints) - 1:
            return self.avoid_branch_obstacle(x, y, yaw)
        if self.mission_bypass:
            if y < 0 and self.marking == "solid":
                self.halt(1, "Stopped: solid centerline",
                          "The camera confirmed a solid centerline. Bypass aborted.", bypass_blocked=True)
                return True
            # Recheck the next part of the selected path on every control tick.
            for forward, lateral in self.scan:
                dx = (0.889 + forward) * cos(yaw) - lateral * sin(yaw)
                wy = y + (0.889 + forward) * sin(yaw) + lateral * cos(yaw)
                if 0.9 < dx < 2.1 and abs(wy - self.mission_lane_y(x + dx, self.mission_bypass)) < 0.79:
                    self.halt(1, "Obstacle on the selected bypass", "An obstacle is ahead on the planned bypass path.", bypass_blocked=True)
                    return True
        if not self.detouring and self.use_avoidance:
            if self.scenario in ("mission", "marking") and x < TURN_START - 4:
                if self.detour_mission(x, y, yaw):
                    return True
            else:
                ahead = [(forward, lateral) for forward, lateral in self.scan
                         if 0 < forward <= 4.4 and abs(lateral) < 0.8]
                if ahead:
                    near, _ = min(ahead)
                    if self.scenario == "mission":
                        self.halt(1, "Obstacle during turn", "An obstacle is on the turning path.", bypass_blocked=True)
                        return True
                    for side in (1, -1):
                        occupied = any(
                            0 < forward < near + 1.2 and 0.70 < side * lateral < 2.45
                            for forward, lateral in self.scan
                        )
                        self.lane_check = {"side": "left" if side > 0 else "right", "occupied": occupied, "at_s": self.clock_s}
                        if not occupied:
                            self.detour_side = side
                            self.waypoints = ((x + 3.15, side * 1.72, 0.16),
                                              (x + near + 3.4, side * 1.72, 0.16),
                                              self.waypoints[-1])
                            self.detouring = True
                            self.publish_route(self.odom.header)
                            self.get_logger().info(f"Detour selected ({'left' if side > 0 else 'right'}) at x={x:.2f}")
                            return False
                    self.halt(0 if self.scenario == "blocked" else 1,
                              f"Stopped: no free bypass at ({x:.3f}, {y:.3f})", "Both passing corridors are blocked.", bypass_blocked=True)
                    return True
        return False

    def halt(self, result, message, reason=None, *, bypass_blocked=False):
        self.send_command(Twist())
        if self.pending is None:
            self.pending = (result, message, monotonic())
            self.stop_reason = reason or message
            self.bypass_blocked = bypass_blocked
            self.still_since = None
            self.get_logger().info(message)

    def finish(self, stationary):
        result, message, _ = self.pending
        if not stationary:
            result = result or 1
            message += " (standstill not verified)"
        self.final_stationary = stationary
        self.exit_code = result
        if self.gps_fix and self.use_gps:
            self.get_logger().info(f"Final GPS fix {self.gps_fix[0]:.9f}, {self.gps_fix[1]:.9f}")
        logger = self.get_logger()
        (logger.info if result == 0 else logger.error)(message)

    def emit_status(self, now):
        state = motion_state(self)
        changed = state != self.status_key
        if not changed and now < self.next_status:
            return
        self.status_key = state
        self.next_status = now + 0.25
        self.status_num += 1
        record = snapshot(self, now, state)
        record.update(seq=self.status_num, transition=changed)
        wire = json.dumps(record, ensure_ascii=False, allow_nan=False)
        self.status_pub.publish(String(data=wire))
        if changed:
            label = {"blocked": "BYPASS", "fault": "FAULT", "status": "STATUS"}[record["decision_kind"]]
            self.get_logger().info(f"[{label}] {state[1]}. {state[2]}")

    def step(self):
        now = monotonic()
        self.drive_step(now)
        self.emit_status(now)

    def drive_step(self, now):
        if self.pending is not None:
            self.send_command(Twist())
            elapsed = self.stamps.get("odom", 0)
            stopped = self.still_since is not None and elapsed - self.still_since >= 0.25
            if stopped or now - self.pending[2] > 8:
                self.finish(stopped)
            return
        self.missing_inputs = self.stale_inputs(now)
        if self.started is None:
            if self.missing_inputs or not self.command.get_subscription_count():
                self.send_command(Twist())
                if now - self.start_wait > 65:
                    self.halt(1, "Timed out waiting for sensor data and the command bridge", "Timed out waiting for sensors and the drive connection.")
                return
            x, y, yaw = self.pose
            expected_y = RIGHT_LANE_Y if self.scenario in ("mission", "marking") else 0
            bad_gps_start = self.use_gps and hypot(self.gps_xy[0], self.gps_xy[1] - expected_y) > 0.20
            if bad_gps_start or hypot(x, y) > 0.12 or abs(yaw) > 0.12:
                self.halt(1, "Restart the scene so the car is at the marked start", "Position or heading does not match the starting pose.")
                return
            self.started = now
            self.started_sim = self.stamps["odom"]
            self.get_logger().info(f"Started {self.scenario} in frame {self.odom.header.frame_id}")
            if self.scenario == "mission":
                self.get_logger().info(f"Selected T-junction turn: {self.turn_direction}")
            if self.gps_fix and self.use_gps:
                self.get_logger().info(f"Starting GPS fix {self.gps_fix[0]:.9f}, {self.gps_fix[1]:.9f}")

        if self.missing_inputs:
            self.send_command(Twist())
            # Odometry continues to measure the STOP hold between camera frames.
            # A longer camera gap or loss of another required stream restarts it.
            image_age = self.clock_s - self.stamps.get("image", float("-inf"))
            short_image_gap_at_stop = (self.holding and self.missing_inputs == ("image",)
                                       and 0 <= image_age <= 1.0)
            if not short_image_gap_at_stop:
                self.still_since = None
            if self.sensor_wait_since is None:
                self.sensor_wait_since = now
                self.sensor_wait_sim = self.clock_s
            wall_wait = now - self.sensor_wait_since
            sim_wait = self.clock_s - self.sensor_wait_sim
            # Rendering can lag on a software GPU. Stay stopped while waiting
            # for the camera; retain the old deadline for other missing inputs.
            slow_camera = self.missing_inputs == ("image",) and sim_wait < 4.0
            if wall_wait >= (12.0 if slow_camera else 4.0):
                names = ", ".join(self.missing_inputs)
                self.halt(1, "Sensor timeout: " + names, "Data did not recover for: " + ", ".join({"image": "camera", "scan": "lidar", "gps": "GPS", "odom": "odometry", "clock": "simulation clock"}[name] for name in self.missing_inputs))
            return
        self.sensor_wait_since = None
        self.sensor_wait_sim = None
        if self.stamps["odom"] - self.started_sim > 180:
            self.halt(1, "Route exceeded 180 seconds of simulation time", "The 180-second simulation time limit expired.")
            return

        x, y, yaw = self.pose
        if self.use_gps:
            x, y = self.gps_xy
        if self.use_stop and not self.stop_completed:
            stamp = self.odom.header.stamp
            sim_time = stamp.sec + stamp.nanosec * 1e-9
            ready_to_stop = self.stop_hits >= 3
            if self.scenario == "mission":
                ready_to_stop = (self.stop_confirmed_at is not None and x >= STOP_HOLD_X
                                 and 0 <= x - self.stop_confirmed_at[0] <= 10)
            if not self.holding and ready_to_stop:
                self.holding = True
                self.still_since = None
                self.get_logger().info(f"STOP detected at route position ({x:.2f}, {y:.2f}); holding for 3 s")
            if self.holding:
                if self.still_since is None or sim_time - self.still_since < 3.0:
                    self.send_command(Twist())
                    return
                self.holding = False
                self.stop_completed = True
                self.get_logger().info("STOP hold complete; resuming")
        if self.scenario == "mission" and x >= STOP_HOLD_X + 0.15 and not self.stop_completed:
            self.halt(1, "Stopped before T-junction: STOP sign was not confirmed", "The car reached the junction checkpoint without STOP confirmation.")
            return
        if self.mission_bypass and x >= self.mission_bypass[-1]:
            self.mission_bypass = None
            self.detouring = False
            self.completed_detours += 1
            self.get_logger().info(f"Returned to road after detour {self.completed_detours} at x={x:.2f}")
        if self.branch_bypass:
            end = self.branch_bypass[-1]
            if end is not None and TURN_DIRECTIONS[self.turn_direction] * y >= end:
                self.branch_bypass = None
                self.detouring = False
                self.completed_detours += 1
                self.publish_route(self.odom.header)
        if self.avoid_obstacle(x, y, yaw):
            return
        if self.scenario == "mission" and self.goal == 1:
            side = TURN_DIRECTIONS[self.turn_direction]
            if side * (y - self.waypoints[-2][1]) >= -0.12:
                self.goal = len(self.waypoints) - 1
                self.marking = self.mark_candidate = "unknown"
                self.mark_hits = 0
                self.get_logger().info(f"T-junction turn complete ({self.turn_direction})")
        goal_x, goal_y, tolerance = self.waypoints[self.goal]
        if self.branch_bypass:
            side = TURN_DIRECTIONS[self.turn_direction]
            goal_x -= side * (self.mission_lane_y(side * goal_y, self.branch_bypass) - RIGHT_LANE_Y)
        distance = hypot(goal_x - x, goal_y - y)
        following_turn = self.scenario == "mission" and self.goal == 1
        # The turn entrance is a cross-section of the approach lane. A car
        # offset sideways can cross it without ever hitting the waypoint disk.
        entering_turn = (self.scenario == "mission" and self.goal == 0 and self.stop_completed
                         and goal_x - tolerance <= x <= goal_x + 0.70
                         and abs(y - goal_y) <= 0.65 and abs(yaw) < 0.75)
        if (distance <= tolerance or entering_turn) and not following_turn:
            self.goal += 1
            self.get_logger().info(f"Waypoint {self.goal}/{len(self.waypoints)} reached")
            if self.goal == len(self.waypoints):
                if self.scenario == "mission":
                    if self.branch_bypass:
                        self.completed_detours += 1
                    self.halt(0, "Route complete at branch endpoint", "Reached the end of the route.")
                    return
                if self.scenario == "marking" and not (self.marking_decision in ("pass_dashed", "pass_unknown") and self.completed_detours == 1):
                    self.halt(1, "Marking trial missed the obstacle", "The route ended without the expected obstacle bypass.")
                    return
                if self.scenario == "stop" and not self.stop_completed:
                    self.halt(1, "Route ended without a STOP hold", "The route ended without the required STOP hold.")
                    return
                if self.scenario in ("baseline", "obstacle", "blocked"):
                    expected = (self.scenario == "obstacle" and self.detouring
                                or self.scenario == "baseline" and not self.stop_completed)
                    if not expected:
                        self.halt(1, "Route ended without the expected scenario outcome", "The route ended without the expected scenario outcome.")
                        return
                self.halt(0, f"Route complete at ({x:.3f}, {y:.3f})", "Reached the final waypoint within tolerance.")
                return
            goal_x, goal_y, _ = self.waypoints[self.goal]
            distance = hypot(goal_x - x, goal_y - y)

        tracking_approach = self.scenario in ("mission", "marking") and self.goal == 0
        if tracking_approach:
            aim_x = min(goal_x, x + 1.55)
            if self.scenario == "mission" and x < goal_x:
                aim_x = x + 1.55
            aim_y = self.mission_lane_y(aim_x, self.mission_bypass)
        elif self.scenario == "mission" and self.goal == 1:
            aim_x, aim_y = self.mission_turn_target(x, y)
        elif self.scenario == "mission":
            side = TURN_DIRECTIONS[self.turn_direction]
            aim_y = y + side * min(1.6, abs(goal_y - y))
            lane_y = self.mission_lane_y(side * aim_y, self.branch_bypass)
            aim_x = self.waypoints[-1][0] - side * (lane_y - RIGHT_LANE_Y)
        else:
            aim_x, aim_y = goal_x, goal_y
        heading_error = wrap_angle(atan2(aim_y - y, aim_x - x) - yaw)
        if abs(heading_error) > 1.35:
            self.halt(1, "Waypoint is outside the reachable forward arc", "The target lies outside the reachable turning arc.")
            return

        turning = self.scenario == "mission" and self.goal == 1
        cruise_speed = 0.55 if turning else 0.70 if self.scenario == "mission" else 0.50
        speed = min(cruise_speed, max(0.12, 1.2 * distance)) if self.goal == len(self.waypoints) - 1 else cruise_speed
        lookahead = max(distance, 0.30)
        if self.scenario in ("mission", "marking"):
            lookahead = max(hypot(aim_x - x, aim_y - y), 0.30)
        elif self.detouring:
            lookahead = min(lookahead, 1.25)
        curvature = 2 * sin(heading_error) / lookahead
        command = Twist()
        command.linear.x = speed
        command.angular.z = speed * max(-0.44, min(0.44, curvature))
        self.send_command(command)


def main():
    parser = ArgumentParser()
    parser.add_argument("--scenario", default="baseline",
                        choices=("baseline", "gps", "stop", "obstacle", "blocked", "mission", "marking"))
    parser.add_argument("--turn", choices=tuple(TURN_DIRECTIONS), default="left")
    args = parser.parse_args()
    # OpenCV's default pool competes with Mesa/RViz for all VM cores. The
    # 640x480 masks are cheaper on one thread and preserve every detector pixel.
    cv2.setNumThreads(1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    driver = RouteDriver(args.scenario, args.turn)
    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        while driver.exit_code is None:
            rclpy.spin_once(driver, timeout_sec=0.2)
        return driver.exit_code
    except KeyboardInterrupt:
        driver.halt(130, "Run interrupted by operator", "The operator interrupted the run.")
        driver.finish(False)
        driver.emit_status(monotonic())
        return 130
    finally:
        driver.timer.cancel()
        for _ in range(5):
            driver.command.publish(Twist())
            rclpy.spin_once(driver, timeout_sec=0.05)
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
