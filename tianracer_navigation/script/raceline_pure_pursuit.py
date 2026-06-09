#!/usr/bin/env python3

import csv
import math
import os

import numpy as np
import rospy
import tf
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker


DEFAULT_RACELINE = (
    "/home/ros/ROS/F1tenth_2025/src/Roboracer_China_2025-master/"
    "tianracer_navigation/racelines/tianracer_racetrack_raceline.csv"
)


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class RacelinePurePursuit:
    def __init__(self):
        self.robot_name = rospy.get_param("~robot_name", "tianracer_01")
        self.raceline_path = rospy.get_param("~raceline", DEFAULT_RACELINE)
        self.wheelbase = rospy.get_param("~wheelbase", 0.265)
        self.lookahead_min = rospy.get_param("~lookahead_min", 0.55)
        self.lookahead_gain = rospy.get_param("~lookahead_gain", 0.28)
        self.max_steer = rospy.get_param("~max_steer", 0.42)
        self.speed_scale = rospy.get_param("~speed_scale", 0.75)
        self.max_speed = rospy.get_param("~max_speed", 3.0)
        self.min_speed = rospy.get_param("~min_speed", 0.3)
        self.control_rate = rospy.get_param("~control_rate", 50.0)
        self.pose_topic = rospy.get_param("~pose_topic", "odom")
        self.command_topic = rospy.get_param("~command_topic", "ackermann_cmd_stamped")
        self.marker_frame = rospy.get_param("~marker_frame", "map")
        self.align_first_to_pose = rospy.get_param("~align_first_to_pose", False)
        self.path_origin_x = rospy.get_param("~path_origin_x", 0.0)
        self.path_origin_y = rospy.get_param("~path_origin_y", 0.0)
        self.path_origin_yaw = rospy.get_param("~path_origin_yaw", 0.0)
        self.reset_pause_time = rospy.Duration(rospy.get_param("~reset_pause_time", 0.8))

        self.waypoints = self.load_raceline(self.raceline_path)
        if self.align_first_to_pose:
            self.align_waypoints_to_pose()
        self.xy = self.waypoints[:, 1:3]
        self.speed = self.waypoints[:, 5]
        self.s = self.waypoints[:, 0]
        self.total_s = float(self.s[-1]) if len(self.s) else 0.0

        self.pose = None
        self.yaw = 0.0
        self.current_speed = 0.0
        self.last_index = 0
        self.pause_until = rospy.Time(0)

        self.cmd_pub = rospy.Publisher(self.command_topic, AckermannDriveStamped, queue_size=1)
        self.target_pub = rospy.Publisher("raceline_target_marker", Marker, queue_size=1)
        self.path_pub = rospy.Publisher("raceline_marker", Marker, queue_size=1, latch=True)
        rospy.Subscriber(self.pose_topic, Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber("/collision_reset_event", String, self.reset_event_cb, queue_size=1)

        rospy.Timer(rospy.Duration(1.0), lambda _event: self.publish_path_marker())

    @staticmethod
    def load_raceline(path):
        if not os.path.exists(path):
            raise RuntimeError("raceline file does not exist: %s" % path)

        rows = []
        with open(path, "r") as f:
            reader = csv.reader(f)
            for row in reader:
                if not row or row[0].startswith("#") or row[0] == "s_m":
                    continue
                rows.append([float(v) for v in row[:7]])

        if len(rows) < 5:
            raise RuntimeError("raceline has too few points: %s" % path)
        return np.asarray(rows, dtype=float)

    def align_waypoints_to_pose(self):
        first_xy = self.waypoints[0, 1:3].copy()
        first_yaw = float(self.waypoints[0, 3])
        dyaw = wrap_angle(self.path_origin_yaw - first_yaw)
        c = math.cos(dyaw)
        s = math.sin(dyaw)
        rot = np.array([[c, -s], [s, c]])
        shifted = self.waypoints[:, 1:3] - first_xy
        self.waypoints[:, 1:3] = shifted.dot(rot.T) + np.array([self.path_origin_x, self.path_origin_y])
        self.waypoints[:, 3] = [wrap_angle(yaw + dyaw) for yaw in self.waypoints[:, 3]]

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        quat = msg.pose.pose.orientation
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        values = (p.x, p.y, quat.x, quat.y, quat.z, quat.w, vx, vy)
        if not all(math.isfinite(v) for v in values):
            self.pose = None
            self.current_speed = 0.0
            return
        self.pose = p
        self.yaw = tf.transformations.euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])[2]
        self.current_speed = math.hypot(vx, vy)

    def reset_event_cb(self, msg):
        if "reset requested" not in msg.data and "reset complete" not in msg.data:
            return
        self.last_index = 0
        self.pause_until = rospy.Time.now() + self.reset_pause_time
        self.publish_stop()

    def nearest_index(self, position):
        start = self.last_index
        order = np.r_[np.arange(start, len(self.xy)), np.arange(0, start)]
        d = np.sum((self.xy[order] - position) ** 2, axis=1)
        nearest = int(order[int(np.argmin(d))])
        self.last_index = nearest
        return nearest

    def target_index(self, nearest, lookahead):
        if self.total_s <= 0.0:
            return nearest
        target_s = self.s[nearest] + lookahead
        if target_s >= self.total_s:
            target_s -= self.total_s
        if target_s >= self.s[nearest]:
            candidates = np.where(self.s >= target_s)[0]
            return int(candidates[0]) if len(candidates) else 0
        candidates = np.where(self.s >= target_s)[0]
        return int(candidates[0]) if len(candidates) else nearest

    def publish_path_marker(self):
        marker = Marker()
        marker.header.frame_id = self.marker_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "raceline"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.04
        marker.color.a = 1.0
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.points = [Point(x=float(x), y=float(y), z=0.03) for x, y in self.xy]
        marker.points.append(marker.points[0])
        self.path_pub.publish(marker)

    def publish_target_marker(self, target):
        marker = Marker()
        marker.header.frame_id = self.marker_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "raceline_target"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.scale.x = 0.18
        marker.scale.y = 0.18
        marker.scale.z = 0.18
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.3
        marker.pose.position.x = float(target[0])
        marker.pose.position.y = float(target[1])
        marker.pose.position.z = 0.08
        marker.pose.orientation.w = 1.0
        self.target_pub.publish(marker)

    def publish_stop(self):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = rospy.Time.now()
        cmd.header.frame_id = "%s/base_footprint" % self.robot_name
        cmd.drive.speed = 0.0
        cmd.drive.steering_angle = 0.0
        self.cmd_pub.publish(cmd)

    def run(self):
        rate = rospy.Rate(self.control_rate)
        self.publish_path_marker()
        while not rospy.is_shutdown():
            if self.pose is None or rospy.Time.now() < self.pause_until:
                self.publish_stop()
                rate.sleep()
                continue

            position = np.array([self.pose.x, self.pose.y])
            if not np.all(np.isfinite(position)) or not math.isfinite(self.yaw):
                self.pose = None
                self.publish_stop()
                rate.sleep()
                continue
            nearest = self.nearest_index(position)
            target_speed = float(np.clip(self.speed[nearest] * self.speed_scale, self.min_speed, self.max_speed))
            lookahead = max(self.lookahead_min, self.lookahead_gain * max(target_speed, self.current_speed))
            target_i = self.target_index(nearest, lookahead)
            target = self.xy[target_i]

            dx = target[0] - position[0]
            dy = target[1] - position[1]
            target_angle = math.atan2(dy, dx)
            alpha = wrap_angle(target_angle - self.yaw)
            steer = math.atan2(2.0 * self.wheelbase * math.sin(alpha), lookahead)
            steer = float(np.clip(steer, -self.max_steer, self.max_steer))

            cmd = AckermannDriveStamped()
            cmd.header.stamp = rospy.Time.now()
            cmd.header.frame_id = "%s/base_footprint" % self.robot_name
            cmd.drive.steering_angle = steer
            cmd.drive.speed = target_speed
            self.cmd_pub.publish(cmd)
            self.publish_target_marker(target)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("raceline_pure_pursuit")
    node = RacelinePurePursuit()
    try:
        node.run()
    except rospy.ROSInterruptException:
        pass
