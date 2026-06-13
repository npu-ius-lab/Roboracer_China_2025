#!/usr/bin/env python3
# coding=utf-8
# Created by Yao Dexin
# Modified by HuangHao

import copy
import math
import select
import sys
import termios
import threading
import tty
from dataclasses import dataclass

import numpy as np
import rospy
from ackermann_msgs.msg import AckermannDrive, AckermannDriveStamped
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker


EPSILON = 1e-5


@dataclass
class ControllerConfig:
    scan_topic: str
    drive_topic: str
    drive_unstamped_topic: str
    real_drive_topic: str
    sim_drive_topic: str
    collision_stop_topic: str
    front_scan_topic: str
    marker_topic: str
    marker_frame: str
    publish_real_ackermann: bool
    publish_sim_ackermann: bool
    publish_front_scan: bool
    publish_marker: bool
    print_runtime: bool
    keyboard_enabled: bool
    manual_speed: float
    manual_steering_angle: float
    start_angle_deg: int
    end_angle_deg: int
    search_min_index: int
    search_max_index: int
    center_index: int
    straight_window_start: int
    straight_window_end: int
    straight_index_min: int
    straight_index_max: int
    dir_detect_threshold: float
    obs_detect_threshold: float
    obs_jump_threshold: float
    turn_jump_threshold: float
    min_obstacle_size: int
    obstacle_variance_threshold: float
    anomalous_angle_range: int
    close_narrow_gaps: bool
    narrow_gap_max_width: int
    candidate_space_min: int
    overtake_space_min: int
    dynamic_intensity_gap: float
    boundary_ratio_threshold: float
    direction_bias_offset: int
    edge_compensation_gain: float
    edge_compensation_threshold: float
    obstacle_inflation_ref_distance: float
    obstacle_inflation_limit: float
    branch_center_weight: float
    branch_continuity_weight: float
    p_default: float
    p_turn: float
    p_transition: float
    d_default: float
    d_boundary: float
    steering_limit_rad: float
    turn_rate_default: float
    turn_rate_turn: float
    turn_rate_hidden_init: float
    turn_rate_hidden_growth: float
    turn_rate_hidden_max: float
    base_speed: float
    speed_exp_gain: float
    speed_exp_offset: float
    speed_angle_clip: float
    initial_straight_speed_rate: float
    straight_speed_rate_gain: float
    turn_speed_rate: float
    hidden_speed_rate_init: float
    hidden_speed_rate_decay: float
    hidden_speed_rate_min: float
    follow_speed_limit: float
    straight_mean_mid: float
    straight_mean_far: float
    straight_mean_very_far: float
    straight_speed_limit_default: float
    straight_speed_limit_mid: float
    straight_speed_limit_far: float
    straight_speed_limit_very_far: float
    straight_space_keep_threshold: int
    angle_term_floor: float
    lateral_term_gain_default: float
    lateral_term_gain_boundary: float
    zero_dir_lateral_term_gain_default: float
    zero_dir_lateral_term_gain_boundary: float
    safety_front_half_width: int
    safety_side_inner_index: int
    safety_side_outer_index: int
    safety_caution_distance: float
    safety_critical_distance: float
    safety_side_wall_distance: float
    safety_critical_steering_rad: float
    safety_min_speed: float
    safety_curve_speed_limit: float
    safety_straight_speed_limit: float

    @classmethod
    def from_ros_params(cls):
        param = rospy.get_param
        drive_topic = param("~topics/drive", "/tianracer/ackermann_cmd_stamped")
        drive_unstamped_topic = param(
            "~topics/drive_unstamped",
            cls.default_unstamped_drive_topic(drive_topic),
        )
        real_drive_topic = param("~topics/real_drive", drive_unstamped_topic)
        sim_drive_topic = param("~topics/sim_drive", drive_topic)
        publish_real_ackermann = param("~topics/publish_real_ackermann", True)
        publish_sim_ackermann = param("~topics/publish_sim_ackermann", True)

        if not publish_real_ackermann and not publish_sim_ackermann:
            rospy.logwarn("Both ackermann outputs disabled, fallback to legacy drive topic: %s", drive_topic)
            if drive_topic.endswith("_stamped"):
                publish_sim_ackermann = True
                sim_drive_topic = drive_topic
            else:
                publish_real_ackermann = True
                real_drive_topic = drive_topic

        return cls(
            scan_topic=param("~topics/scan", "/tianracer/scan"),
            drive_topic=drive_topic,
            drive_unstamped_topic=drive_unstamped_topic,
            real_drive_topic=real_drive_topic,
            sim_drive_topic=sim_drive_topic,
            collision_stop_topic=param("~topics/collision_stop", "/tianracer/collision_stop"),
            front_scan_topic=param("~topics/front_scan", "/front_scan"),
            marker_topic=param("~topics/marker", "/arrow_marker"),
            marker_frame=param("~frames/marker", "tianracer/laser"),
            publish_real_ackermann=publish_real_ackermann,
            publish_sim_ackermann=publish_sim_ackermann,
            publish_front_scan=param("~debug/publish_front_scan", True),
            publish_marker=param("~debug/publish_marker", True),
            print_runtime=param("~debug/print_runtime", True),
            keyboard_enabled=param("~keyboard/enabled", True),
            manual_speed=param("~keyboard/manual_speed", 1.0),
            manual_steering_angle=param("~keyboard/manual_steering_angle", 0.35),
            start_angle_deg=param("~scan/start_angle_deg", -89),
            end_angle_deg=param("~scan/end_angle_deg", 91),
            search_min_index=param("~scan/search_min_index", 20),
            search_max_index=param("~scan/search_max_index", 160),
            center_index=param("~scan/center_index", 90),
            straight_window_start=param("~scan/straight_window_start", 80),
            straight_window_end=param("~scan/straight_window_end", 100),
            straight_index_min=param("~scan/straight_index_min", 75),
            straight_index_max=param("~scan/straight_index_max", 105),
            dir_detect_threshold=param("~thresholds/dir_detect", 2.5),
            obs_detect_threshold=param("~thresholds/obs_detect", 5.0),
            obs_jump_threshold=param("~thresholds/obs_jump", 0.5),
            turn_jump_threshold=param("~thresholds/turn_jump", 0.5),
            min_obstacle_size=param("~thresholds/min_obstacle_size", 2),
            obstacle_variance_threshold=param("~thresholds/obstacle_variance", -1.0),
            anomalous_angle_range=param("~thresholds/anomalous_angle_range", 2),
            close_narrow_gaps=param("~thresholds/close_narrow_gaps", True),
            narrow_gap_max_width=param("~thresholds/narrow_gap_max_width", 12),
            candidate_space_min=param("~thresholds/candidate_space_min", 18),
            overtake_space_min=param("~thresholds/overtake_space_min", 30),
            dynamic_intensity_gap=param("~thresholds/dynamic_intensity_gap", 5.0),
            boundary_ratio_threshold=param("~thresholds/boundary_ratio", 3.0),
            direction_bias_offset=param("~geometry/direction_bias_offset", 2),
            edge_compensation_gain=param("~geometry/edge_compensation_gain", 5.0),
            edge_compensation_threshold=param("~geometry/edge_compensation_threshold", 1.0),
            obstacle_inflation_ref_distance=param("~geometry/obstacle_inflation_ref_distance", 4.0),
            obstacle_inflation_limit=param("~geometry/obstacle_inflation_limit", 10.0),
            branch_center_weight=param("~geometry/branch_center_weight", 1.0),
            branch_continuity_weight=param("~geometry/branch_continuity_weight", 0.7),
            p_default=param("~steering/p_default", 1.1),
            p_turn=param("~steering/p_turn", 1.5),
            p_transition=param("~steering/p_transition", 0.8),
            d_default=param("~steering/d_default", 0.2),
            d_boundary=param("~steering/d_boundary", 0.5),
            steering_limit_rad=param("~steering/limit_rad", math.pi / 4),
            turn_rate_default=param("~steering/turn_rate_default", 1.0),
            turn_rate_turn=param("~steering/turn_rate_turn", 0.8),
            turn_rate_hidden_init=param("~steering/turn_rate_hidden_init", 1.2),
            turn_rate_hidden_growth=param("~steering/turn_rate_hidden_growth", 1.2),
            turn_rate_hidden_max=param("~steering/turn_rate_hidden_max", 2.5),
            base_speed=param("~speed/base_speed", 2.65),
            speed_exp_gain=param("~speed/exp_gain", 0.3),
            speed_exp_offset=param("~speed/exp_offset", 0.7),
            speed_angle_clip=param("~speed/angle_clip", 0.5),
            initial_straight_speed_rate=param("~speed/initial_straight_rate", 1.1),
            straight_speed_rate_gain=param("~speed/straight_rate_gain", 1.08),
            turn_speed_rate=param("~speed/turn_rate", 1.0),
            hidden_speed_rate_init=param("~speed/hidden_rate_init", 0.9),
            hidden_speed_rate_decay=param("~speed/hidden_rate_decay", 0.9),
            hidden_speed_rate_min=param("~speed/hidden_rate_min", 0.5),
            follow_speed_limit=param("~speed/follow_speed_limit", 2.0),
            straight_mean_mid=param("~speed/straight_mean_mid", 7.0),
            straight_mean_far=param("~speed/straight_mean_far", 8.0),
            straight_mean_very_far=param("~speed/straight_mean_very_far", 11.0),
            straight_speed_limit_default=param("~speed/straight_speed_limit_default", 2.0),
            straight_speed_limit_mid=param("~speed/straight_speed_limit_mid", 2.2),
            straight_speed_limit_far=param("~speed/straight_speed_limit_far", 2.5),
            straight_speed_limit_very_far=param("~speed/straight_speed_limit_very_far", 3.0),
            straight_space_keep_threshold=param("~speed/straight_space_keep_threshold", 20),
            angle_term_floor=param("~blending/angle_term_floor", 0.7),
            lateral_term_gain_default=param("~blending/lateral_term_gain_default", 0.02),
            lateral_term_gain_boundary=param("~blending/lateral_term_gain_boundary", 0.05),
            zero_dir_lateral_term_gain_default=param("~blending/zero_dir_lateral_term_gain_default", 0.05),
            zero_dir_lateral_term_gain_boundary=param("~blending/zero_dir_lateral_term_gain_boundary", 0.1),
            safety_front_half_width=param("~safety/front_half_width", 12),
            safety_side_inner_index=param("~safety/side_inner_index", 20),
            safety_side_outer_index=param("~safety/side_outer_index", 75),
            safety_caution_distance=param("~safety/caution_distance", 2.2),
            safety_critical_distance=param("~safety/critical_distance", 1.1),
            safety_side_wall_distance=param("~safety/side_wall_distance", 0.7),
            safety_critical_steering_rad=param("~safety/critical_steering_rad", 0.38),
            safety_min_speed=param("~safety/min_speed", 1.35),
            safety_curve_speed_limit=param("~safety/curve_speed_limit", 2.5),
            safety_straight_speed_limit=param("~safety/straight_speed_limit", 3.8),
        )

    @staticmethod
    def default_unstamped_drive_topic(stamped_topic):
        suffix = "_stamped"
        if stamped_topic.endswith(suffix):
            return stamped_topic[: -len(suffix)]
        return stamped_topic + "_unstamped"


@dataclass
class ControllerState:
    last_angle: float = 0.0
    last_steering_command: float = 0.0
    last_max_dir_index: int = 0
    go_straight: bool = False
    transition: bool = False
    last_in_hidden: bool = False
    last_in_straight: bool = False
    active_wall_side: str = ""
    speed_rate: float = 1.0
    turn_rate: float = 1.0
    p_gain: float = 1.1


class IcraTestController:
    def __init__(self):
        self.config = ControllerConfig.from_ros_params()
        self.state = ControllerState(p_gain=self.config.p_default, turn_rate=self.config.turn_rate_default)
        self.keyboard_lock = threading.Lock()
        self.manual_mode = False
        self.manual_drive_msg = AckermannDriveStamped()
        self.last_auto_drive_msg = AckermannDriveStamped()
        self.stdin_fd = None
        self.stdin_settings = None

        self.real_drive_pub = None
        self.sim_drive_pub = None
        if self.config.publish_real_ackermann:
            self.real_drive_pub = rospy.Publisher(
                self.config.real_drive_topic, AckermannDrive, queue_size=1
            )
        if self.config.publish_sim_ackermann:
            self.sim_drive_pub = rospy.Publisher(
                self.config.sim_drive_topic, AckermannDriveStamped, queue_size=1
            )
        self.scan_pub = rospy.Publisher(
            self.config.front_scan_topic, LaserScan, queue_size=10
        )
        self.marker_pub = rospy.Publisher(
            self.config.marker_topic, Marker, queue_size=1
        )
        self.scan_sub = rospy.Subscriber(
            self.config.scan_topic, LaserScan, self.middle_line_callback, queue_size=1
        )
        self.stop_sub = rospy.Subscriber(
            self.config.collision_stop_topic, Bool, self.handle_collision_stop, queue_size=1
        )
        self.init_keyboard_control()

        rospy.loginfo(
            "ICRA test controller started. scan=%s outputs=%s",
            self.config.scan_topic,
            self.describe_drive_outputs(),
        )

    def describe_drive_outputs(self):
        outputs = []
        if self.real_drive_pub is not None:
            outputs.append("real:%s" % self.config.real_drive_topic)
        if self.sim_drive_pub is not None:
            outputs.append("sim:%s" % self.config.sim_drive_topic)
        return ", ".join(outputs) if outputs else "none"

    def init_keyboard_control(self):
        if not self.config.keyboard_enabled:
            return
        if not sys.stdin.isatty():
            rospy.logwarn("Keyboard control disabled because stdin is not a TTY.")
            return

        self.stdin_fd = sys.stdin.fileno()
        self.stdin_settings = termios.tcgetattr(self.stdin_fd)
        tty.setcbreak(self.stdin_fd)
        rospy.on_shutdown(self.restore_keyboard)
        listener = threading.Thread(
            target=self.keyboard_listener,
            name="icra_keyboard_listener",
            daemon=True,
        )
        listener.start()
        rospy.loginfo("Keyboard control enabled: Space=manual stop, WASD=manual drive, Enter=auto.")

    def restore_keyboard(self):
        if self.stdin_fd is not None and self.stdin_settings is not None:
            termios.tcsetattr(self.stdin_fd, termios.TCSADRAIN, self.stdin_settings)
            self.stdin_fd = None
            self.stdin_settings = None

    def keyboard_listener(self):
        while not rospy.is_shutdown() and self.stdin_fd is not None:
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue

            key = sys.stdin.read(1)
            if key == " ":
                self.set_manual_mode(True)
            elif key in ("\n", "\r"):
                self.set_manual_mode(False)
            else:
                self.handle_manual_key(key.lower())

    @staticmethod
    def stop_drive_message():
        return AckermannDriveStamped()

    @staticmethod
    def to_unstamped_drive(drive_msg):
        drive = AckermannDrive()
        drive.steering_angle = drive_msg.drive.steering_angle
        drive.steering_angle_velocity = drive_msg.drive.steering_angle_velocity
        drive.speed = drive_msg.drive.speed
        drive.acceleration = drive_msg.drive.acceleration
        drive.jerk = drive_msg.drive.jerk
        return drive

    def publish_drive(self, drive_msg):
        if self.real_drive_pub is not None:
            self.real_drive_pub.publish(self.to_unstamped_drive(drive_msg))
        if self.sim_drive_pub is not None:
            self.sim_drive_pub.publish(drive_msg)

    def set_manual_mode(self, enabled):
        with self.keyboard_lock:
            already_enabled = self.manual_mode
            if enabled:
                self.manual_mode = True
                self.manual_drive_msg = self.stop_drive_message()
            elif not already_enabled:
                return
            else:
                self.manual_mode = False
            cached_auto_msg = copy.deepcopy(self.last_auto_drive_msg)

        if enabled:
            if already_enabled:
                rospy.logwarn("Manual stop command triggered by keyboard.")
            else:
                rospy.logwarn("Auto control disabled by keyboard. Entering manual mode.")
            self.publish_drive(self.stop_drive_message())
        else:
            rospy.loginfo("Manual control released by keyboard. Auto control resumed.")
            self.publish_drive(cached_auto_msg)

    def handle_manual_key(self, key):
        with self.keyboard_lock:
            if not self.manual_mode or key not in ("w", "a", "s", "d"):
                return

            drive_msg = copy.deepcopy(self.manual_drive_msg)
            if key == "w":
                drive_msg.drive.speed = self.config.manual_speed
                drive_msg.drive.steering_angle = 0.0
            elif key == "s":
                drive_msg.drive.speed = -self.config.manual_speed
                drive_msg.drive.steering_angle = 0.0
            elif key == "a":
                drive_msg.drive.steering_angle = self.config.manual_steering_angle
            elif key == "d":
                drive_msg.drive.steering_angle = -self.config.manual_steering_angle

            self.manual_drive_msg = drive_msg

        self.publish_drive(drive_msg)
        rospy.loginfo(
            "Manual control command: key=%s speed=%.3f steering=%.3f",
            key,
            drive_msg.drive.speed,
            drive_msg.drive.steering_angle,
        )

    def debug(self, message, *args):
        if self.config.print_runtime:
            if args:
                print(message % args)
            else:
                print(message)

    def handle_collision_stop(self, msg):
        if msg.data:
            self.state = ControllerState(
                p_gain=self.config.p_default,
                turn_rate=self.config.turn_rate_default,
            )

    def publish_arrow_marker(self, max_dir_index):
        if not self.config.publish_marker:
            return

        marker = Marker()
        marker.header.frame_id = self.config.marker_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "direction_arrow"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.points = []

        angle_rad = math.radians(max_dir_index)
        marker.points.append(Point(0.0, 0.0, 0.0))
        marker.points.append(Point(math.sin(angle_rad), math.cos(angle_rad), 0.0))

        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.2
        marker.color.a = 1.0
        marker.color.r = 0.1
        marker.color.g = 1.0
        marker.color.b = 0.1
        marker.lifetime = rospy.Duration(0.1)
        self.marker_pub.publish(marker)

    def get_dis(self, data, angle_deg):
        angle_rad = math.radians(angle_deg)
        raw_index = int((angle_rad - data.angle_min) / data.angle_increment)
        index = max(0, min(raw_index, len(data.ranges) - 1))
        start = max(index - 2, 0)
        stop = min(index + 2, len(data.ranges) - 1)

        ranges = [value for value in data.ranges[start : stop + 1] if np.isfinite(value)]
        if not ranges:
            ranges = [0.0]

        if data.intensities:
            intensities = [value for value in data.intensities[start : stop + 1] if np.isfinite(value)]
        else:
            intensities = [0.0]

        if not intensities:
            intensities = [0.0]

        ranges.sort()
        intensities.sort()
        return ranges[len(ranges) // 2], intensities[len(intensities) // 2]

    def get_range(self, data, start_angle, end_angle):
        all_dis = []
        all_inten = []
        for angle in range(start_angle, end_angle):
            distance, intensity = self.get_dis(data, angle)
            all_dis.append(distance)
            all_inten.append(intensity)
        return all_dis, all_inten

    @staticmethod
    def fill_zeros_with_neighbors(data):
        result = list(data)
        size = len(result)
        for i in range(size):
            if result[i] != 0:
                continue

            left = next((result[j] for j in range(i - 1, -1, -1) if result[j] != 0), None)
            if left is not None:
                result[i] = left
                continue

            right = next((result[j] for j in range(i + 1, size) if result[j] != 0), None)
            if right is not None:
                result[i] = right
        return result

    def filter_obstacles_by_variance(self, obstacle_ranges, distance_data):
        filtered = []
        threshold = self.config.obstacle_variance_threshold
        for idx in range(0, len(obstacle_ranges), 2):
            start = obstacle_ranges[idx]
            end = obstacle_ranges[idx + 1]
            obstacle_range = distance_data[start:end]
            variance = float(np.var(obstacle_range)) if obstacle_range else 0.0
            self.debug("obstacle variance: %.4f", variance)

            if threshold >= 0.0 and variance > threshold:
                continue

            filtered.extend([start, end])
        return filtered

    def filter_anomalous_values(self, data, max_distance):
        filtered = np.array(data)
        for i in range(1, len(filtered) - 1):
            if filtered[i] == max_distance:
                continue

            if all(
                filtered[j] == max_distance
                for j in range(
                    i - self.config.anomalous_angle_range,
                    i + self.config.anomalous_angle_range + 1,
                )
                if 0 <= j < len(filtered)
            ):
                filtered[i] = (filtered[i - 1] + filtered[i + 1]) / 2
        return filtered.tolist()

    def close_narrow_free_gaps(self, data, max_distance):
        if not self.config.close_narrow_gaps or self.config.narrow_gap_max_width <= 0:
            return data

        closed = list(data)
        size = len(closed)
        start = None

        for i, distance in enumerate(data):
            is_free = distance >= max_distance - EPSILON
            if is_free and start is None:
                start = i
            elif not is_free and start is not None:
                self.close_free_gap_segment(closed, start, i - 1, max_distance)
                start = None

        if start is not None:
            self.close_free_gap_segment(closed, start, size - 1, max_distance)

        return closed

    def close_free_gap_segment(self, data, start, end, max_distance):
        width = end - start + 1
        if width > self.config.narrow_gap_max_width:
            return
        if start == 0 or end == len(data) - 1:
            return

        left = data[start - 1]
        right = data[end + 1]
        if left >= max_distance - EPSILON or right >= max_distance - EPSILON:
            return

        fill_distance = min(left, right)
        for i in range(start, end + 1):
            data[i] = fill_distance

    def filter_small_obstacles(self, obstacle_ranges):
        filtered = []
        for idx in range(0, len(obstacle_ranges), 2):
            start = obstacle_ranges[idx]
            end = obstacle_ranges[idx + 1]
            if abs(start - end) <= self.config.min_obstacle_size:
                continue
            filtered.extend([start, end])
        return filtered

    def publish_front_scan(self, ranges, source_scan):
        if not self.config.publish_front_scan:
            return

        scan_msg = LaserScan()
        scan_msg.header = source_scan.header
        scan_msg.angle_min = np.pi / 2
        scan_msg.angle_max = -np.pi / 2
        scan_msg.angle_increment = -np.pi / 180
        scan_msg.ranges = ranges
        scan_msg.intensities = []
        scan_msg.range_max = 100
        self.scan_pub.publish(scan_msg)

    def is_dynamic_obstacle(self, intensity_list, max_dir_num):
        if len(max_dir_num) < 4:
            return False

        max_range = [max_dir_num[0], max_dir_num[-1]]
        obs_range = [max_dir_num[1], max_dir_num[2]]
        range_list = intensity_list[max_range[0] : max_range[1]]
        obs_intensity = intensity_list[obs_range[0] : obs_range[1]]
        if not range_list or not obs_intensity:
            return False

        average_obs_intensity = np.mean(obs_intensity)
        average_intensity = np.mean(range_list)
        intensity_gap = abs(average_obs_intensity - average_intensity)
        if intensity_gap > self.config.dynamic_intensity_gap:
            self.debug("dynamic obstacle detected, intensity gap: %.3f", intensity_gap)
            return True
        return False

    def straight_speed_limit(self, mean_straight, has_obstacle):
        if has_obstacle:
            return self.config.straight_speed_limit_default
        if mean_straight > self.config.straight_mean_very_far:
            return self.config.straight_speed_limit_very_far
        if mean_straight > self.config.straight_mean_far:
            return self.config.straight_speed_limit_far
        if mean_straight > self.config.straight_mean_mid:
            return self.config.straight_speed_limit_mid
        return self.config.straight_speed_limit_default

    @staticmethod
    def percentile_clearance(ranges, percentile=25):
        finite_ranges = [value for value in ranges if np.isfinite(value) and value > 0.0]
        if not finite_ranges:
            return 0.0
        return float(np.percentile(finite_ranges, percentile))

    def apply_safety_constraints(self, dis_90, steering_angle, speed):
        cfg = self.config
        state = self.state
        center = cfg.center_index
        front = self.percentile_clearance(
            dis_90[center - cfg.safety_front_half_width : center + cfg.safety_front_half_width + 1]
        )
        left = self.percentile_clearance(
            dis_90[cfg.safety_side_inner_index : center - cfg.safety_front_half_width]
        )
        right = self.percentile_clearance(
            dis_90[center + cfg.safety_front_half_width : len(dis_90) - cfg.safety_side_inner_index]
        )
        outer_left = self.percentile_clearance(dis_90[: cfg.safety_side_outer_index])
        outer_right = self.percentile_clearance(dis_90[-cfg.safety_side_outer_index :])

        def clamp(value, low=0.0, high=1.0):
            return max(low, min(high, value))

        front_critical = front < cfg.safety_critical_distance
        front_caution = front < cfg.safety_caution_distance

        if front < cfg.safety_critical_distance:
            direction = 1.0 if left > right else -1.0
            steering_angle = direction * max(
                abs(steering_angle),
                cfg.safety_critical_steering_rad,
            )
            speed = min(speed, cfg.safety_min_speed)
            self.debug(
                "critical safety turn front=%.2f left=%.2f right=%.2f",
                front,
                left,
                right,
            )
        elif front < cfg.safety_caution_distance:
            caution_ratio = (
                cfg.safety_caution_distance - front
            ) / (
                cfg.safety_caution_distance - cfg.safety_critical_distance
            )
            direction = 1.0 if left > right else -1.0
            steering_angle += (
                direction
                * cfg.safety_critical_steering_rad
                * 0.45
                * caution_ratio
                * caution_ratio
            )
            speed = min(
                speed,
                cfg.safety_min_speed
                + (cfg.safety_curve_speed_limit - cfg.safety_min_speed) * (1.0 - caution_ratio),
            )

        wall_trigger = cfg.safety_side_wall_distance
        wall_release = wall_trigger + 0.22
        left_risk = clamp((wall_trigger - outer_left) / max(wall_trigger, EPSILON))
        right_risk = clamp((wall_trigger - outer_right) / max(wall_trigger, EPSILON))

        if state.active_wall_side == "left" and outer_left > wall_release:
            state.active_wall_side = ""
        elif state.active_wall_side == "right" and outer_right > wall_release:
            state.active_wall_side = ""

        if not state.active_wall_side:
            if left_risk > right_risk and left_risk > 0.0:
                state.active_wall_side = "left"
            elif right_risk > left_risk and right_risk > 0.0:
                state.active_wall_side = "right"

        both_sides_close = left_risk > 0.0 and right_risk > 0.0
        if both_sides_close:
            balance_bias = (right_risk - left_risk) * cfg.safety_critical_steering_rad * 0.25
            steering_angle += balance_bias
            speed = min(speed, cfg.safety_curve_speed_limit * 0.85)
        elif state.active_wall_side == "left":
            steering_angle -= cfg.safety_critical_steering_rad * 0.42 * (left_risk ** 1.35)
        elif state.active_wall_side == "right":
            steering_angle += cfg.safety_critical_steering_rad * 0.42 * (right_risk ** 1.35)

        if abs(steering_angle) > 0.16:
            speed = min(speed, cfg.safety_curve_speed_limit)
        else:
            speed = min(speed, cfg.safety_straight_speed_limit)

        max_delta = 0.08
        if front_critical:
            max_delta = 0.24
        elif front_caution:
            max_delta = 0.14
        steering_angle = float(np.clip(
            steering_angle,
            state.last_steering_command - max_delta,
            state.last_steering_command + max_delta,
        ))
        steering_angle = float(np.clip(
            steering_angle,
            -cfg.steering_limit_rad,
            cfg.steering_limit_rad,
        ))
        state.last_steering_command = steering_angle

        return steering_angle, speed

    def middle_line_callback(self, data):
        cfg = self.config
        state = self.state
        center_left = cfg.center_index - 1

        dynamic_obs = False
        follow_mode = False
        overtake_mode = False
        p_gain = state.p_gain
        d_gain = cfg.d_default
        speed_rate = state.speed_rate
        turn_rate = state.turn_rate

        self.debug("###########################################################")
        dis_90, inten_90 = self.get_range(data, cfg.start_angle_deg, cfg.end_angle_deg)
        dis_90.reverse()
        inten_90.reverse()
        dis_obs_90 = copy.deepcopy(dis_90)
        length_dis = len(dis_90)

        left = 0
        right = 0
        obstacle_ranges_raw = []
        obstacle_ranges = []
        max_dis_num = []
        max_dir_num = []
        max_dis = 0.0
        max_dir_range = 0
        max_dis_index = 0
        max_dir_index = 0

        self.publish_front_scan(dis_90, data)

        dis_90 = self.fill_zeros_with_neighbors(dis_90)
        inten_90 = self.fill_zeros_with_neighbors(inten_90)
        dis_obs_90 = self.fill_zeros_with_neighbors(dis_obs_90)
        for i in range(length_dis):
            if dis_90[i] > cfg.dir_detect_threshold:
                dis_90[i] = cfg.dir_detect_threshold
            if dis_obs_90[i] > cfg.obs_detect_threshold:
                dis_obs_90[i] = cfg.obs_detect_threshold

        dis_90 = self.filter_anomalous_values(dis_90, cfg.dir_detect_threshold)
        dis_obs_90 = self.filter_anomalous_values(dis_obs_90, cfg.obs_detect_threshold)
        dis_90 = self.close_narrow_free_gaps(dis_90, cfg.dir_detect_threshold)
        dis_obs_90 = self.close_narrow_free_gaps(dis_obs_90, cfg.obs_detect_threshold)
        dis_90_copy = tuple(dis_90)

        for i in range(length_dis):
            if (
                dis_90[i] > max_dis
                and cfg.search_min_index < i < cfg.search_max_index
            ):
                max_dis = dis_90[i]
                max_dis_index = i

        if max_dis_index < center_left:
            left = 1
        else:
            right = 1

        for i in range(length_dis - 2):
            if (
                dis_obs_90[i] - dis_obs_90[i + 1] > cfg.obs_jump_threshold
                and len(obstacle_ranges_raw) % 2 == 0
            ):
                obstacle_ranges_raw.append(i + 1)
            elif (
                dis_obs_90[i + 1] - dis_obs_90[i] > cfg.obs_jump_threshold
                and len(obstacle_ranges_raw) % 2 == 1
            ):
                obstacle_ranges_raw.append(i)

        if len(obstacle_ranges_raw) % 2 == 1:
            obstacle_ranges_raw.append(length_dis - 1)

        obstacle_ranges = self.filter_small_obstacles(obstacle_ranges_raw)
        obstacle_ranges = self.filter_obstacles_by_variance(obstacle_ranges, dis_obs_90)

        if obstacle_ranges:
            for i in range(0, len(obstacle_ranges), 2):
                start = obstacle_ranges[i]
                end = obstacle_ranges[i + 1]
                obs_middle = dis_obs_90[int((start + end) / 2)]
                inflation = min(
                    (end - start) / 2 * (cfg.obstacle_inflation_ref_distance - obs_middle),
                    cfg.obstacle_inflation_limit,
                )
                inflate_left = int(max(start - max(inflation, 0), 0))
                inflate_right = int(min(end + max(inflation, 0), length_dis - 1))

                for j in range(inflate_left, inflate_right):
                    dis_obs_90[j] = obs_middle

                obstacle_ranges[i] = inflate_left
                obstacle_ranges[i + 1] = inflate_right
            self.debug("obstacles detected: %s", obstacle_ranges)
        else:
            self.debug("no obstacle detected")

        if obstacle_ranges:
            obstacle_count = int(len(obstacle_ranges) / 2)
            for i in range(obstacle_count + 1):
                if i == 0:
                    for j in range(obstacle_ranges[0] - 1, 0, -1):
                        if dis_obs_90[j] <= dis_obs_90[obstacle_ranges[0] + 1]:
                            max_dis_num.extend([j, obstacle_ranges[0] + 1])
                            break
                    if not max_dis_num:
                        for j in range(0, obstacle_ranges[0] - 1):
                            if dis_obs_90[j] >= dis_obs_90[obstacle_ranges[0] + 1]:
                                max_dis_num.extend([j, obstacle_ranges[0] + 1])
                                break
                elif i < obstacle_count:
                    max_dis_num.extend([obstacle_ranges[2 * i - 1], obstacle_ranges[2 * i]])
                else:
                    for j in range(obstacle_ranges[2 * i - 1] + 1, length_dis - 1):
                        if dis_obs_90[j] <= dis_obs_90[obstacle_ranges[2 * i - 1] - 1]:
                            max_dis_num.extend([obstacle_ranges[2 * i - 1] - 1, j])
                            break

            max_dis_val = 0
            max_dis_index_temp = max_dis_index
            for i in range(0, len(max_dis_num), 2):
                if max_dis_val < max_dis_num[i + 1] - max_dis_num[i]:
                    max_dis_val = max_dis_num[i + 1] - max_dis_num[i]
                    max_dis_index = (max_dis_num[i + 1] + max_dis_num[i]) / 2

                edge_delta = abs(dis_obs_90[length_dis - 1] - dis_obs_90[0])
                if (
                    left == 1
                    and max_dis_index < cfg.center_index
                    and dis_obs_90[0] < dis_obs_90[length_dis - 1] - cfg.edge_compensation_threshold
                ):
                    max_dis_index = max_dis_index + cfg.edge_compensation_gain * edge_delta
                elif (
                    right == 1
                    and max_dis_index > cfg.center_index
                    and dis_obs_90[0] - cfg.edge_compensation_threshold > dis_obs_90[length_dis - 1]
                ):
                    max_dis_index = max_dis_index - cfg.edge_compensation_gain * edge_delta

            self.debug("max_dis_index_temp %s", max_dis_index_temp)

            if len(obstacle_ranges) == 2:
                if max_dis_index_temp >= center_left:
                    self.debug("turn right")
                    if obstacle_ranges[0] >= center_left:
                        max_dis_index = int((center_left + obstacle_ranges[0]) / 2)
                    elif obstacle_ranges[1] <= center_left:
                        max_dis_index = max_dis_index_temp
                    else:
                        max_dis_index = max_dis_index_temp
                else:
                    if obstacle_ranges[0] >= center_left:
                        max_dis_index = max_dis_index_temp
                    elif obstacle_ranges[1] <= center_left:
                        max_dis_index = int((center_left + obstacle_ranges[1]) / 2)
                    else:
                        max_dis_index = max_dis_index_temp

            if len(obstacle_ranges) == 4:
                middle_temp = int((obstacle_ranges[1] + obstacle_ranges[2]) / 2)
                if max_dis_index_temp >= center_left:
                    if obstacle_ranges[0] >= center_left:
                        max_dis_index = int((center_left + obstacle_ranges[0]) / 2)
                    elif obstacle_ranges[1] <= center_left and middle_temp > center_left:
                        max_dis_index = int((obstacle_ranges[1] + max_dis_index_temp) / 2)
                    elif middle_temp <= center_left and obstacle_ranges[2] > center_left:
                        max_dis_index = middle_temp
                    else:
                        max_dis_index = max_dis_index_temp
                else:
                    self.debug("turn left")
                    if obstacle_ranges[0] > center_left:
                        max_dis_index = max_dis_index_temp
                    elif obstacle_ranges[0] <= center_left and middle_temp > center_left:
                        max_dis_index = middle_temp
                    elif middle_temp <= center_left and obstacle_ranges[3] > center_left:
                        max_dis_index = middle_temp
                    else:
                        max_dis_index = int((obstacle_ranges[3] + center_left) / 2)

        in_free_space = False
        for i, distance in enumerate(dis_90):
            if distance == cfg.dir_detect_threshold and not in_free_space:
                max_dir_num.append(i)
                in_free_space = True
            elif distance < cfg.dir_detect_threshold and in_free_space:
                max_dir_num.append(i - 1)
                in_free_space = False
        if in_free_space:
            max_dir_num.append(length_dis - 1)

        if len(max_dir_num) == 1:
            if max_dir_num[0] < cfg.center_index:
                max_dir_index = int(max_dir_num[0] / 2)
                self.debug(
                    "turn stage 1 left, direction: %s",
                    max_dir_index - length_dis / 2,
                )
            elif max_dir_num[0] > cfg.center_index:
                max_dir_index = int((max_dir_num[0] + length_dis - 2) / 2)
                self.debug(
                    "turn stage 1 right, direction: %s",
                    max_dir_index - length_dis / 2,
                )
            state.go_straight = False

        if len(max_dir_num) == 2:
            self.debug(
                "found %d max-distance region(s), width %d",
                int(len(max_dir_num) / 2),
                max_dir_num[1] - max_dir_num[0],
            )
            max_dir_index = int((max_dir_num[0] + max_dir_num[1]) / 2)
            max_dir_range = max_dir_num[1] - max_dir_num[0]

        if len(max_dir_num) > 2:
            self.debug("multiple max-distance regions, obstacle count: %s", len(obstacle_ranges) / 2)
            if obstacle_ranges:
                dynamic_obs = self.is_dynamic_obstacle(inten_90, max_dir_num)

            cand_space = []
            cand_dirs = []
            for i in range(0, len(max_dir_num), 2):
                cand_space.append(max_dir_num[i + 1] - max_dir_num[i])
                cand_dirs.append((max_dir_num[i + 1] + max_dir_num[i]) / 2)

            cand_dir_id = np.where(np.array(cand_space) > cfg.candidate_space_min)[0]
            if len(cand_dir_id) != 0:
                selected_dirs = np.array(cand_dirs)[cand_dir_id].tolist()
                selected_ranges = np.array(cand_space)[cand_dir_id].tolist()
                previous_dir = (
                    state.last_max_dir_index
                    if state.last_max_dir_index != 0
                    else cfg.center_index
                )
                scores = [
                    cfg.branch_center_weight * abs(direction - cfg.center_index)
                    + cfg.branch_continuity_weight * abs(direction - previous_dir)
                    for direction in selected_dirs
                ]
                max_dir_idx = int(np.argmin(scores))
                max_dir_index = selected_dirs[max_dir_idx]
                max_dir_range = selected_ranges[max_dir_idx]
                self.debug(
                    "branch continuity selected dir=%.1f previous=%s candidates=%s scores=%s",
                    max_dir_index,
                    previous_dir,
                    selected_dirs,
                    scores,
                )

                cand_dir_overtake_idx = np.where(np.array(cand_space) > cfg.overtake_space_min)[0]
                if dynamic_obs:
                    if cand_dir_overtake_idx.size:
                        overtake_mode = True
                    else:
                        follow_mode = True
            else:
                cand_dir_id = int(np.argmax(np.array(cand_space)))
                max_dir_index = cand_dirs[cand_dir_id]
                max_dir_range = cand_space[cand_dir_id]
                if dynamic_obs:
                    max_dir_index = int((max_dir_num[1] + max_dir_num[2]) / 2)
                    max_dir_range = max_dir_num[-1] - max_dir_num[0]
                    follow_mode = True

            if max_dir_index < cfg.center_index:
                max_dir_index -= cfg.direction_bias_offset
            else:
                max_dir_index += cfg.direction_bias_offset

        self.debug("%s %.3f", max_dir_num, p_gain)

        if cfg.straight_index_min <= max_dir_index <= cfg.straight_index_max:
            mean_straight = np.mean(
                dis_90_copy[cfg.straight_window_start : cfg.straight_window_end]
            )
            state.go_straight = True
            state.transition = False

            if state.last_in_straight and max_dir_range > cfg.straight_space_keep_threshold:
                self.debug(
                    "keep accelerating in straight, dir=%s space=%s",
                    max_dir_index - len(dis_90) / 2,
                    max_dir_range,
                )
                speed_rate *= cfg.straight_speed_rate_gain
                speed_rate = min(
                    speed_rate,
                    self.straight_speed_limit(mean_straight, bool(obstacle_ranges)),
                )
                self.debug("speed rate %.3f", speed_rate)
            else:
                speed_rate = cfg.initial_straight_speed_rate

            state.last_in_straight = True
        elif 0 < max_dir_index < cfg.straight_index_min:
            self.debug("turn stage 2 left, direction: %s", max_dir_index - length_dis / 2)
            p_gain = cfg.p_turn
            speed_rate = cfg.turn_speed_rate
            turn_rate = cfg.turn_rate_turn
            state.last_in_straight = False
        elif max_dir_index > cfg.straight_index_max:
            self.debug("turn stage 2 right, direction: %s", max_dir_index - length_dis / 2)
            p_gain = cfg.p_turn
            speed_rate = cfg.turn_speed_rate
            turn_rate = cfg.turn_rate_turn
            state.last_in_straight = False

        normal_case = True
        if len(max_dir_num) == 0 and (state.go_straight or state.transition):
            for i in range(length_dis - 2):
                if dis_90[i + 1] - dis_90[i] > cfg.turn_jump_threshold:
                    max_dir_index = int((i + 1 + len(dis_90) / 2) / 2)
                    rospy.logwarn(
                        "transition section detected, left turn ahead, dir=%f",
                        max_dir_index - len(dis_90) / 2,
                    )
                    p_gain = cfg.p_transition
                    normal_case = False
                elif dis_90[i] - dis_90[i + 1] > cfg.turn_jump_threshold:
                    max_dir_index = int((i + len(dis_90) / 2) / 2)
                    rospy.logwarn(
                        "transition section detected, right turn ahead, dir=%f",
                        max_dir_index - len(dis_90) / 2,
                    )
                    p_gain = cfg.p_transition
                    normal_case = False

            if normal_case:
                max_dir_index = state.last_max_dir_index
                self.debug(
                    "hidden case, keep last action and slow down, dir=%f",
                    max_dir_index - len(dis_90) / 2,
                )

                if state.last_in_hidden:
                    speed_rate *= cfg.hidden_speed_rate_decay
                    turn_rate *= cfg.turn_rate_hidden_growth
                    speed_rate = max(speed_rate, cfg.hidden_speed_rate_min)
                    turn_rate = min(turn_rate, cfg.turn_rate_hidden_max)
                else:
                    speed_rate = cfg.hidden_speed_rate_init
                    turn_rate = cfg.turn_rate_hidden_init
                state.last_in_hidden = True
            else:
                speed_rate = 1.0
                turn_rate = cfg.turn_rate_default
                state.last_in_hidden = False

            state.transition = True
            state.go_straight = False

        dis_90[0] += EPSILON
        dis_90[length_dis - 1] += EPSILON
        self.debug("max visible distance %.3f", max_dis)

        exp_term = -max(
            math.exp(-max_dis / cfg.dir_detect_threshold),
            cfg.angle_term_floor,
        ) * (max_dir_index - cfg.center_index) / 360 * math.pi
        lateral_term = (
            (dis_90[0] - dis_90[length_dis - 1]) / (dis_90[0] + dis_90[length_dis - 1])
        )

        boundary_detected = (
            dis_90[0] / dis_90[length_dis - 1] > cfg.boundary_ratio_threshold
            or dis_90[length_dis - 1] / dis_90[0] > cfg.boundary_ratio_threshold
        )

        if max_dir_index != 0:
            if boundary_detected:
                d_gain = cfg.d_boundary
                self.debug("strong boundary detected")
                angle = exp_term + cfg.lateral_term_gain_boundary * lateral_term
            else:
                angle = exp_term + cfg.lateral_term_gain_default * lateral_term
        else:
            if boundary_detected:
                angle = exp_term + cfg.zero_dir_lateral_term_gain_boundary * lateral_term
            else:
                angle = exp_term + cfg.zero_dir_lateral_term_gain_default * lateral_term

        self.debug("term1: %.6f, term2: %.6f", exp_term, lateral_term)

        steering_angle = p_gain * angle + d_gain * (angle - state.last_angle)
        state.last_angle = angle

        speed = cfg.base_speed * (
            cfg.speed_exp_gain * math.exp(-np.clip(abs(angle), 0, cfg.speed_angle_clip))
            + cfg.speed_exp_offset
        )

        steering_angle *= turn_rate
        steering_angle = np.clip(
            steering_angle,
            -cfg.steering_limit_rad,
            cfg.steering_limit_rad,
        )

        if steering_angle > 0:
            self.debug("steer left %.2f deg", abs(steering_angle * 180 / math.pi))
        else:
            self.debug("steer right %.2f deg", abs(steering_angle * 180 / math.pi))

        self.publish_arrow_marker(max_dir_index)
        state.last_max_dir_index = max_dir_index
        state.speed_rate = speed_rate
        state.turn_rate = turn_rate
        state.p_gain = p_gain

        # drive_msg = AckermannDriveStamped()
        # drive_msg.drive.steering_angle = steering_angle
        # drive_msg.drive.speed = speed_rate * speed
        drive_msg = AckermannDriveStamped()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = speed_rate * speed

        if follow_mode:
            self.debug("follow mode")
            drive_msg.drive.speed = min(cfg.follow_speed_limit, speed_rate * speed)
        elif overtake_mode:
            self.debug("overtake mode, speed %.3f", drive_msg.drive.speed)

        drive_msg.drive.steering_angle, drive_msg.drive.speed = self.apply_safety_constraints(
            dis_90_copy,
            drive_msg.drive.steering_angle,
            drive_msg.drive.speed,
        )
        if not rospy.is_shutdown():
            with self.keyboard_lock:
                self.last_auto_drive_msg = copy.deepcopy(drive_msg)
                published_drive_msg = (
                    copy.deepcopy(self.manual_drive_msg)
                    if self.manual_mode
                    else drive_msg
                )
            self.publish_drive(published_drive_msg)


def main():
    rospy.init_node("icra_test_controller")
    IcraTestController()
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
