#!/usr/bin/env python3

import csv
import math
import os
import subprocess
import sys
from datetime import datetime

import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String, UInt32
from std_srvs.srv import Trigger, TriggerResponse


class ReactiveRaceMonitor:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", "tianracer")
        self.start_radius = rospy.get_param("~start_radius", 0.75)
        self.departure_radius = rospy.get_param("~departure_radius", 2.0)
        self.min_lap_distance = rospy.get_param("~min_lap_distance", 15.0)
        self.teleport_threshold = rospy.get_param("~teleport_threshold", 2.0)
        self.status_period = rospy.get_param("~status_period", 2.0)
        self.sample_distance = rospy.get_param("~sample_distance", 0.04)
        self.reverse_speed_threshold = rospy.get_param("~reverse_speed_threshold", -0.08)
        self.reverse_confirm_samples = rospy.get_param("~reverse_confirm_samples", 4)
        self.output_dir = os.path.expanduser(
            rospy.get_param("~output_dir", "/tmp/tianracer_trajectories")
        )
        self.map_yaml = rospy.get_param("~map_yaml", "")
        self.analysis_script = rospy.get_param("~analysis_script", "")

        self.start_position = None
        self.last_position = None
        self.run_started_at = None
        self.lap_started_at = None
        self.distance = 0.0
        self.lap_distance = 0.0
        self.lap_count = 0
        self.collision_count = 0
        self.departed = False
        self.commanded_speed = 0.0
        self.reverse_sample_count = 0
        self.reverse_event_count = 0
        self.lap_reverse_event_count = 0
        self.lap_samples = []

        self.status_pub = rospy.Publisher("race_status", String, queue_size=1, latch=True)
        self.model_states_sub = rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self.handle_model_states, queue_size=1
        )
        self.collision_sub = rospy.Subscriber(
            "collision_count", UInt32, self.handle_collision_count, queue_size=1
        )
        self.command_sub = rospy.Subscriber(
            "ackermann_cmd_stamped",
            AckermannDriveStamped,
            self.handle_drive_command,
            queue_size=1,
        )
        self.reset_service = rospy.Service("reset_race_stats", Trigger, self.handle_reset_stats)
        rospy.Timer(rospy.Duration(self.status_period), self.publish_status)
        os.makedirs(self.output_dir, exist_ok=True)

    @staticmethod
    def planar_distance(first, second):
        return math.hypot(first[0] - second[0], first[1] - second[1])

    @staticmethod
    def yaw_from_quaternion(quaternion):
        return math.atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
        )

    def handle_drive_command(self, msg):
        self.commanded_speed = msg.drive.speed

    def record_sample(self, now, position, yaw, forward_speed):
        if self.lap_samples:
            previous = self.lap_samples[-1]
            if self.planar_distance(position, (previous["x"], previous["y"])) < self.sample_distance:
                return

        reversing = forward_speed < self.reverse_speed_threshold
        if reversing:
            self.reverse_sample_count += 1
            if self.reverse_sample_count == self.reverse_confirm_samples:
                self.reverse_event_count += 1
                self.lap_reverse_event_count += 1
                rospy.logwarn(
                    "REVERSE_DETECTED x=%.3f y=%.3f yaw=%.3f forward_speed=%.3f command=%.3f",
                    position[0],
                    position[1],
                    yaw,
                    forward_speed,
                    self.commanded_speed,
                )
        else:
            self.reverse_sample_count = 0

        self.lap_samples.append(
            {
                "time": now.to_sec(),
                "x": position[0],
                "y": position[1],
                "yaw": yaw,
                "forward_speed": forward_speed,
                "commanded_speed": self.commanded_speed,
                "reversing": int(reversing),
            }
        )

    def save_completed_lap(self, lap_time):
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        csv_path = os.path.join(self.output_dir, "lap_%03d_%s.csv" % (self.lap_count, stamp))
        with open(csv_path, "w", newline="") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=self.lap_samples[0].keys())
            writer.writeheader()
            writer.writerows(self.lap_samples)

        rospy.logwarn(
            "TRAJECTORY_SAVED lap=%d samples=%d reverse_events=%d path=%s",
            self.lap_count,
            len(self.lap_samples),
            self.lap_reverse_event_count,
            csv_path,
        )
        if self.map_yaml and self.analysis_script:
            command = [
                sys.executable,
                self.analysis_script,
                "--map",
                self.map_yaml,
                "--trajectory",
                csv_path,
                "--lap-time",
                "%.6f" % lap_time,
            ]
            try:
                subprocess.check_call(command)
            except (OSError, subprocess.CalledProcessError) as error:
                rospy.logerr("Trajectory analysis failed: %s", error)

    def handle_model_states(self, msg):
        if self.model_name not in msg.name:
            return

        model_index = msg.name.index(self.model_name)
        pose = msg.pose[model_index]
        twist = msg.twist[model_index]
        position = (pose.position.x, pose.position.y)
        yaw = self.yaw_from_quaternion(pose.orientation)
        forward_speed = twist.linear.x * math.cos(yaw) + twist.linear.y * math.sin(yaw)
        now = rospy.Time.now()

        if self.start_position is None:
            self.start_position = position
            self.last_position = position
            self.run_started_at = now
            self.lap_started_at = now
            rospy.loginfo(
                "Race monitor initialized for %s at x=%.3f y=%.3f",
                self.model_name,
                position[0],
                position[1],
            )
            return

        self.record_sample(now, position, yaw, forward_speed)
        step_distance = self.planar_distance(position, self.last_position)
        self.last_position = position
        if step_distance < self.teleport_threshold:
            self.distance += step_distance
            self.lap_distance += step_distance

        start_distance = self.planar_distance(position, self.start_position)
        if start_distance > self.departure_radius:
            self.departed = True

        if (
            self.departed
            and start_distance < self.start_radius
            and self.lap_distance >= self.min_lap_distance
        ):
            lap_time = max((now - self.lap_started_at).to_sec(), 1e-6)
            self.lap_count += 1
            rospy.logwarn(
                "LAP_COMPLETE lap=%d time=%.2fs distance=%.2fm avg_speed=%.2fm/s collisions=%d",
                self.lap_count,
                lap_time,
                self.lap_distance,
                self.lap_distance / lap_time,
                self.collision_count,
            )
            self.save_completed_lap(lap_time)
            self.lap_started_at = now
            self.lap_distance = 0.0
            self.departed = False
            self.lap_samples = []
            self.lap_reverse_event_count = 0

    def handle_collision_count(self, msg):
        self.collision_count = msg.data
        self.departed = False
        self.lap_distance = 0.0
        self.lap_started_at = rospy.Time.now()
        self.lap_samples = []
        self.reverse_sample_count = 0
        self.lap_reverse_event_count = 0

    def status_text(self):
        if self.run_started_at is None:
            return "waiting_for_model"

        elapsed = max((rospy.Time.now() - self.run_started_at).to_sec(), 1e-6)
        return (
            "model=%s elapsed=%.2f distance=%.2f avg_speed=%.2f "
            "lap_distance=%.2f laps=%d collisions=%d reverse_events=%d departed=%s"
            % (
                self.model_name,
                elapsed,
                self.distance,
                self.distance / elapsed,
                self.lap_distance,
                self.lap_count,
                self.collision_count,
                self.reverse_event_count,
                self.departed,
            )
        )

    def publish_status(self, _event):
        text = self.status_text()
        self.status_pub.publish(String(data=text))
        rospy.loginfo(text)

    def handle_reset_stats(self, _request):
        self.start_position = self.last_position
        self.run_started_at = rospy.Time.now()
        self.lap_started_at = self.run_started_at
        self.distance = 0.0
        self.lap_distance = 0.0
        self.lap_count = 0
        self.departed = False
        self.lap_samples = []
        self.reverse_sample_count = 0
        self.reverse_event_count = 0
        self.lap_reverse_event_count = 0
        return TriggerResponse(success=True, message="Race statistics reset.")


def main():
    rospy.init_node("reactive_race_monitor")
    ReactiveRaceMonitor()
    rospy.spin()


if __name__ == "__main__":
    main()
