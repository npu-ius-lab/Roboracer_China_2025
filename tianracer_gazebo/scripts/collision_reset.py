#!/usr/bin/env python3

import copy
import math
import threading

import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from gazebo_msgs.msg import ContactsState, ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Bool, UInt32
from std_srvs.srv import Trigger, TriggerResponse


class CollisionResetNode:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name")
        self.initial_x = rospy.get_param("~initial_x", 0.0)
        self.initial_y = rospy.get_param("~initial_y", 0.0)
        self.initial_z = rospy.get_param("~initial_z", 0.0)
        self.initial_roll = rospy.get_param("~initial_roll", 0.0)
        self.initial_pitch = rospy.get_param("~initial_pitch", 0.0)
        self.initial_yaw = rospy.get_param("~initial_yaw", 0.0)
        self.capture_delay = rospy.get_param("~capture_delay", 2.0)
        self.capture_settled_pose = rospy.get_param("~capture_settled_pose", True)
        self.capture_max_distance = rospy.get_param("~capture_max_distance", 1.0)
        self.reset_delay = rospy.get_param("~reset_delay", 0.05)
        self.release_delay = rospy.get_param("~release_delay", 0.25)
        self.collision_cooldown = rospy.get_param("~collision_cooldown", 0.5)
        self.stall_timeout = rospy.get_param("~stall_timeout", 2.0)
        self.stall_check_period = rospy.get_param("~stall_check_period", 0.25)
        self.stall_progress_distance = rospy.get_param("~stall_progress_distance", 0.15)
        self.stall_min_command_speed = rospy.get_param("~stall_min_command_speed", 0.5)
        self.zero_publish_count = rospy.get_param("~zero_publish_count", 5)
        self.zero_publish_rate = rospy.get_param("~zero_publish_rate", 30.0)

        self.reset_lock = threading.Lock()
        self.reset_in_progress = False
        self.last_reset_time = rospy.Time(0)
        self.collision_count = 0
        self.latest_pose = None
        self.reset_pose = None
        self.last_progress_pose = None
        self.last_progress_time = rospy.Time.now()
        self.command_speed = 0.0
        self.stop_pub = rospy.Publisher("collision_stop", Bool, queue_size=1, latch=True)
        self.count_pub = rospy.Publisher("collision_count", UInt32, queue_size=1, latch=True)
        self.drive_pub = rospy.Publisher("ackermann_cmd_stamped", AckermannDriveStamped, queue_size=1)
        self.bump_sub = rospy.Subscriber("bumper_states", ContactsState, self.handle_collision, queue_size=1)
        self.drive_sub = rospy.Subscriber(
            "ackermann_cmd_stamped", AckermannDriveStamped, self.handle_drive_command, queue_size=1
        )
        self.model_states_sub = rospy.Subscriber("/gazebo/model_states", ModelStates, self.update_model_pose, queue_size=1)

        rospy.wait_for_service("/gazebo/set_model_state")
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.reset_service = rospy.Service("reset_to_start", Trigger, self.handle_manual_reset)
        self.stop_pub.publish(Bool(data=False))
        self.count_pub.publish(UInt32(data=0))
        rospy.Timer(rospy.Duration(self.capture_delay), self.capture_reset_pose, oneshot=True)
        rospy.Timer(rospy.Duration(self.stall_check_period), self.check_stall)
        rospy.loginfo("Collision reset monitor started for model %s", self.model_name)

    def publish_zero_drive(self):
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = rospy.Time.now()
        drive_msg.drive.speed = 0.0
        drive_msg.drive.steering_angle = 0.0
        self.drive_pub.publish(drive_msg)

    @staticmethod
    def quaternion_from_euler(roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        return (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )

    def update_model_pose(self, msg):
        if self.model_name not in msg.name:
            return

        index = msg.name.index(self.model_name)
        self.latest_pose = copy.deepcopy(msg.pose[index])
        if self.last_progress_pose is None:
            self.mark_progress()
            return

        distance = math.hypot(
            self.latest_pose.position.x - self.last_progress_pose.position.x,
            self.latest_pose.position.y - self.last_progress_pose.position.y,
        )
        if distance >= self.stall_progress_distance:
            self.mark_progress()

    def handle_drive_command(self, msg):
        was_stopped = abs(self.command_speed) < self.stall_min_command_speed
        self.command_speed = msg.drive.speed
        if was_stopped and abs(self.command_speed) >= self.stall_min_command_speed:
            self.mark_progress()

    def mark_progress(self):
        self.last_progress_pose = copy.deepcopy(self.latest_pose)
        self.last_progress_time = rospy.Time.now()

    def capture_reset_pose(self, _event):
        if not self.capture_settled_pose:
            rospy.loginfo("Settled reset pose capture disabled for %s", self.model_name)
            return

        if self.latest_pose is None:
            rospy.logwarn("Could not capture settled pose for %s, using launch pose fallback.", self.model_name)
            return

        distance_from_launch_pose = math.hypot(
            self.latest_pose.position.x - self.initial_x,
            self.latest_pose.position.y - self.initial_y,
        )
        if (
            abs(self.command_speed) >= self.stall_min_command_speed
            or distance_from_launch_pose > self.capture_max_distance
        ):
            rospy.logwarn(
                "Skipping settled reset pose capture for moving model %s; using launch pose fallback.",
                self.model_name,
            )
            return

        self.reset_pose = copy.deepcopy(self.latest_pose)
        rospy.loginfo("Captured settled reset pose for %s", self.model_name)

    def reset_model(self, reason):
        model_state = ModelState()
        model_state.model_name = self.model_name
        model_state.reference_frame = "world"

        if self.reset_pose is not None:
            model_state.pose = copy.deepcopy(self.reset_pose)
        else:
            model_state.pose.position.x = self.initial_x
            model_state.pose.position.y = self.initial_y
            model_state.pose.position.z = self.initial_z

            qx, qy, qz, qw = self.quaternion_from_euler(
                self.initial_roll,
                self.initial_pitch,
                self.initial_yaw,
            )
            model_state.pose.orientation.x = qx
            model_state.pose.orientation.y = qy
            model_state.pose.orientation.z = qz
            model_state.pose.orientation.w = qw

        model_state.twist.linear.x = 0.0
        model_state.twist.linear.y = 0.0
        model_state.twist.linear.z = 0.0
        model_state.twist.angular.x = 0.0
        model_state.twist.angular.y = 0.0
        model_state.twist.angular.z = 0.0

        response = self.set_model_state(model_state)
        if not response.success:
            rospy.logerr("Failed to reset model %s: %s", self.model_name, response.status_message)
            return False

        rospy.logwarn(
            "%s at x=%.3f y=%.3f command_speed=%.3f: %s reset to start pose.",
            reason,
            self.latest_pose.position.x if self.latest_pose is not None else float("nan"),
            self.latest_pose.position.y if self.latest_pose is not None else float("nan"),
            self.command_speed,
            self.model_name,
        )
        return True

    def perform_reset(self, reason, count_collision=False):
        if not self.reset_lock.acquire(False):
            return False

        try:
            self.reset_in_progress = True
            self.stop_pub.publish(Bool(data=True))

            rate = rospy.Rate(self.zero_publish_rate)
            for _ in range(self.zero_publish_count):
                self.publish_zero_drive()
                rate.sleep()

            rospy.sleep(self.reset_delay)
            success = self.reset_model(reason)
            self.publish_zero_drive()
            rospy.sleep(self.release_delay)

            if count_collision and success:
                self.collision_count += 1
                self.count_pub.publish(UInt32(data=self.collision_count))

            self.last_reset_time = rospy.Time.now()
            self.mark_progress()
            self.stop_pub.publish(Bool(data=False))
            return success
        finally:
            self.reset_in_progress = False
            self.reset_lock.release()

    def handle_collision(self, msg):
        if not msg.states or self.reset_in_progress:
            return

        if rospy.Time.now() - self.last_reset_time < rospy.Duration(self.collision_cooldown):
            return

        self.perform_reset("Collision detected", count_collision=True)

    def check_stall(self, _event):
        if self.reset_in_progress or abs(self.command_speed) < self.stall_min_command_speed:
            return

        if rospy.Time.now() - self.last_reset_time < rospy.Duration(self.collision_cooldown):
            return

        if rospy.Time.now() - self.last_progress_time >= rospy.Duration(self.stall_timeout):
            self.perform_reset("Stall detected", count_collision=True)

    def handle_manual_reset(self, _request):
        success = self.perform_reset("Manual reset requested")
        return TriggerResponse(
            success=success,
            message="Reset complete." if success else "Reset is already in progress.",
        )


def main():
    rospy.init_node("collision_reset")
    CollisionResetNode()
    rospy.spin()


if __name__ == "__main__":
    main()
