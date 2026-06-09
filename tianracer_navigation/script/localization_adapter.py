#!/usr/bin/env python3

import math

import rospy
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


class LocalizationAdapter:
    def __init__(self):
        self.mode = rospy.get_param("~mode", "odom")
        self.odom_topic = rospy.get_param("~odom_topic", "odom")
        self.amcl_topic = rospy.get_param("~amcl_topic", "amcl_pose")
        self.output_topic = rospy.get_param("~output_topic", "localized_odom")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        self.last_odom = None
        self.last_amcl = None
        self.pub = rospy.Publisher(self.output_topic, Odometry, queue_size=1)

        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=1)
        if self.mode in ("amcl", "amcl_odom"):
            rospy.Subscriber(self.amcl_topic, PoseWithCovarianceStamped, self.amcl_cb, queue_size=1)

    def odom_cb(self, msg):
        self.last_odom = msg
        if self.mode == "odom":
            out = Odometry()
            out.header = msg.header
            out.header.frame_id = self.map_frame
            out.child_frame_id = msg.child_frame_id or self.base_frame
            out.pose = msg.pose
            out.twist = msg.twist
            self.pub.publish(out)
        elif self.mode == "amcl_odom" and self.last_amcl is not None:
            self.publish_amcl_with_odom_twist()

    def amcl_cb(self, msg):
        self.last_amcl = msg
        if self.mode == "amcl":
            out = Odometry()
            out.header = msg.header
            out.header.frame_id = self.map_frame
            out.child_frame_id = self.base_frame
            out.pose = msg.pose
            if self.last_odom is not None:
                out.twist = self.last_odom.twist
            self.pub.publish(out)
        elif self.mode == "amcl_odom" and self.last_odom is not None:
            self.publish_amcl_with_odom_twist()

    def publish_amcl_with_odom_twist(self):
        out = Odometry()
        out.header = self.last_amcl.header
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.base_frame
        out.pose = self.last_amcl.pose
        out.twist = self.last_odom.twist
        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("localization_adapter")
    LocalizationAdapter()
    rospy.spin()
