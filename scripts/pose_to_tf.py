#!/usr/bin/env python3

import rospy
import tf2_ros
import math

from geometry_msgs.msg import TransformStamped
from turtlesim.msg import Pose


class PoseToTF:

    def __init__(self):

        self.broadcaster = tf2_ros.TransformBroadcaster()

        self.initial_x = None
        self.initial_y = None

        self.subscriber = rospy.Subscriber(
            '/turtle1/pose',
            Pose,
            self.pose_callback,
            queue_size=10
        )

        rospy.loginfo("Dynamic TF broadcaster started.")

    def pose_callback(self, pose):

        # Store the first position as the origin
        if self.initial_x is None:
            self.initial_x = pose.x
            self.initial_y = pose.y

            rospy.loginfo(
                "Initial position: x=%.3f, y=%.3f",
                self.initial_x,
                self.initial_y
            )

        transform = TransformStamped()

        # Parent and child coordinate frames
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"

        # Translation relative to the initial position
        transform.transform.translation.x = (
            pose.x - self.initial_x
        )

        transform.transform.translation.y = (
            pose.y - self.initial_y
        )

        transform.transform.translation.z = 0.0

        # Convert yaw angle to quaternion
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0

        transform.transform.rotation.z = math.sin(
            pose.theta / 2.0
        )

        transform.transform.rotation.w = math.cos(
            pose.theta / 2.0
        )

        # Publish the dynamic transformation
        self.broadcaster.sendTransform(transform)


if __name__ == '__main__':

    rospy.init_node('pose_to_tf')

    node = PoseToTF()

    rospy.spin()
