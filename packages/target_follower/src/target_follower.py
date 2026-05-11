#!/usr/bin/env python3

import rospy
from duckietown_msgs.msg import Twist2DStamped
from duckietown_msgs.msg import AprilTagDetectionArray

class TargetFollower:
    def __init__(self):
        self.robot_name = "reaper"

        self.cmd_pub = rospy.Publisher(
            "/" + self.robot_name + "/car_cmd_switch_node/cmd",
            Twist2DStamped,
            queue_size=1
        )

        rospy.Subscriber(
            "/" + self.robot_name + "/apriltag_detector_node/detections",
            AprilTagDetectionArray,
            self.callback,
            queue_size=1
        )

        rospy.on_shutdown(self.clean_shutdown)
        rospy.loginfo("Target follower started")

    def callback(self, msg):
        self.move_robot(msg.detections)

    def move_robot(self, detections):
        cmd = Twist2DStamped()
        cmd.header.stamp = rospy.Time.now()

        if len(detections) == 0:
            cmd.v = 0.0
            cmd.omega = 0.0
            self.cmd_pub.publish(cmd)
            rospy.loginfo("No tag detected")
            return

        tag = detections[0]

        x = tag.transform.translation.x
        y = tag.transform.translation.y
        z = tag.transform.translation.z
        tag_id = tag.tag_id

        rospy.loginfo("Tag ID: %s | x: %.2f y: %.2f z: %.2f", tag_id, x, y, z)

        error = x

        kp = 4.0
        min_omega = 1.0
        max_omega = 3.0

        cmd.v = 0.0

        if abs(error) < 0.03:
            cmd.omega = 0.0
        else:
            omega = kp * error

            if omega > 0:
                omega = max(min_omega, min(omega, max_omega))
            else:
                omega = min(-min_omega, max(omega, -max_omega))

            cmd.omega = -omega

        self.cmd_pub.publish(cmd)

    def clean_shutdown(self):
        rospy.loginfo("Stopping robot")
        cmd = Twist2DStamped()
        cmd.header.stamp = rospy.Time.now()
        cmd.v = 0.0
        cmd.omega = 0.0
        self.cmd_pub.publish(cmd)

if __name__ == "__main__":
    rospy.init_node("target_follower_node")
    follower = TargetFollower()
    rospy.spin()
