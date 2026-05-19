#!/usr/bin/env python3

import os
import cv2
import rospy
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge


class SaveBagImages:
    def __init__(self):
        rospy.init_node("save_bag_images", anonymous=True)

        self.bridge = CvBridge()
        self.count = 0

        self.save_dir = "/data/saved_lane_images"
        os.makedirs(self.save_dir, exist_ok=True)

        self.image_topic = "/reaper/camera_node/image/compressed"

        rospy.Subscriber(
            self.image_topic,
            CompressedImage,
            self.image_callback,
            queue_size=1
        )

        rospy.loginfo("Saving images from: %s", self.image_topic)
        rospy.loginfo("Images saved in: %s", self.save_dir)

    def image_callback(self, msg):
        img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")

        # Save every 20th frame
        if self.count % 20 == 0:
            filename = os.path.join(
                self.save_dir,
                "lane_image_%04d.jpg" % self.count
            )
            cv2.imwrite(filename, img)
            rospy.loginfo("Saved: %s", filename)

        self.count += 1


if __name__ == "__main__":
    SaveBagImages()
    rospy.spin()

