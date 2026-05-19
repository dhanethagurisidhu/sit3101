#!/usr/bin/env python3

import cv2
import numpy as np
import rospy

from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge


class LaneDetector:

    def __init__(self):
        rospy.init_node("my_lane_detector", anonymous=True)

        self.bridge = CvBridge()
        self.image_topic = "/reaper/camera_node/image/compressed"

        self.image_sub = rospy.Subscriber(
            self.image_topic,
            CompressedImage,
            self.image_callback,
            queue_size=1
        )

        rospy.loginfo("my_lane_detector subscribed to %s", self.image_topic)

    def output_lines(self, original_image, lines):
        output = np.copy(original_image)

        if lines is not None:
            for i in range(len(lines)):
                l = lines[i][0]

                cv2.line(
                    output,
                    (l[0], l[1]),
                    (l[2], l[3]),
                    (255, 0, 0),
                    2,
                    cv2.LINE_AA
                )

                cv2.circle(output, (l[0], l[1]), 3, (0, 255, 0), -1)
                cv2.circle(output, (l[2], l[3]), 3, (0, 0, 255), -1)

        return output

    def image_callback(self, msg):
        img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")

        # If image is upside down, keep this commented.
        # img = cv2.flip(img, 0)

        height, width, channels = img.shape
        cropped = img[int(height * 0.45):height, 0:width]

        hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)

        lower_white = np.array([0, 0, 180])
        upper_white = np.array([180, 80, 255])
        white_mask = cv2.inRange(hsv, lower_white, upper_white)

        lower_yellow = np.array([15, 80, 80])
        upper_yellow = np.array([40, 255, 255])
        yellow_mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        mask = cv2.bitwise_or(white_mask, yellow_mask)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        edges = cv2.Canny(mask, 50, 150)

        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180,
            threshold=25,
            minLineLength=25,
            maxLineGap=15
        )

        final_output = self.output_lines(cropped, lines)

        cv2.imshow("Original Cropped Image", cropped)
        cv2.imshow("Colour Filter Mask", mask)
        cv2.imshow("Canny Edges", edges)
        cv2.imshow("Detected Lane Lines", final_output)

        cv2.waitKey(1)


if __name__ == "__main__":
    detector = LaneDetector()
    rospy.spin()
