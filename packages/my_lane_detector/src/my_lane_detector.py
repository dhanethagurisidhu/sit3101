#!/usr/bin/env python3

import rospy
import cv2
import numpy as np

from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge


class LaneDetector:

    def __init__(self):

        self.bridge = CvBridge()

        self.image_sub = rospy.Subscriber(
            "/reaper/camera_node/image/compressed",
            CompressedImage,
            self.image_callback,
            queue_size=1
        )

        rospy.init_node("my_lane_detector", anonymous=True)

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

        # Convert ROS image to OpenCV image
        img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")

        # Flip image
        img = cv2.flip(img, 0)

        # Crop image
        height, width, channels = img.shape
        cropped = img[int(height * 0.45):height, 0:width]

        # Convert BGR to HSV
        hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)

        # White lane mask
        lower_white = np.array([0, 0, 180])
        upper_white = np.array([180, 80, 255])

        white_mask = cv2.inRange(hsv, lower_white, upper_white)

        # Yellow lane mask
        lower_yellow = np.array([15, 80, 80])
        upper_yellow = np.array([40, 255, 255])

        yellow_mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        # Combine masks
        mask = cv2.bitwise_or(white_mask, yellow_mask)

        # Erosion and dilation
        kernel = np.ones((5, 5), np.uint8)

        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        # Edge detection
        edges = cv2.Canny(mask, 50, 150)

        # Hough transform
        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180,
            threshold=25,
            minLineLength=25,
            maxLineGap=15
        )

        # Draw lines
        final_output = self.output_lines(cropped, lines)

        # Show outputs
        cv2.imshow("Original Cropped Image", cropped)
        cv2.imshow("Colour Filter Mask", mask)
        cv2.imshow("Canny Edges", edges)
        cv2.imshow("Detected Lane Lines", final_output)

        cv2.waitKey(1)


if __name__ == "__main__":

    detector = LaneDetector()

    rospy.spin()
