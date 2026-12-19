#!/usr/bin/env python3

import cv2
import time

from cv_bridge import CvBridge


class TrafficLightDetector:

    def __init__(self):

        self.bridge = CvBridge()

        self.light = 'UNKNOWN'
        self.light_since = None
        self.last_stamp = None

        self.latest = ('UNKNOWN', 0.0, None)

    def update(self, msg):

        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        light = self.detect_light(image)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

        if light != self.light or self.light_since is None or (self.last_stamp is not None and not 0 <= stamp - self.last_stamp <= 0.4):
            self.light = light
            self.light_since = stamp

        duration = max(0.0, stamp - self.light_since)

        self.last_stamp = stamp
        self.latest = (light, duration, time.monotonic())

    def detect_light(self, image):

        roi = image[120:195, 175:240]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        red_mask1 = cv2.inRange(hsv, (0, 100, 165), (12, 255, 255))
        red_mask2 = cv2.inRange(hsv, (170, 100, 165), (179, 255, 255))
        red_mask = cv2.bitwise_or(red_mask1, red_mask2)

        green_mask = cv2.inRange(hsv, (35, 100, 165), (95, 255, 255))

        red = cv2.countNonZero(red_mask) >= 10
        green = cv2.countNonZero(green_mask) >= 10

        if red and not green: return 'RED'
        elif green and not red: return 'GREEN'
        return 'UNKNOWN'

    def get_light(self):
        light, duration, image_time = self.latest
        if image_time is None or time.monotonic() - image_time > 1.0: return 'UNKNOWN', 0.0
        return light, duration