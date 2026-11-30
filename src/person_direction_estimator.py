#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B1: camera-relative person direction, monitoring only.

Python 2.7 / ROS Melodic. Compatible with the A2 rotated detector bridge.

Input:
  /person/bbox      std_msgs/Float32MultiArray
    [left, top, right, bottom, cx, cy, width, height, confidence]
  /person/visible   std_msgs/Bool

Output:
  /person/direction_error  std_msgs/Float32  (-1 left, +1 right)
  /person/direction_label  std_msgs/String   (LEFT/CENTER/RIGHT)
  /person/direction_valid  std_msgs/Bool     (10 Hz)
  /person/direction_status std_msgs/String   (10 Hz)

IMPORTANT:
- Input topics are not frame-synchronized and contain no capture timestamp.
- Error describes the position in the rotated, upright CAMERA image only.
- It is NOT a Pioneer-base bearing or a motion command.
- Keep Pioneer and PTU stationary for validation; no cmd_vel publishing.
"""
from __future__ import print_function

import math
import threading
import time
from collections import deque

import rospy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

IMAGE_WIDTH = 1280.0
IMAGE_HEIGHT = 720.0
MIN_CONFIDENCE = 0.70
EDGE_MARGIN = 20.0
GEOMETRY_TOLERANCE = 2.0
CENTER_DEADBAND = 0.08          # normalized image x error; ~51.2 px
MEDIAN_WINDOW = 5
MIN_CONSECUTIVE = 3
BBOX_TIMEOUT = 0.8              # seconds since latest accepted bbox
VISIBLE_TIMEOUT = 1.0           # seconds since latest visibility update
PUBLISH_PERIOD = 0.1            # valid/status heartbeat at 10 Hz


def finite_number(x):
    return not (math.isnan(x) or math.isinf(x))


def median(values):
    s = sorted(values)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def normalized_error(center_x):
    """-1 at left edge, 0 at image center, +1 at right edge."""
    return (center_x - 0.5 * IMAGE_WIDTH) / (0.5 * IMAGE_WIDTH)


def label_from_error(error):
    if error < -CENTER_DEADBAND:
        return 'LEFT'
    if error > CENTER_DEADBAND:
        return 'RIGHT'
    return 'CENTER'


class PersonDirectionEstimator(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.errors = deque(maxlen=MEDIAN_WINDOW)
        self.consecutive = 0
        self.valid = False
        self.status = 'WAITING_FOR_DATA'
        self.last_bbox_rx = None
        self.last_accepted_bbox_rx = None
        self.last_visible_rx = None
        self.visible = False
        self.last_label = None

        self.error_pub = rospy.Publisher(
            '/person/direction_error', Float32, queue_size=1)
        self.label_pub = rospy.Publisher(
            '/person/direction_label', String, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/direction_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/direction_status', String, queue_size=1)

        rospy.Subscriber('/person/bbox', Float32MultiArray,
                         self.bbox_callback, queue_size=1)
        rospy.Subscriber('/person/visible', Bool,
                         self.visible_callback, queue_size=1)
        rospy.Timer(rospy.Duration(PUBLISH_PERIOD), self.timer_callback)

        rospy.loginfo('B1 camera-relative direction estimator started; NO MOTION')
        rospy.loginfo('Image: %dx%d, center deadband: +/-%.2f',
                      int(IMAGE_WIDTH), int(IMAGE_HEIGHT), CENTER_DEADBAND)
        rospy.logwarn('BBox/visible lack frame IDs and sensor capture timestamps')

    def invalidate(self, reason):
        """Called with lock held. Invalid outputs have no meaningful error."""
        self.valid = False
        self.status = reason
        self.errors.clear()
        self.consecutive = 0
        self.last_label = None
        self.last_accepted_bbox_rx = None

    def visible_callback(self, msg):
        with self.lock:
            self.last_visible_rx = time.time()
            self.visible = bool(msg.data)
            if not self.visible:
                self.invalidate('PERSON_NOT_VISIBLE')

    def bbox_callback(self, msg):
        with self.lock:
            now = time.time()
            self.last_bbox_rx = now

            # Independent topics are not proven to represent the same frame.
            if self.last_visible_rx is None:
                self.invalidate('NO_VISIBILITY_DATA')
                return
            if now - self.last_visible_rx > VISIBLE_TIMEOUT:
                self.invalidate('STALE_VISIBILITY')
                return
            if not self.visible:
                self.invalidate('PERSON_NOT_VISIBLE')
                return
            if len(msg.data) != 9:
                self.invalidate('INVALID_BBOX_FORMAT')
                return

            v = list(msg.data)
            if not all(finite_number(x) for x in v):
                self.invalidate('NONFINITE_BBOX')
                return
            left, top, right, bottom, cx, cy, width, height, confidence = v

            if confidence < MIN_CONFIDENCE:
                self.invalidate('LOW_CONFIDENCE')
                return
            if (not (0 <= left < right <= IMAGE_WIDTH) or
                    not (0 <= top < bottom <= IMAGE_HEIGHT) or
                    width <= 0 or height <= 0):
                self.invalidate('INVALID_GEOMETRY')
                return
            if (abs(right - left - width) > GEOMETRY_TOLERANCE or
                    abs(bottom - top - height) > GEOMETRY_TOLERANCE or
                    abs(0.5 * (left + right) - cx) > GEOMETRY_TOLERANCE or
                    abs(0.5 * (top + bottom) - cy) > GEOMETRY_TOLERANCE):
                self.invalidate('INCONSISTENT_GEOMETRY')
                return
            if (left <= EDGE_MARGIN or top <= EDGE_MARGIN or
                    right >= IMAGE_WIDTH - EDGE_MARGIN or
                    bottom >= IMAGE_HEIGHT - EDGE_MARGIN):
                self.invalidate('CLIPPED_BBOX')
                return

            self.last_accepted_bbox_rx = now
            self.consecutive += 1
            self.errors.append(normalized_error(cx))
            if self.consecutive < MIN_CONSECUTIVE:
                self.valid = False
                self.status = 'WARMING_UP'
                return

            filtered_error = median(self.errors)
            direction = label_from_error(filtered_error)
            self.valid = True
            self.status = 'VALID'
            self.last_label = direction
            self.error_pub.publish(Float32(data=filtered_error))
            self.label_pub.publish(String(data=direction))
            rospy.loginfo_throttle(
                1.0, 'B1 direction=%s | error=%+.3f | center_x=%.1f px | conf=%.3f',
                direction, filtered_error, cx, confidence)

    def timer_callback(self, _event):
        with self.lock:
            now = time.time()
            if self.last_visible_rx is None:
                self.invalidate('NO_VISIBILITY_DATA')
            elif now - self.last_visible_rx > VISIBLE_TIMEOUT:
                self.invalidate('STALE_VISIBILITY')
            elif not self.visible:
                # Avoid redundant status changes; retain explicit invalid state.
                if self.status != 'PERSON_NOT_VISIBLE':
                    self.invalidate('PERSON_NOT_VISIBLE')
            elif self.last_bbox_rx is None:
                self.invalidate('WAITING_FOR_BBOX')
            elif now - self.last_bbox_rx > BBOX_TIMEOUT:
                self.invalidate('STALE_BBOX')
            elif (self.valid and self.last_accepted_bbox_rx is not None and
                  now - self.last_accepted_bbox_rx > BBOX_TIMEOUT):
                self.invalidate('STALE_ACCEPTED_BBOX')

            self.valid_pub.publish(Bool(data=self.valid))
            self.status_pub.publish(String(data=self.status))


if __name__ == '__main__':
    rospy.init_node('person_direction_estimator')
    PersonDirectionEstimator()
    rospy.spin()
