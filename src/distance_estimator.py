#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""A4: Monocular person-distance estimate (ROS Melodic, Python 2.7).

Subscribes:
  /person/bbox     std_msgs/Float32MultiArray
                   [left, top, right, bottom, cx, cy, width, height, confidence]
  /person/visible  std_msgs/Bool

Publishes:
  /person/distance_m       std_msgs/Float32 (only for valid estimates)
  /person/distance_valid   std_msgs/Bool (10 Hz)
  /person/distance_status  std_msgs/String (10 Hz)

MONITORING ONLY: does not publish velocity or PTU commands.
The input bounding-box message has no acquisition timestamp. Fresh reception
cannot establish capture-time freshness; never use this node for motion control
without adding source timestamps and independent safety checks.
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
K_M_PX = 1569.33
MIN_CONFIDENCE = 0.70
EDGE_MARGIN_PX = 20.0

# Validation/calibration points were at 3.0--4.0 m.
# The slightly wider limits below are ONLY for experimental monitoring.
MIN_ESTIMATED_DISTANCE_M = 2.8
MAX_ESTIMATED_DISTANCE_M = 4.2

MEDIAN_WINDOW = 5
MIN_CONSECUTIVE_SAMPLES = 3
BBOX_TIMEOUT_S = 0.8
VISIBILITY_TIMEOUT_S = 1.0
TIMER_PERIOD_S = 0.1
GEOMETRY_TOLERANCE_PX = 2.0


def is_finite(number):
    return not (math.isnan(number) or math.isinf(number))


def median(numbers):
    ordered = sorted(numbers)
    n = len(ordered)
    if n % 2:
        return ordered[n // 2]
    return 0.5 * (ordered[n // 2 - 1] + ordered[n // 2])


class DistanceEstimator(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.heights = deque(maxlen=MEDIAN_WINDOW)
        self.consecutive_count = 0
        self.visible = False
        self.last_visibility_rx = None
        self.last_valid_bbox_rx = None
        self.valid = False
        self.status = 'WAITING_FOR_DATA'
        self.last_distance = None

        self.distance_pub = rospy.Publisher(
            '/person/distance_m', Float32, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/distance_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/distance_status', String, queue_size=1)

        rospy.Subscriber('/person/visible', Bool,
                         self.visible_callback, queue_size=1)
        rospy.Subscriber('/person/bbox', Float32MultiArray,
                         self.bbox_callback, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(TIMER_PERIOD_S),
                                 self.timer_callback)
        rospy.loginfo('A4 distance estimator started (MONITORING ONLY)')
        rospy.loginfo('K=%.2f m*px; monitoring range %.1f--%.1f m',
                      K_M_PX, MIN_ESTIMATED_DISTANCE_M,
                      MAX_ESTIMATED_DISTANCE_M)

    def invalidate(self, reason):
        # Called while holding self.lock.
        if self.status != reason:
            rospy.loginfo('Distance status: %s', reason)
        self.status = reason
        self.valid = False
        self.last_distance = None
        self.last_valid_bbox_rx = None
        self.heights.clear()
        self.consecutive_count = 0
        self.valid_pub.publish(Bool(data=False))
        self.status_pub.publish(String(data=reason))

    def visible_callback(self, msg):
        with self.lock:
            self.last_visibility_rx = time.time()
            self.visible = bool(msg.data)
            if not self.visible:
                self.invalidate('PERSON_NOT_VISIBLE')

    def bbox_callback(self, msg):
        with self.lock:
            now = time.time()
            if self.last_visibility_rx is None:
                self.invalidate('NO_VISIBILITY_DATA')
                return
            if now - self.last_visibility_rx > VISIBILITY_TIMEOUT_S:
                self.invalidate('STALE_VISIBILITY')
                return
            if not self.visible:
                self.invalidate('PERSON_NOT_VISIBLE')
                return
            if len(msg.data) != 9:
                self.invalidate('INVALID_BBOX_FORMAT')
                return

            values = list(msg.data)
            if not all(is_finite(v) for v in values):
                self.invalidate('NONFINITE_BBOX')
                return

            (left, top, right, bottom,
             cx, cy, width, height, confidence) = values

            if confidence < MIN_CONFIDENCE:
                self.invalidate('LOW_CONFIDENCE')
                return
            if (not (0 <= left < right <= IMAGE_WIDTH) or
                    not (0 <= top < bottom <= IMAGE_HEIGHT) or
                    width <= 0 or height <= 0):
                self.invalidate('INVALID_GEOMETRY')
                return
            if (abs((right - left) - width) > GEOMETRY_TOLERANCE_PX or
                    abs((bottom - top) - height) > GEOMETRY_TOLERANCE_PX or
                    abs(0.5 * (left + right) - cx) > GEOMETRY_TOLERANCE_PX or
                    abs(0.5 * (top + bottom) - cy) > GEOMETRY_TOLERANCE_PX):
                self.invalidate('INCONSISTENT_GEOMETRY')
                return
            if (left <= EDGE_MARGIN_PX or top <= EDGE_MARGIN_PX or
                    right >= IMAGE_WIDTH - EDGE_MARGIN_PX or
                    bottom >= IMAGE_HEIGHT - EDGE_MARGIN_PX):
                self.invalidate('CLIPPED_BBOX')
                return

            raw_distance = K_M_PX / height
            if not (MIN_ESTIMATED_DISTANCE_M <= raw_distance <=
                    MAX_ESTIMATED_DISTANCE_M):
                self.invalidate('OUTSIDE_MONITORING_RANGE')
                return

            self.last_valid_bbox_rx = now
            self.heights.append(height)
            self.consecutive_count += 1
            if self.consecutive_count < MIN_CONSECUTIVE_SAMPLES:
                self.status = 'WARMING_UP'
                self.valid = False
                return

            estimated_distance = K_M_PX / median(self.heights)
            self.last_distance = estimated_distance
            self.valid = True
            self.status = 'VALID'
            self.distance_pub.publish(Float32(data=estimated_distance))
            rospy.loginfo_throttle(
                1.0,
                'Distance %.3f m | height %.1f px | confidence %.3f',
                estimated_distance, height, confidence)

    def timer_callback(self, _event):
        with self.lock:
            now = time.time()
            if self.last_visibility_rx is None:
                self.invalidate('NO_VISIBILITY_DATA')
                return
            if now - self.last_visibility_rx > VISIBILITY_TIMEOUT_S:
                self.invalidate('STALE_VISIBILITY')
                return
            if not self.visible:
                self.invalidate('PERSON_NOT_VISIBLE')
                return
            if self.last_valid_bbox_rx is None:
                if self.status not in ('WARMING_UP', 'LOW_CONFIDENCE',
                                      'CLIPPED_BBOX', 'INVALID_GEOMETRY',
                                      'INCONSISTENT_GEOMETRY',
                                      'NONFINITE_BBOX',
                                      'INVALID_BBOX_FORMAT',
                                      'OUTSIDE_MONITORING_RANGE'):
                    self.status = 'WAITING_FOR_VALID_BBOX'
            elif now - self.last_valid_bbox_rx > BBOX_TIMEOUT_S:
                self.invalidate('STALE_BBOX')
                return

            self.valid_pub.publish(Bool(data=self.valid))
            self.status_pub.publish(String(data=self.status))


if __name__ == '__main__':
    rospy.init_node('person_distance_estimator')
    DistanceEstimator()
    rospy.spin()
