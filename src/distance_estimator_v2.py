#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""A4 V2: monitored monocular distance estimation for Pioneer 3-DX.

Python 2.7 / ROS Melodic. This node NEVER publishes motion commands.

Input:
  /person/bbox     std_msgs/Float32MultiArray
    [left, top, right, bottom, cx, cy, width, height, confidence]
  /person/visible  std_msgs/Bool

Output:
  /person/distance_m       std_msgs/Float32 (only on accepted stable samples)
  /person/distance_valid   std_msgs/Bool (heartbeat at 10 Hz)
  /person/distance_status  std_msgs/String (heartbeat at 10 Hz)

IMPORTANT: input topics are not frame-synchronized and have no capture stamps.
Reception-time freshness is NOT sensor acquisition-time freshness. This node
is for stationary, supervised MONITORING ONLY; NEVER for base motion control.
"""
from __future__ import print_function

import math
import threading
import time
from collections import Counter, deque

import rospy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String


# Calibration: 3 m and 4 m, with non-repeatable validation trials at 3.5 m.
K_M_PX = 1569.33
IMAGE_WIDTH_PX = 1280.0
IMAGE_HEIGHT_PX = 720.0
MIN_CONFIDENCE = 0.70
EDGE_MARGIN_PX = 20.0
GEOMETRY_TOLERANCE_PX = 2.0

# Experimental monitoring bounds, not a validated accuracy guarantee.
MIN_MONITOR_DISTANCE_M = 2.8
MAX_MONITOR_DISTANCE_M = 4.2

MEDIAN_WINDOW = 5
MIN_CONSECUTIVE = 3
# Reject sudden height jumps while re-acquiring three consistent detections.
# These are empirical screening parameters, not physical speed constraints.
MAX_HEIGHT_JUMP_PX = 40.0
MAX_HEIGHT_JUMP_FRACTION = 0.15

BBOX_TIMEOUT_S = 0.8
VISIBILITY_TIMEOUT_S = 1.0
STATUS_PERIOD_S = 0.1
DIAGNOSTIC_PERIOD_S = 10.0


def finite_number(value):
    return not (math.isnan(value) or math.isinf(value))


def median(values):
    sorted_values = sorted(values)
    n = len(sorted_values)
    if n % 2:
        return sorted_values[n // 2]
    return 0.5 * (sorted_values[n // 2 - 1] + sorted_values[n // 2])


class DistanceEstimatorV2(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.recent_heights = deque(maxlen=MEDIAN_WINDOW)
        self.consecutive = 0
        self.last_height = None
        self.last_bbox_rx = None
        self.last_visible_rx = None
        self.person_visible = False
        self.valid = False
        self.status = 'WAITING_FOR_DATA'
        self.last_distance = None

        self.counters = Counter()
        self.last_diag_time = time.time()

        self.distance_pub = rospy.Publisher(
            '/person/distance_m', Float32, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/distance_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/distance_status', String, queue_size=1)

        rospy.Subscriber('/person/bbox', Float32MultiArray,
                         self.bbox_callback, queue_size=1)
        rospy.Subscriber('/person/visible', Bool,
                         self.visible_callback, queue_size=1)
        self.status_timer = rospy.Timer(rospy.Duration(STATUS_PERIOD_S),
                                        self.status_timer_callback)

        rospy.loginfo('A4 V2 started: monitoring only, NO MOTION COMMANDS')
        rospy.loginfo('K=%.2f m*px | monitoring interval %.1f to %.1f m',
                      K_M_PX, MIN_MONITOR_DISTANCE_M, MAX_MONITOR_DISTANCE_M)
        rospy.logwarn('Input has no capture timestamp/frame ID; not motion-safe')

    def set_status(self, new_status):
        if self.status != new_status:
            rospy.loginfo('A4 V2 status: %s -> %s', self.status, new_status)
            self.status = new_status
        self.status = new_status

    def clear_measurement(self, reason):
        # Must be called with self.lock held.
        self.valid = False
        self.last_distance = None
        self.recent_heights.clear()
        self.consecutive = 0
        self.last_height = None
        self.set_status(reason)
        self.counters['rejected_' + reason] += 1

    def visible_callback(self, msg):
        with self.lock:
            self.last_visible_rx = time.time()
            self.person_visible = bool(msg.data)
            if not self.person_visible:
                # Conservative: do not retain a valid distance across a
                # not-visible indication, even if this causes flapping.
                if self.valid or self.consecutive:
                    self.clear_measurement('PERSON_NOT_VISIBLE')
                else:
                    self.set_status('PERSON_NOT_VISIBLE')

    def bbox_callback(self, msg):
        with self.lock:
            now = time.time()
            self.last_bbox_rx = now
            self.counters['bbox_received'] += 1

            # Visibility and bbox are independent ROS topics. This is only a
            # conservative gate, NOT proof that both refer to one video frame.
            if self.last_visible_rx is None:
                self.clear_measurement('NO_VISIBILITY_DATA')
                return
            if now - self.last_visible_rx > VISIBILITY_TIMEOUT_S:
                self.clear_measurement('STALE_VISIBILITY')
                return
            if not self.person_visible:
                self.clear_measurement('PERSON_NOT_VISIBLE')
                return

            if len(msg.data) != 9:
                self.clear_measurement('INVALID_BBOX_FORMAT')
                return
            values = list(msg.data)
            if not all(finite_number(v) for v in values):
                self.clear_measurement('NONFINITE_BBOX')
                return

            (left, top, right, bottom, cx, cy,
             width, height, confidence) = values

            if confidence < MIN_CONFIDENCE:
                self.clear_measurement('LOW_CONFIDENCE')
                return
            if (not (0.0 <= left < right <= IMAGE_WIDTH_PX) or
                    not (0.0 <= top < bottom <= IMAGE_HEIGHT_PX) or
                    width <= 0.0 or height <= 0.0):
                self.clear_measurement('INVALID_GEOMETRY')
                return
            if (abs((right - left) - width) > GEOMETRY_TOLERANCE_PX or
                    abs((bottom - top) - height) > GEOMETRY_TOLERANCE_PX or
                    abs(0.5 * (left + right) - cx) > GEOMETRY_TOLERANCE_PX or
                    abs(0.5 * (top + bottom) - cy) > GEOMETRY_TOLERANCE_PX):
                self.clear_measurement('INCONSISTENT_GEOMETRY')
                return
            if (left <= EDGE_MARGIN_PX or top <= EDGE_MARGIN_PX or
                    right >= IMAGE_WIDTH_PX - EDGE_MARGIN_PX or
                    bottom >= IMAGE_HEIGHT_PX - EDGE_MARGIN_PX):
                self.clear_measurement('CLIPPED_BBOX')
                return

            raw_distance = K_M_PX / height
            if (raw_distance < MIN_MONITOR_DISTANCE_M or
                    raw_distance > MAX_MONITOR_DISTANCE_M):
                self.clear_measurement('OUTSIDE_MONITORING_RANGE')
                return

            if self.last_height is not None:
                jump = abs(height - self.last_height)
                allowed_jump = max(MAX_HEIGHT_JUMP_PX,
                                   MAX_HEIGHT_JUMP_FRACTION * self.last_height)
                if jump > allowed_jump:
                    self.clear_measurement('HEIGHT_DISCONTINUITY')
                    return

            self.last_height = height
            self.recent_heights.append(height)
            self.consecutive += 1
            self.counters['bbox_quality_pass'] += 1

            if self.consecutive < MIN_CONSECUTIVE:
                self.valid = False
                self.last_distance = None
                self.set_status('WARMING_UP')
                return

            estimate = K_M_PX / median(self.recent_heights)
            self.last_distance = estimate
            self.valid = True
            self.set_status('VALID')
            self.counters['distance_published'] += 1
            self.distance_pub.publish(Float32(data=estimate))
            rospy.loginfo_throttle(
                1.0, 'A4 V2 distance=%.3f m | height=%.1f px | '
                'confidence=%.3f | consecutive=%d',
                estimate, height, confidence, self.consecutive)

    def status_timer_callback(self, _event):
        with self.lock:
            now = time.time()
            if self.last_visible_rx is None:
                if self.status != 'NO_VISIBILITY_DATA':
                    self.clear_measurement('NO_VISIBILITY_DATA')
            elif now - self.last_visible_rx > VISIBILITY_TIMEOUT_S:
                if self.status != 'STALE_VISIBILITY':
                    self.clear_measurement('STALE_VISIBILITY')
            elif not self.person_visible:
                if self.status != 'PERSON_NOT_VISIBLE':
                    self.clear_measurement('PERSON_NOT_VISIBLE')
            elif self.last_bbox_rx is None:
                if self.status != 'WAITING_FOR_BBOX':
                    self.clear_measurement('WAITING_FOR_BBOX')
            elif now - self.last_bbox_rx > BBOX_TIMEOUT_S:
                if self.status != 'STALE_BBOX':
                    self.clear_measurement('STALE_BBOX')

            self.valid_pub.publish(Bool(data=self.valid))
            self.status_pub.publish(String(data=self.status))

            if now - self.last_diag_time >= DIAGNOSTIC_PERIOD_S:
                received = self.counters['bbox_received']
                passed = self.counters['bbox_quality_pass']
                published = self.counters['distance_published']
                rejections = [
                    '%s:%d' % (key[9:], value)
                    for key, value in sorted(self.counters.items())
                    if key.startswith('rejected_') and value
                ]
                rospy.loginfo(
                    'A4 V2 cumulative: received=%d, quality_pass=%d, '
                    'published=%d | rejections={%s}',
                    received, passed, published, ', '.join(rejections))
                self.last_diag_time = now


if __name__ == '__main__':
    rospy.init_node('person_distance_estimator_v2')
    DistanceEstimatorV2()
    rospy.spin()
