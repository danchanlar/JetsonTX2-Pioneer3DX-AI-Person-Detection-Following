#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B1 v2: robust camera-relative person direction (ROS Melodic / Python 2.7).

Inputs:
  /person/bbox       std_msgs/Float32MultiArray
      [left, top, right, bottom, cx, cy, width, height, confidence]
  /person/visible    std_msgs/Bool

Original outputs (unchanged names/types):
  /person/direction_error   std_msgs/Float32 (published only when valid)
  /person/direction_label   std_msgs/String  (published only when valid)
  /person/direction_valid   std_msgs/Bool    (10 Hz)
  /person/direction_status  std_msgs/String  (10 Hz)

Additional diagnostics:
  /person/direction_diagnostics  std_msgs/String (1 Hz, counters)

No velocity publishing. The bbox and visible topics have no common capture timestamp:
receiving 'visible=True' cannot prove it describes the same camera frame as bbox.
Run in dry-run only until real time stamping/association is verified.
"""
from __future__ import print_function

import math
import threading
import time
from collections import deque, Counter

import rospy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

IMAGE_WIDTH = 1280.0
IMAGE_HEIGHT = 720.0
MIN_CONFIDENCE = 0.70       # NEVER publish motion-eligible direction below this
SOFT_CONFIDENCE_FLOOR = 0.65  # retain history for one borderline sample only
EDGE_MARGIN = 20.0
GEOMETRY_TOLERANCE = 2.0
CENTER_DEADBAND = 0.08
MEDIAN_WINDOW = 5
MIN_CONSECUTIVE = 3
RECOVERY_CONSECUTIVE = 2   # full-confidence boxes needed after one soft dip
BBOX_TIMEOUT = 0.8
VISIBLE_TIMEOUT = 1.0
PUBLISH_PERIOD = 0.1
DIAGNOSTICS_PERIOD = 1.0


def finite_number(x):
    return not (math.isnan(x) or math.isinf(x))


def median(values):
    s = sorted(values)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def normalized_error(center_x):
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
        self.recovery_remaining = 0
        self.soft_dips = 0
        self.valid = False
        self.status = 'WAITING_FOR_DATA'
        self.last_bbox_rx = None
        self.last_accepted_bbox_rx = None
        self.last_visible_rx = None
        self.visible = False
        self.last_label = None
        self.counters = Counter()

        self.error_pub = rospy.Publisher('/person/direction_error', Float32, queue_size=1)
        self.label_pub = rospy.Publisher('/person/direction_label', String, queue_size=1)
        self.valid_pub = rospy.Publisher('/person/direction_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher('/person/direction_status', String, queue_size=1)
        self.diag_pub = rospy.Publisher('/person/direction_diagnostics', String, queue_size=1)

        rospy.Subscriber('/person/bbox', Float32MultiArray,
                         self.bbox_callback, queue_size=1)
        rospy.Subscriber('/person/visible', Bool,
                         self.visible_callback, queue_size=1)
        rospy.Timer(rospy.Duration(PUBLISH_PERIOD), self.timer_callback)
        rospy.Timer(rospy.Duration(DIAGNOSTICS_PERIOD), self.diagnostics_callback)
        rospy.loginfo('B1 v2 robust direction estimator (MONITORING ONLY; NO MOTION)')
        rospy.logwarn('BBox and visible have NO shared capture timestamps. Direction is camera-relative.')

    def invalidate(self, reason, keep_history=False):
        """Called under lock; invalid states never publish an error/label."""
        if self.status != reason:
            self.counters['status_' + reason] += 1
        self.valid = False
        self.status = reason
        self.last_label = None
        if not keep_history:
            self.errors.clear()
            self.consecutive = 0
            self.recovery_remaining = 0
            self.soft_dips = 0
            self.last_accepted_bbox_rx = None

    def visible_callback(self, msg):
        with self.lock:
            self.last_visible_rx = time.time()
            self.visible = bool(msg.data)
            if not self.visible:
                self.counters['visible_false'] += 1
                self.invalidate('PERSON_NOT_VISIBLE')

    def bbox_callback(self, msg):
        with self.lock:
            now = time.time()
            self.last_bbox_rx = now
            self.counters['bbox_received'] += 1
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

            if confidence < MIN_CONFIDENCE:
                self.counters['confidence_below_070'] += 1
                # A single borderline frame never yields valid direction; it
                # only preserves the last high-confidence filter history.
                if (confidence >= SOFT_CONFIDENCE_FLOOR and
                        self.consecutive >= MIN_CONSECUTIVE and
                        self.soft_dips == 0 and
                        self.last_accepted_bbox_rx is not None and
                        now - self.last_accepted_bbox_rx <= BBOX_TIMEOUT):
                    self.soft_dips = 1
                    self.recovery_remaining = RECOVERY_CONSECUTIVE
                    self.counters['soft_confidence_dips'] += 1
                    self.invalidate('LOW_CONFIDENCE', keep_history=True)
                else:
                    self.invalidate('LOW_CONFIDENCE')
                return

            # Only high-confidence, fully validated boxes update the estimate.
            self.last_accepted_bbox_rx = now
            self.errors.append(normalized_error(cx))
            self.consecutive += 1
            self.counters['bbox_accepted'] += 1
            if self.consecutive < MIN_CONSECUTIVE:
                self.valid = False
                self.status = 'WARMING_UP'
                return
            if self.recovery_remaining > 0:
                self.recovery_remaining -= 1
                if self.recovery_remaining > 0:
                    self.valid = False
                    self.status = 'RECOVERING_CONFIDENCE'
                    return
                self.soft_dips = 0

            filtered_error = median(self.errors)
            direction = label_from_error(filtered_error)
            self.valid = True
            self.status = 'VALID'
            self.last_label = direction
            self.error_pub.publish(Float32(data=filtered_error))
            self.label_pub.publish(String(data=direction))
            rospy.loginfo_throttle(
                1.0, 'B1 v2 %s err=%+.3f center_x=%.1f confidence=%.3f',
                direction, filtered_error, cx, confidence)

    def timer_callback(self, _event):
        with self.lock:
            now = time.time()
            if self.last_visible_rx is None:
                self.invalidate('NO_VISIBILITY_DATA')
            elif now - self.last_visible_rx > VISIBLE_TIMEOUT:
                self.invalidate('STALE_VISIBILITY')
            elif not self.visible:
                if self.status != 'PERSON_NOT_VISIBLE':
                    self.invalidate('PERSON_NOT_VISIBLE')
            elif self.last_bbox_rx is None:
                self.invalidate('WAITING_FOR_BBOX')
            elif now - self.last_bbox_rx > BBOX_TIMEOUT:
                self.invalidate('STALE_BBOX')
            elif (self.last_accepted_bbox_rx is not None and
                  now - self.last_accepted_bbox_rx > BBOX_TIMEOUT):
                self.invalidate('STALE_ACCEPTED_BBOX')
            self.valid_pub.publish(Bool(data=self.valid))
            self.status_pub.publish(String(data=self.status))

    def diagnostics_callback(self, _event):
        with self.lock:
            fields = ['state=' + self.status, 'valid=' + str(self.valid)]
            fields += ['%s=%d' % (k, self.counters[k]) for k in sorted(self.counters)]
            self.diag_pub.publish(String(data=' | '.join(fields)))


if __name__ == '__main__':
    rospy.init_node('person_direction_estimator')
    PersonDirectionEstimator()
    rospy.spin()
