#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B3: camera-relative angular velocity proposals ONLY (ROS Melodic, Python 2.7).

Consumes the B1 image-plane direction estimate.  This node NEVER publishes
/cmd_vel or any actuator command and must not be used to move the Pioneer.
The PTU must remain fixed; image left/right is not yet a robot-frame bearing.
"""
from __future__ import print_function

import math
import time
from collections import deque

import rospy
from std_msgs.msg import Bool, Float32, String


class AngularVelocityDryRun(object):
    def __init__(self):
        # Experimental DRY-RUN parameters, not hardware-certified gains.
        self.kp = float(rospy.get_param('~kp', 0.50))
        self.max_omega = float(rospy.get_param('~max_omega', 0.20))
        self.enter_turn = float(rospy.get_param('~enter_turn', 0.10))
        self.exit_turn = float(rospy.get_param('~exit_turn', 0.06))
        self.error_timeout = float(rospy.get_param('~error_timeout', 0.60))
        self.valid_timeout = float(rospy.get_param('~valid_timeout', 0.60))
        self.required_samples = int(rospy.get_param('~required_samples', 3))
        self.median_window = int(rospy.get_param('~median_window', 5))
        self.max_error = float(rospy.get_param('~max_error', 1.0))

        if not (self.kp > 0.0 and self.max_omega > 0.0 and
                0.0 <= self.exit_turn < self.enter_turn < self.max_error and
                self.error_timeout > 0.0 and self.valid_timeout > 0.0 and
                self.required_samples >= 1 and self.median_window >= 1):
            raise ValueError('Invalid angular dry-run parameters')

        self.samples = deque(maxlen=self.median_window)
        self.consecutive = 0
        self.last_error_at = None
        self.last_valid_at = None
        self.direction_valid = False
        self.turn_state = 'CENTER'
        self.last_log_status = None

        self.omega_pub = rospy.Publisher(
            '/person/angular_velocity_dry_run', Float32, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/angular_controller_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/angular_controller_status', String, queue_size=1)

        rospy.Subscriber('/person/direction_valid', Bool,
                         self.valid_callback, queue_size=1)
        rospy.Subscriber('/person/direction_error', Float32,
                         self.error_callback, queue_size=1)
        rospy.Timer(rospy.Duration(0.10), self.tick)

        rospy.loginfo('B3 ANGULAR DRY RUN: NO /cmd_vel AND NO MOTOR COMMANDS')
        rospy.loginfo('kp=%.2f max_omega=%.2f enter=%.2f exit=%.2f',
                      self.kp, self.max_omega, self.enter_turn, self.exit_turn)
        rospy.logwarn('Camera-relative sign assumption only; PTU PAN MUST be fixed.')

    def reset(self):
        self.samples.clear()
        self.consecutive = 0
        self.turn_state = 'CENTER'

    def valid_callback(self, msg):
        self.last_valid_at = time.time()
        self.direction_valid = bool(msg.data)
        if not self.direction_valid:
            self.reset()

    def error_callback(self, msg):
        now = time.time()
        # Do not accept error messages unless a recent B1 validity flag exists.
        if (not self.direction_valid or self.last_valid_at is None or
                now - self.last_valid_at > self.valid_timeout):
            self.reset()
            return
        value = float(msg.data)
        if math.isnan(value) or math.isinf(value) or abs(value) > self.max_error:
            self.reset()
            return
        # Every accepted error callback represents one incoming B1 sample.
        # Arrival time is not the camera exposure timestamp.
        if self.last_error_at is not None and now - self.last_error_at > self.error_timeout:
            self.reset()
        self.last_error_at = now
        self.samples.append(value)
        self.consecutive += 1

    def median(self):
        items = sorted(self.samples)
        count = len(items)
        mid = count // 2
        if count % 2:
            return items[mid]
        return (items[mid - 1] + items[mid]) / 2.0

    def classify(self, error):
        """Hysteresis to avoid toggling at the CENTER boundary."""
        if self.turn_state == 'CENTER':
            if error > self.enter_turn:
                self.turn_state = 'RIGHT'
            elif error < -self.enter_turn:
                self.turn_state = 'LEFT'
        elif self.turn_state == 'RIGHT':
            if error < -self.enter_turn:
                self.turn_state = 'LEFT'
            elif error < self.exit_turn:
                self.turn_state = 'CENTER'
        elif self.turn_state == 'LEFT':
            if error > self.enter_turn:
                self.turn_state = 'RIGHT'
            elif error > -self.exit_turn:
                self.turn_state = 'CENTER'
        return self.turn_state

    def tick(self, event):
        now = time.time()
        omega = 0.0
        valid = False

        if self.last_valid_at is None:
            status = 'NO_DIRECTION_VALIDITY'
            self.reset()
        elif now - self.last_valid_at > self.valid_timeout:
            status = 'STALE_VALIDITY'
            self.reset()
        elif not self.direction_valid:
            status = 'DIRECTION_INVALID'
            self.reset()
        elif self.last_error_at is None:
            status = 'NO_DIRECTION_ERROR'
            self.reset()
        elif now - self.last_error_at > self.error_timeout:
            status = 'STALE_DIRECTION_ERROR'
            self.reset()
        elif self.consecutive < self.required_samples:
            status = 'WARMING_UP'
        else:
            filtered_error = self.median()
            direction = self.classify(filtered_error)
            valid = True
            if direction == 'CENTER':
                status = 'CENTER_STOP'
            else:
                # Standard ROS yaw convention: +z = counterclockwise (left).
                # In the upright camera image, e_x>0 = person on image right.
                # Therefore RIGHT proposal has negative omega.  This sign
                # is NOT verified against the Pioneer/PTU hardware axes.
                omega = -self.kp * filtered_error
                omega = max(-self.max_omega, min(self.max_omega, omega))
                status = 'TURN_RIGHT_PROPOSAL' if direction == 'RIGHT' else 'TURN_LEFT_PROPOSAL'

        # Always publish an explicit zero for invalid/center states.
        self.omega_pub.publish(Float32(data=omega))
        self.valid_pub.publish(Bool(data=valid))
        self.status_pub.publish(String(data=status))

        if status != self.last_log_status:
            rospy.loginfo('B3 status=%s', status)
            self.last_log_status = status
        if valid:
            rospy.loginfo_throttle(2.0, 'B3 proposal omega=%.3f rad/s | state=%s',
                                   omega, status)


if __name__ == '__main__':
    rospy.init_node('person_angular_velocity_dry_run')
    AngularVelocityDryRun()
    rospy.spin()
