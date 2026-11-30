#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B2 - supervised, monitoring-only linear velocity controller.

Pioneer 3-DX / Jetson TX2 / ROS Melodic (Python 2.7-compatible).
No publisher to /cmd_vel or any robot actuator topic.
Input : /person/distance_m (std_msgs/Float32)
        /person/distance_valid (std_msgs/Bool)
Output: /person/linear_velocity_dry_run (std_msgs/Float32)
        /person/linear_controller_status (std_msgs/String)
        /person/linear_controller_valid (std_msgs/Bool)

IMPORTANT: Original A4 messages are not frame-synchronized and contain no
source-image timestamp. This controller is for observation only. Do not
connect its output to robot motors or republish it to /cmd_vel.
"""
from __future__ import print_function

import math
import threading

import rospy
from std_msgs.msg import Bool, Float32, String


class LinearVelocityDryRun(object):
    def __init__(self):
        self.target_distance = float(rospy.get_param('~target_distance_m', 3.50))
        self.kp = float(rospy.get_param('~kp', 0.25))
        self.deadband = float(rospy.get_param('~deadband_m', 0.15))
        self.max_forward_speed = float(rospy.get_param('~max_forward_speed_mps', 0.10))
        self.min_monitor_distance = float(rospy.get_param('~min_monitor_distance_m', 2.8))
        self.max_monitor_distance = float(rospy.get_param('~max_monitor_distance_m', 4.2))
        self.data_timeout = float(rospy.get_param('~data_timeout_s', 0.60))
        self.rate_hz = float(rospy.get_param('~rate_hz', 10.0))

        if not (self.kp > 0 and self.max_forward_speed > 0 and
                self.deadband >= 0 and self.data_timeout > 0 and
                self.rate_hz > 0 and self.min_monitor_distance < self.max_monitor_distance):
            raise ValueError('Invalid controller parameters')

        self.lock = threading.Lock()
        self.distance = None
        self.distance_rx = None
        self.distance_valid = False
        self.valid_rx = None
        self.await_new_distance = True
        self.last_status = None

        self.speed_pub = rospy.Publisher(
            '/person/linear_velocity_dry_run', Float32, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/linear_controller_status', String, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/linear_controller_valid', Bool, queue_size=1)

        rospy.Subscriber('/person/distance_m', Float32,
                         self.distance_callback, queue_size=1)
        rospy.Subscriber('/person/distance_valid', Bool,
                         self.valid_callback, queue_size=1)

        rospy.on_shutdown(self.shutdown)
        rospy.logwarn('B2 DRY RUN ONLY: NO /cmd_vel PUBLISHER, NO MOTOR COMMANDS')
        rospy.loginfo('B2 target=%.2f m, Kp=%.3f, deadband=%.2f m, max forward=%.2f m/s',
                      self.target_distance, self.kp, self.deadband, self.max_forward_speed)
        rospy.logwarn('A4 data lack source timestamps/frame pairing; NOT safe for actuation')

    def distance_callback(self, msg):
        try:
            value = float(msg.data)
        except (ValueError, TypeError):
            return
        if math.isnan(value) or math.isinf(value):
            return
        with self.lock:
            self.distance = value
            self.distance_rx = rospy.get_time()
            self.await_new_distance = False

    def valid_callback(self, msg):
        with self.lock:
            self.distance_valid = bool(msg.data)
            self.valid_rx = rospy.get_time()
            if not self.distance_valid:
                # Require a fresh distance message after a validity dropout.
                self.distance = None
                self.distance_rx = None
                self.await_new_distance = True

    def evaluate(self, now):
        """Return (dry-run speed in m/s, valid flag, status)."""
        with self.lock:
            distance = self.distance
            distance_rx = self.distance_rx
            distance_valid = self.distance_valid
            valid_rx = self.valid_rx
            await_new_distance = self.await_new_distance

        if valid_rx is None or now - valid_rx > self.data_timeout:
            return 0.0, False, 'STALE_VALIDITY'
        if not distance_valid:
            return 0.0, False, 'DISTANCE_INVALID'
        if await_new_distance or distance is None or distance_rx is None:
            return 0.0, False, 'WAITING_FOR_NEW_DISTANCE'
        if now - distance_rx > self.data_timeout:
            return 0.0, False, 'STALE_DISTANCE'
        if not self.min_monitor_distance <= distance <= self.max_monitor_distance:
            return 0.0, False, 'OUTSIDE_MONITORING_RANGE'

        error = distance - self.target_distance
        if error < -self.deadband:
            # Never reverse in B2: person is too close (or measurement is biased).
            return 0.0, True, 'TOO_CLOSE_STOP'
        if abs(error) <= self.deadband:
            return 0.0, True, 'TARGET_DEADBAND_STOP'

        speed = min(self.kp * (error - self.deadband), self.max_forward_speed)
        speed = max(0.0, speed)
        return speed, True, 'FORWARD_PROPOSAL'

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = rospy.get_time()
            speed, valid, status = self.evaluate(now)
            self.speed_pub.publish(Float32(data=speed))
            self.valid_pub.publish(Bool(data=valid))
            self.status_pub.publish(String(data=status))
            if status != self.last_status:
                rospy.loginfo('B2 status=%s | proposed v=%.3f m/s | valid=%s',
                              status, speed, valid)
                self.last_status = status
            rate.sleep()

    def shutdown(self):
        # Publishing a final zero is for observability, NOT an actuator safety stop.
        try:
            self.speed_pub.publish(Float32(data=0.0))
            self.valid_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data='SHUTDOWN'))
        except Exception:
            pass


if __name__ == '__main__':
    rospy.init_node('person_linear_velocity_dry_run')
    LinearVelocityDryRun().run()
