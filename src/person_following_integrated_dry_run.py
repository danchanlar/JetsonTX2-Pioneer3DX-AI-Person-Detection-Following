#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B4 - integrated person-following DRY RUN, ROS Melodic / Python 2.7.

Combines B2 and B3 monitoring proposals into a Twist published ONLY on
/person/cmd_vel_dry_run.  It NEVER publishes to /cmd_vel or actuators.

WARNING: The upstream Float32/Bool streams lack common frame IDs and sensor
capture timestamps. Receive-time checks are useful for this supervised
monitoring experiment but do NOT make the outputs safe for real robot motion.
The PTU must remain fixed; camera-relative direction is not robot-frame yaw.
"""
from __future__ import print_function

import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String


class IntegratedDryRun(object):
    def __init__(self):
        self.rate_hz = float(rospy.get_param('~rate_hz', 10.0))
        self.timeout_s = float(rospy.get_param('~timeout_s', 0.60))
        self.max_linear = float(rospy.get_param('~max_linear_mps', 0.10))
        self.max_angular = float(rospy.get_param('~max_angular_radps', 0.20))
        self.required_healthy_ticks = int(rospy.get_param('~required_healthy_ticks', 2))

        params = (self.rate_hz, self.timeout_s, self.max_linear, self.max_angular)
        if (any(math.isnan(x) or math.isinf(x) for x in params) or
                self.rate_hz <= 0.0 or self.timeout_s <= 0.0 or
                self.max_linear <= 0.0 or self.max_angular <= 0.0 or
                self.required_healthy_ticks < 1):
            raise ValueError('Invalid B4 dry-run parameters')

        self.lock = threading.Lock()
        self.channels = {
            'linear': {'value': None, 'value_at': None, 'valid': False,
                       'valid_at': None, 'invalid_at': None},
            'angular': {'value': None, 'value_at': None, 'valid': False,
                        'valid_at': None, 'invalid_at': None}
        }
        self.healthy_ticks = 0
        self.last_status = None

        self.twist_pub = rospy.Publisher(
            '/person/cmd_vel_dry_run', Twist, queue_size=1)
        self.valid_pub = rospy.Publisher(
            '/person/integrated_controller_valid', Bool, queue_size=1)
        self.status_pub = rospy.Publisher(
            '/person/integrated_controller_status', String, queue_size=1)

        rospy.Subscriber('/person/linear_velocity_dry_run', Float32,
                         self.linear_value_cb, queue_size=1)
        rospy.Subscriber('/person/linear_controller_valid', Bool,
                         self.linear_valid_cb, queue_size=1)
        rospy.Subscriber('/person/angular_velocity_dry_run', Float32,
                         self.angular_value_cb, queue_size=1)
        rospy.Subscriber('/person/angular_controller_valid', Bool,
                         self.angular_valid_cb, queue_size=1)

        rospy.on_shutdown(self.shutdown)
        rospy.logwarn('B4 INTEGRATED DRY RUN ONLY - NEVER publishes /cmd_vel')
        rospy.loginfo('B4 output=/person/cmd_vel_dry_run, %.1f Hz, timeout=%.2f s',
                      self.rate_hz, self.timeout_s)
        rospy.logwarn('No synchronized source timestamps or PTU compensation: NOT for actuation')

    def _value_cb(self, channel, msg):
        stamp = time.time()  # receive time, NOT camera capture time
        try:
            val = float(msg.data)
        except (ValueError, TypeError, OverflowError):
            return
        if math.isnan(val) or math.isinf(val):
            return
        with self.lock:
            entry = self.channels[channel]
            entry['value'] = val
            entry['value_at'] = stamp

    def _valid_cb(self, channel, msg):
        stamp = time.time()
        with self.lock:
            entry = self.channels[channel]
            entry['valid'] = bool(msg.data)
            entry['valid_at'] = stamp
            if not entry['valid']:
                # Reject measurements received before the most recent invalidation.
                entry['invalid_at'] = stamp
                entry['value'] = None
                entry['value_at'] = None

    def linear_value_cb(self, msg):
        self._value_cb('linear', msg)

    def angular_value_cb(self, msg):
        self._value_cb('angular', msg)

    def linear_valid_cb(self, msg):
        self._valid_cb('linear', msg)

    def angular_valid_cb(self, msg):
        self._valid_cb('angular', msg)

    def evaluate(self, now):
        """Return (v, omega, valid, reason); no ROS publishing here."""
        with self.lock:
            state = {k: dict(v) for k, v in self.channels.items()}

        for name in ('linear', 'angular'):
            entry = state[name]
            if entry['valid_at'] is None:
                return 0.0, 0.0, False, 'NO_%s_VALIDITY' % name.upper()
            if now - entry['valid_at'] > self.timeout_s:
                return 0.0, 0.0, False, 'STALE_%s_VALIDITY' % name.upper()
            if not entry['valid']:
                return 0.0, 0.0, False, '%s_INVALID' % name.upper()
            if entry['value_at'] is None or entry['value'] is None:
                return 0.0, 0.0, False, 'NO_%s_PROPOSAL' % name.upper()
            if (entry['invalid_at'] is not None and
                    entry['value_at'] <= entry['invalid_at']):
                return 0.0, 0.0, False, 'WAITING_FOR_NEW_%s' % name.upper()
            if now - entry['value_at'] > self.timeout_s:
                return 0.0, 0.0, False, 'STALE_%s_PROPOSAL' % name.upper()

        v = state['linear']['value']
        omega = state['angular']['value']
        # Never reinterpret bad proposals as acceptable by silently clipping.
        if v < -1e-6 or v > self.max_linear + 1e-6:
            return 0.0, 0.0, False, 'LINEAR_PROPOSAL_OUT_OF_BOUNDS'
        if abs(omega) > self.max_angular + 1e-6:
            return 0.0, 0.0, False, 'ANGULAR_PROPOSAL_OUT_OF_BOUNDS'
        return max(0.0, v), omega, True, 'READY'

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            v, omega, healthy, reason = self.evaluate(time.time())
            if healthy:
                self.healthy_ticks = min(self.healthy_ticks + 1,
                                         self.required_healthy_ticks)
            else:
                self.healthy_ticks = 0

            allow = healthy and self.healthy_ticks >= self.required_healthy_ticks
            if not allow:
                v = 0.0
                omega = 0.0
                if healthy:
                    reason = 'WARMING_UP'
            else:
                reason = 'INTEGRATED_VALID'

            cmd = Twist()  # other axes remain zero
            cmd.linear.x = v
            cmd.angular.z = omega
            self.twist_pub.publish(cmd)
            self.valid_pub.publish(Bool(data=allow))
            self.status_pub.publish(String(data=reason))

            if reason != self.last_status:
                rospy.loginfo('B4 status=%s | valid=%s | v=%.3f omega=%.3f',
                              reason, allow, v, omega)
                self.last_status = reason
            rate.sleep()

    def shutdown(self):
        # This is not a hardware safety stop; no actuator topic exists here.
        try:
            self.twist_pub.publish(Twist())
            self.valid_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data='SHUTDOWN'))
        except Exception:
            pass


if __name__ == '__main__':
    rospy.init_node('person_following_integrated_dry_run')
    IntegratedDryRun().run()
