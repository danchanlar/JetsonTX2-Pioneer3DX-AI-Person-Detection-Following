#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B8.10 Safety Gate for ROS Melodic (Python 2.7).

Read-only integration by design: publishes gated Twist to a NON-actuator topic.
It MUST NOT be remapped to /RosAria/cmd_vel or another motor command topic.

All missing, stale, invalid, nonfinite, unexpected or STOP-requested inputs
result in zero velocity. This node is NOT a certified safety controller.
"""
from __future__ import print_function

import math
import threading
import time
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

CMD_TOPIC = '/person/following_v1/cmd_vel_dry_run'
VALID_TOPIC = '/person/following_v1/valid'
STOP_TOPIC = '/person/sonar_stop/request'
OUT_TOPIC = '/person/following_v1/cmd_vel_safety_gated'
STATUS_TOPIC = '/person/following_v1/safety_gate/status'

# Conservative limits matching B8.5.5 supervisor; NOTE: supervisor also
# has a 1 s maximum motor-enabled time window, independently enforced.
MAX_LINEAR = 0.025
MAX_ANGULAR = 0.040
MAX_CMD_AGE = 0.30
MAX_VALID_AGE = 0.50
MAX_STOP_AGE = 0.60
RATE_HZ = 20.0


def finite(v):
    try:
        return not (math.isnan(float(v)) or math.isinf(float(v)))
    except (TypeError, ValueError, OverflowError):
        return False


def clamp(v, limit):
    return max(-limit, min(limit, float(v)))


class SafetyGate(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.values = {}
        self.pub = rospy.Publisher(OUT_TOPIC, Twist, queue_size=1)
        self.status_pub = rospy.Publisher(STATUS_TOPIC, String, queue_size=1)
        self.subscribers = [
            rospy.Subscriber(CMD_TOPIC, Twist, self.on_cmd, queue_size=1),
            rospy.Subscriber(VALID_TOPIC, Bool, self.on_valid, queue_size=1),
            rospy.Subscriber(STOP_TOPIC, Bool, self.on_stop, queue_size=1)
        ]
        self.last_reason = None
        rospy.on_shutdown(self.shutdown)

    def write(self, key, value):
        with self.lock:
            self.values[key] = (value, time.monotonic() if hasattr(time, 'monotonic') else time.time())

    def on_cmd(self, msg):
        vals = (msg.linear.x, msg.linear.y, msg.linear.z,
                msg.angular.x, msg.angular.y, msg.angular.z)
        self.write('cmd', vals)

    def on_valid(self, msg):
        self.write('valid', bool(msg.data))

    def on_stop(self, msg):
        self.write('stop', bool(msg.data))

    def decide(self):
        now = time.monotonic() if hasattr(time, 'monotonic') else time.time()
        with self.lock:
            d = dict(self.values)
        for name, age_limit in (('stop', MAX_STOP_AGE),
                                ('valid', MAX_VALID_AGE),
                                ('cmd', MAX_CMD_AGE)):
            if name not in d or now - d[name][1] > age_limit or now < d[name][1]:
                return (0., 0., 'BLOCK_%s_MISSING_OR_STALE' % name.upper())
        if d['stop'][0] is not False:
            return (0., 0., 'BLOCK_SONAR_STOP')
        if d['valid'][0] is not True:
            return (0., 0., 'BLOCK_PERSON_INVALID')
        vals = d['cmd'][0]
        if not all(finite(v) for v in vals):
            return (0., 0., 'BLOCK_NONFINITE_TWIST')
        if any(abs(v) > 1e-8 for v in (vals[1], vals[2], vals[3], vals[4])):
            return (0., 0., 'BLOCK_UNEXPECTED_TWIST_AXIS')
        v, w = vals[0], vals[5]
        if v < -1e-8:
            return (0., 0., 'BLOCK_REVERSE_MOTION')
        return (clamp(v, MAX_LINEAR), clamp(w, MAX_ANGULAR), 'GATED_DRY_RUN_ONLY')

    def send(self, v, w, reason):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.pub.publish(msg)
        self.status_pub.publish(String(data=reason))
        if reason != self.last_reason:
            rospy.loginfo('B8.10 %s gated v=%.3f w=%.3f', reason, v, w)
            self.last_reason = reason

    def run(self):
        rospy.logwarn('B8.10 READ-ONLY: publishing ONLY to %s; NEVER remap to actuator', OUT_TOPIC)
        rate = rospy.Rate(RATE_HZ)
        while not rospy.is_shutdown():
            v, w, reason = self.decide()
            self.send(v, w, reason)
            rate.sleep()

    def shutdown(self):
        try:
            self.send(0., 0., 'SHUTDOWN')
        except Exception:
            pass


def main():
    rospy.init_node('b8_10_person_following_safety_gate', anonymous=False)
    SafetyGate().run()


if __name__ == '__main__':
    main()
