#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B5.6 validated-input person-following proposal, ROS Melodic / Python 2.7.

OBSERVE ONLY: publishes ONLY /person/following_v1/*_dry_run and status topics.
Never send these commands to motors or remap to /RosAria/cmd_vel.
Inputs are independent, un-stamped ROS topics: this is not frame-synchronized
and does not establish collision-safe navigation or reliable person depth.
"""
from __future__ import print_function

import argparse
import math
import threading
import time
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String

TARGET_DISTANCE_M = 3.50
DISTANCE_DEADBAND_M = 0.15
MAX_APPROACH_DISTANCE_M = 4.00
MIN_DISTANCE_M = 3.00
MAX_LINEAR_MPS = 0.05
MAX_ANGULAR_RADPS = 0.05
KP_DISTANCE = 0.25
KP_DIRECTION = 0.50
DIRECTION_DEADBAND = 0.08
MAX_DATA_AGE_S = 0.35
REQUIRED_GOOD_TICKS = 5
CONTROL_HZ = 10.0


class Inputs(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.records = {}
        self.last_invalid = {'direction': None, 'distance': None}

    def write(self, key, value):
        now = time.time()
        with self.lock:
            self.records[key] = (value, now)
            if key == 'direction_valid' and not value:
                self.last_invalid['direction'] = now
                self.records.pop('direction_error', None)
            if key == 'distance_valid' and not value:
                self.last_invalid['distance'] = now
                self.records.pop('distance_m', None)
            if key == 'visible' and not value:
                self.last_invalid['direction'] = now
                self.last_invalid['distance'] = now
                self.records.pop('direction_error', None)
                self.records.pop('distance_m', None)

    def snapshot(self):
        with self.lock:
            return dict(self.records), dict(self.last_invalid)


def current(data, key, now):
    item = data.get(key)
    if item is None:
        return None
    value, when = item
    if when > now or now - when > MAX_DATA_AGE_S:
        return None
    return value


def finite(value):
    try:
        return not (math.isnan(float(value)) or math.isinf(float(value)))
    except (ValueError, TypeError, OverflowError):
        return False


def compute(data, last_invalid, now):
    """Returns linear, angular, validity, reason; only for non-motor topics."""
    if current(data, 'visible', now) is not True:
        return 0., 0., False, 'PERSON_NOT_VISIBLE_OR_STALE'

    # CRITICAL FIX: require explicit, fresh direction validity, not only status.
    if current(data, 'direction_valid', now) is not True:
        return 0., 0., False, 'DIRECTION_INVALID_OR_STALE'
    if current(data, 'direction_status', now) != 'VALID':
        return 0., 0., False, 'DIRECTION_STATUS_NOT_VALID'

    error_item = data.get('direction_error')
    error = current(data, 'direction_error', now)
    if error is None:
        return 0., 0., False, 'NO_FRESH_DIRECTION'
    if (last_invalid['direction'] is not None and
            error_item[1] <= last_invalid['direction']):
        return 0., 0., False, 'WAIT_FOR_NEW_DIRECTION'
    if not finite(error) or abs(float(error)) > 1.0:
        return 0., 0., False, 'INVALID_DIRECTION_ERROR'

    e = float(error)
    omega = (0.0 if abs(e) <= DIRECTION_DEADBAND else
             max(-MAX_ANGULAR_RADPS, min(MAX_ANGULAR_RADPS, -KP_DIRECTION * e)))

    # If depth is invalid, do not propose forward motion.
    distance_valid = current(data, 'distance_valid', now)
    distance_status = current(data, 'distance_status', now)
    distance_item = data.get('distance_m')
    distance = current(data, 'distance_m', now)
    distance_ok = (distance_valid is True and
                   distance_status in ('VALID', 'IN_RANGE', 'DISTANCE_VALID') and
                   distance_item is not None and distance is not None and
                   (last_invalid['distance'] is None or
                    distance_item[1] > last_invalid['distance']) and
                   finite(distance) and
                   MIN_DISTANCE_M <= float(distance) <= MAX_APPROACH_DISTANCE_M)
    if not distance_ok:
        return 0., omega, True, ('TURN_ONLY_DISTANCE_UNSAFE' if omega != 0.0
                                  else 'STOP_DISTANCE_UNSAFE')

    d = float(distance)
    v = (0.0 if d <= TARGET_DISTANCE_M + DISTANCE_DEADBAND_M else
         min(MAX_LINEAR_MPS, KP_DISTANCE * (d - TARGET_DISTANCE_M)))
    if abs(e) > 0.15:
        v = 0.0
    return v, omega, True, ('CENTERED' if omega == 0.0 and v == 0.0 else
                            'APPROACH_AND_TURN' if v > 0 and omega != 0 else
                            'APPROACH' if v > 0 else 'TURN_ONLY')


class Node(object):
    def __init__(self):
        self.inputs = Inputs()
        self.good_ticks = 0
        self.cmd_pub = rospy.Publisher('/person/following_v1/cmd_vel_dry_run',
                                       Twist, queue_size=1)
        self.valid_pub = rospy.Publisher('/person/following_v1/valid',
                                         Bool, queue_size=1)
        self.status_pub = rospy.Publisher('/person/following_v1/status',
                                          String, queue_size=1)
        topics = (
            ('visible', '/person/visible', Bool, lambda m: bool(m.data)),
            ('direction_valid', '/person/direction_valid', Bool, lambda m: bool(m.data)),
            ('direction_status', '/person/direction_status', String, lambda m: str(m.data)),
            ('direction_error', '/person/direction_error', Float32, lambda m: float(m.data)),
            ('distance_valid', '/person/distance_valid', Bool, lambda m: bool(m.data)),
            ('distance_status', '/person/distance_status', String, lambda m: str(m.data)),
            ('distance_m', '/person/distance_m', Float32, lambda m: float(m.data)),
        )
        self.subscribers = []
        for key, name, typ, unpack in topics:
            self.subscribers.append(rospy.Subscriber(
                name, typ, self.callback, callback_args=(key, unpack), queue_size=1))
        rospy.on_shutdown(self.shutdown)

    def callback(self, msg, arg):
        key, unpack = arg
        self.inputs.write(key, unpack(msg))

    def publish(self, v, w, valid, reason):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)
        self.valid_pub.publish(Bool(data=valid))
        self.status_pub.publish(String(data=reason))

    def run(self, seconds):
        print('B5.6 FIXED: 8 s countdown, OBSERVE ONLY, no motor commands')
        for n in range(8, 0, -1):
            if rospy.is_shutdown():
                return
            print('Starts observing in %d s...' % n)
            time.sleep(1)
        start = time.time()
        next_log = 0
        rate = rospy.Rate(CONTROL_HZ)
        while not rospy.is_shutdown() and time.time() - start < seconds:
            now = time.time()
            data, invalid_times = self.inputs.snapshot()
            v, w, valid, reason = compute(data, invalid_times, now)
            self.good_ticks = (min(REQUIRED_GOOD_TICKS, self.good_ticks + 1)
                               if valid else 0)
            if self.good_ticks < REQUIRED_GOOD_TICKS:
                v = w = 0.0
                if valid:
                    reason = 'REACQUIRING'
                valid = False
            self.publish(v, w, valid, reason)
            if now >= next_log:
                d = current(data, 'distance_m', now)
                e = current(data, 'direction_error', now)
                print('DRY_RUN status=%-34s v=%+.3f omega=%+.3f d=%s e=%s' %
                      (reason, v, w,
                       'n/a' if d is None else '%.2f' % d,
                       'n/a' if e is None else '%+.3f' % e))
                next_log = now + 0.5
            rate.sleep()
        self.publish(0., 0., False, 'SESSION_ENDED')

    def shutdown(self):
        try:
            self.publish(0., 0., False, 'SHUTDOWN')
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=45.0)
    args = parser.parse_args(rospy.myargv()[1:])
    if not finite(args.duration) or not 1 <= args.duration <= 180:
        parser.error('--duration must be from 1 to 180 seconds')
    rospy.init_node('b5_6_dynamic_person_following_dry_run')
    rospy.logwarn('OBSERVE ONLY: command output MUST NOT be sent to actuators')
    Node().run(args.duration)


if __name__ == '__main__':
    main()
