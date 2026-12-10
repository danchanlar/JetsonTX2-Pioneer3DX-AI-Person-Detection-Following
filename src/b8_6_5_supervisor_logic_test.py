#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Offline B8.6.5 test of the B8.5.5 Supervisor.check() decision logic.

Python 2.7 / ROS Melodic. Imports ROS message classes but does NOT start a node,
subscribe, publish, call services, enable motors or issue commands.
Do not publish synthetic motor state to the live ROS graph.
"""
from __future__ import print_function
import imp
import os
import sys
import time

SOURCE = os.path.expanduser('~/person_detection/distance_estimation/b8_5_5_sonar_supervisor.py')
if len(sys.argv) > 1:
    SOURCE = os.path.expanduser(sys.argv[1])

class FakeStore(object):
    def __init__(self, data):
        self.data = data
    def read(self):
        return dict(self.data), 0.0


def check_case(module, name, motor, sonar, sonar_age, expect):
    now = time.time()
    data = {'motors': (motor, now)}
    if sonar is not None:
        data['sonar_stop'] = (sonar, now - sonar_age)
    # Construct without calling Supervisor.__init__: no ROS subscribers/services.
    sup = module.Supervisor.__new__(module.Supervisor)
    sup.protect = False
    sup.seen_enabled = False
    sup.tripped = False
    sup.motion_start = None
    sup.origin = None
    sup.origin_yaw = None
    sup.state = FakeStore(data)
    trips = []
    # Replace instance method: cannot call the actual trip()/disable service.
    sup.trip = lambda reason: trips.append(reason)
    sup.check()
    actual = trips[0] if trips else None
    ok = actual == expect
    print('%s %s: expected=%r actual=%r' % ('PASS' if ok else 'FAIL', name, expect, actual))
    return ok


def main():
    if not os.path.isfile(SOURCE):
        print('ERROR: source missing: %s' % SOURCE)
        return 2
    module = imp.load_source('b855_offline_under_test', SOURCE)
    tests = [
        ('motors_false_stop_true', False, True, 0.01, None),
        ('motors_true_stop_true', True, True, 0.01, 'SONAR_STOP_REQUESTED'),
        ('motors_true_sonar_missing', True, None, 0.0, 'SONAR_STOP_MISSING_OR_STALE'),
        ('motors_true_sonar_stale', True, True, 2.0, 'SONAR_STOP_MISSING_OR_STALE'),
        ('motors_true_stop_false', True, False, 0.01, 'SONAR_STOP_UNEXPECTED_FALSE'),
    ]
    print('B8.6.5 OFFLINE LOGIC TEST: no ROS node, no motor service, no Twist')
    print('Source: %s' % SOURCE)
    passed = sum(bool(check_case(module, *test)) for test in tests)
    print('RESULT: %d/%d passed' % (passed, len(tests)))
    return 0 if passed == len(tests) else 1

if __name__ == '__main__':
    sys.exit(main())
