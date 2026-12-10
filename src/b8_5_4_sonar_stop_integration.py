#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B8.5.4: OBSERVE-ONLY integration of B8.5.3 sonar status into STOP requests.

Python 2.7 / ROS Melodic. This node is NOT connected to the B8.4 actuator,
never publishes a Twist, calls NO ROS services, and cannot enable/disable
motors. A 'STOP_REQUEST' is purely a diagnostic suggestion, not a brake.

Inputs: /person/sonar_monitor/status (std_msgs/String, latched in B8.5.3).
Outputs: /person/sonar_stop/request (std_msgs/Bool, True => STOP requested)
         /person/sonar_stop/state (std_msgs/String, STOP_REQUEST or UNKNOWN)
         /person/sonar_stop/detail (std_msgs/String)

Sonar monitor has NO 'CLEAR' state. Both OBSTACLE and UNKNOWN request STOP.
Loss of status heartbeat also requests STOP. Never infer clear path.
"""
from __future__ import print_function
import argparse
import threading
import time

import rospy
from std_msgs.msg import Bool, String


def decide(last_state, age, timeout):
    """Pure decision function. Never returns an authorization to move."""
    if last_state is None:
        return True, 'NO_SONAR_MONITOR_STATUS'
    if age is None or age < 0 or age > timeout:
        return True, 'SONAR_MONITOR_STATUS_STALE'
    if last_state == 'OBSTACLE':
        return True, 'OBSTACLE_DETECTED'
    if last_state == 'UNKNOWN':
        return True, 'SONAR_PATH_NOT_VERIFIED'
    return True, 'UNRECOGNIZED_STATUS_FAIL_CLOSED'


class StopBridge(object):
    def __init__(self, timeout, hz, status_topic):
        self.timeout = timeout
        self.hz = hz
        self.lock = threading.Lock()
        self.last_rx = None
        self.last_status = None
        self.seen_messages = 0
        self.request_pub = rospy.Publisher('/person/sonar_stop/request', Bool,
                                            queue_size=10, latch=True)
        self.state_pub = rospy.Publisher('/person/sonar_stop/state', String,
                                          queue_size=10, latch=True)
        self.detail_pub = rospy.Publisher('/person/sonar_stop/detail', String,
                                           queue_size=10, latch=True)
        self.sub = rospy.Subscriber(status_topic, String, self.on_status,
                                    queue_size=10)
        self.last_reason = None

    def on_status(self, msg):
        with self.lock:
            self.last_status = msg.data.strip().upper()
            self.last_rx = time.time()
            self.seen_messages += 1

    def tick(self, event):
        now = time.time()
        with self.lock:
            status = self.last_status
            last_rx = self.last_rx
            n = self.seen_messages
        age = None if last_rx is None else now - last_rx
        stop, reason = decide(status, age, self.timeout)
        label = 'STOP_REQUEST' if stop else 'UNKNOWN'
        self.request_pub.publish(Bool(data=stop))
        self.state_pub.publish(String(data=label))
        detail = ('state={0} reason={1} sonar_status={2} age={3} '
                  'received={4} mode=OBSERVE_ONLY no_actuation=true').format(
                     label, reason, status if status is not None else 'n/a',
                     ('%.2fs' % age) if age is not None else 'n/a', n)
        self.detail_pub.publish(String(data=detail))
        if reason != self.last_reason:
            rospy.logwarn('B8.5.4 %s', detail)
            self.last_reason = reason


def self_test():
    cases = [
        (None, None, 'NO_SONAR_MONITOR_STATUS'),
        ('OBSTACLE', 0.1, 'OBSTACLE_DETECTED'),
        ('UNKNOWN', 0.1, 'SONAR_PATH_NOT_VERIFIED'),
        ('OBSTACLE', 2.0, 'SONAR_MONITOR_STATUS_STALE'),
        ('CLEAR', 0.1, 'UNRECOGNIZED_STATUS_FAIL_CLOSED'),
    ]
    for status, age, expected in cases:
        stop, reason = decide(status, age, 1.25)
        if not stop or reason != expected:
            raise AssertionError((status, age, stop, reason, expected))
    print('B8.5.4 SELF-TEST PASSED: %d fail-closed cases' % len(cases))
    print('OBSERVE-ONLY: no motor services, no Twist publishing')


def main():
    parser = argparse.ArgumentParser(description='B8.5.4 observe-only sonar STOP bridge')
    parser.add_argument('--status-topic', default='/person/sonar_monitor/status')
    parser.add_argument('--timeout', type=float, default=1.25,
                        help='Max time since last status callback (B8.5.3 runs at 2Hz)')
    parser.add_argument('--hz', type=float, default=5.0)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.self_test:
        self_test()
        return
    if args.timeout <= 0 or args.hz <= 0:
        parser.error('timeout and hz must be positive')
    rospy.init_node('b8_5_4_sonar_stop_integration')
    rospy.logwarn('B8.5.4 OBSERVE ONLY: STOP requests are diagnostics, NOT motor stops.')
    rospy.logwarn('NO movement authorization: UNKNOWN and OBSTACLE both request STOP.')
    bridge = StopBridge(args.timeout, args.hz, args.status_topic)
    timer = rospy.Timer(rospy.Duration(1.0 / args.hz), bridge.tick)
    try:
        rospy.spin()
    finally:
        timer.shutdown()


if __name__ == '__main__':
    main()
