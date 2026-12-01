#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Pioneer 3-DX: deliberately armed, odometry-limited supervised motion test.

Does not subscribe to person following topics. Runs once and exits.
Requires ROS Melodic/Python 2.7 and rosaria (nav_msgs/Odometry).
"""
from __future__ import print_function
import argparse
import math
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import Empty

ANGULAR_SPEED = 0.05      # rad/s, positive = counterclockwise (ROS convention)
GOAL_YAW = 0.10           # rad, approximately 5.73 deg
HARD_YAW = 0.13           # rad, odometry-based abort threshold
MAX_TRANSLATION = 0.04   # m, abort if base drifts unexpectedly
MAX_RUN_TIME = 4.0        # seconds since first velocity command
MAX_ODOM_AGE = 0.5        # seconds since latest odometry callback
PUBLISH_HZ = 10


class State(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.odom = None
        self.odom_time = None
        self.motors = None

    def on_odom(self, msg):
        with self.lock:
            self.odom = msg
            self.odom_time = time.time()

    def on_motors(self, msg):
        with self.lock:
            self.motors = bool(msg.data)

    def snapshot(self):
        with self.lock:
            return self.odom, self.odom_time, self.motors


def displacement(a, b):
    dx = b.pose.pose.position.x - a.pose.pose.position.x
    dy = b.pose.pose.position.y - a.pose.pose.position.y
    return math.hypot(dx, dy)


def yaw_from_odom(msg):
    q = msg.pose.pose.orientation
    # yaw around vertical z-axis, in radians
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def shortest_angle_delta(previous, current):
    return math.atan2(math.sin(current-previous), math.cos(current-previous))


def main():
    parser = argparse.ArgumentParser(description='B5.3 small, supervised Pioneer angular motion')
    parser.add_argument('--arm', action='store_true', help='Enable interactive arming procedure')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not args.arm:
        print('DRY BY DEFAULT. Re-run with --arm ONLY after verifying physical E-stop,')
        print('clear travel path, secure power tether, and a second observer.')
        return 2

    rospy.init_node('b5_3_angular_motion_test', anonymous=False, disable_signals=False)
    state = State()
    rospy.Subscriber('/RosAria/pose', Odometry, state.on_odom, queue_size=1)
    rospy.Subscriber('/RosAria/motors_state', Bool, state.on_motors, queue_size=1)
    cmd = rospy.Publisher('/RosAria/cmd_vel', Twist, queue_size=1)
    enable = rospy.ServiceProxy('/RosAria/enable_motors', Empty)
    disable = rospy.ServiceProxy('/RosAria/disable_motors', Empty)

    motors_were_enabled_by_this_script = False
    try:
        rospy.wait_for_service('/RosAria/disable_motors', timeout=3.0)
        rospy.wait_for_service('/RosAria/enable_motors', timeout=3.0)
        limit = time.time() + 4.0
        while time.time() < limit and not rospy.is_shutdown():
            odom, stamp, motors = state.snapshot()
            if odom is not None and stamp is not None and motors is not None:
                break
            rospy.sleep(0.05)
        odom, stamp, motors = state.snapshot()
        if odom is None or stamp is None or time.time()-stamp > MAX_ODOM_AGE:
            raise RuntimeError('No fresh /RosAria/pose odometry')
        if motors is None:
            raise RuntimeError('No /RosAria/motors_state message')
        if motors:
            raise RuntimeError('Motors already enabled: test requires initially disabled motors')
        # ROS master registration can precede the TCPROS publisher/subscriber handshake.
        connect_deadline = time.time() + 5.0
        while cmd.get_num_connections() == 0 and time.time() < connect_deadline and not rospy.is_shutdown():
            rospy.sleep(0.1)
        if cmd.get_num_connections() == 0:
            raise RuntimeError('No connected subscriber on /RosAria/cmd_vel after 5 s')
        print('B5.3: ROSAria cmd_vel subscriber connected.')

        print('PRE-FLIGHT: physical E-stop FUNCTION TESTED and reachable;')
        print('clear rotational sweep; no person nearby; tether slack and managed;')
        print('second observer present; robot stable; no other cmd_vel publishers.')
        print('Proposed counterclockwise rotation: speed=%.3f rad/s; target=%.3f rad.' % (ANGULAR_SPEED, GOAL_YAW))
        print('Runtime limit=%.1f s; hard yaw=%.3f rad; max translation=%.3f m.' % (MAX_RUN_TIME, HARD_YAW, MAX_TRANSLATION))
        answer = raw_input("Type exactly ARM to enable motors, or anything else to cancel: ")
        if answer != 'ARM':
            print('Cancelled without enabling motors')
            return 1

        # Recheck freshness immediately before arming.
        odom, stamp, motors = state.snapshot()
        if odom is None or stamp is None or time.time()-stamp > MAX_ODOM_AGE or motors is not False:
            raise RuntimeError('Pre-arm odometry or motor state changed')
        if cmd.get_num_connections() == 0:
            raise RuntimeError('cmd_vel subscriber disconnected before arming')

        enable()
        motors_were_enabled_by_this_script = True
        verify_until = time.time() + 2.0
        while time.time() < verify_until and not rospy.is_shutdown():
            odom, stamp, motors = state.snapshot()
            if motors:
                break
            rospy.sleep(0.05)
        if not motors:
            raise RuntimeError('Motors did not report enabled after enable service')
        if odom is None or time.time()-stamp > MAX_ODOM_AGE:
            raise RuntimeError('Odometry stale before motion')

        initial = odom
        rate = rospy.Rate(PUBLISH_HZ)
        begin = time.time()
        previous_yaw = yaw_from_odom(initial)
        accumulated_yaw = 0.0
        output = Twist()
        output.angular.z = ANGULAR_SPEED
        reason = 'ROS shutdown'
        while not rospy.is_shutdown():
            now = time.time()
            odom, stamp, motors = state.snapshot()
            if cmd.get_num_connections() == 0:
                reason = 'cmd_vel subscriber connection lost'
                break
            if not motors:
                reason = 'Motor state became disabled'
                break
            if odom is None or stamp is None or now-stamp > MAX_ODOM_AGE:
                reason = 'Odometry stale'
                break
            current_yaw = yaw_from_odom(odom)
            accumulated_yaw += shortest_angle_delta(previous_yaw, current_yaw)
            previous_yaw = current_yaw
            dist = displacement(initial, odom)
            if dist > MAX_TRANSLATION:
                reason = 'Unexpected translation threshold exceeded'
                break
            if abs(accumulated_yaw) >= HARD_YAW:
                reason = 'HARD yaw threshold exceeded'
                break
            if accumulated_yaw < -0.02:
                reason = 'Rotation opposite to expected direction'
                break
            if accumulated_yaw >= GOAL_YAW:
                reason = 'Target angular displacement reached'
                break
            if now-begin >= MAX_RUN_TIME:
                reason = 'Maximum run time reached'
                break
            cmd.publish(output)
            rospy.loginfo_throttle(0.5, 'B5.3 yaw %.4f rad (%.2f deg); translation %.4f m; time %.2f s', accumulated_yaw, math.degrees(accumulated_yaw), dist, now-begin)
            rate.sleep()
        print('B5.3 STOP reason: %s' % reason)
        odom, stamp, motors = state.snapshot()
        if odom is not None:
            print('Final observed odometry yaw: %.4f rad (%.2f deg)' % (accumulated_yaw, math.degrees(accumulated_yaw)))
            print('Final observed odometry translation: %.4f m' % displacement(initial, odom))
        return 0 if reason == 'Target angular displacement reached' else 1
    except (Exception, KeyboardInterrupt) as exc:
        print('B5.3 abort: %s' % exc)
        return 1
    finally:
        # Repeated zero proposals followed by disable: E-stop remains essential.
        stop = Twist()
        for _ in range(10):
            try:
                cmd.publish(stop)
                rospy.sleep(0.05)
            except Exception:
                break
        if motors_were_enabled_by_this_script:
            try:
                disable()
                print('Disable motors service called.')
                verify_until = time.time() + 2.0
                while time.time() < verify_until and not rospy.is_shutdown():
                    _, _, mot = state.snapshot()
                    if mot is False:
                        print('Motor state verified disabled (False).')
                        break
                    rospy.sleep(0.05)
                else:
                    print('WARNING: Motor state not confirmed disabled. USE PHYSICAL E-STOP.')
            except Exception as exc:
                print('WARNING: motor disable service failed: %s. USE PHYSICAL E-STOP.' % exc)


if __name__ == '__main__':
    sys.exit(main())
