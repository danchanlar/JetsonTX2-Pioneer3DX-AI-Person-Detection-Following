#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B8.6.6 - read-only STOP validation logger, Pioneer 3-DX / ROS Melodic.

DOES NOT publish Twist, call motor services or enable motors. A latched motor
state and near-zero odometry are only ROS observations, NOT proof of a physical
stop. A STOP that was already True on startup has no measurable onset time.
"""
from __future__ import print_function
import argparse
import csv
import math
import os
import sys
import threading
import time
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

TOPICS = {'stop': '/person/sonar_stop/request',
          'stop_detail': '/person/sonar_stop/detail',
          'motor': '/RosAria/motors_state',
          'odom': '/RosAria/pose'}


def clean(x):
    if x is None:
        return 'NA'
    return str(x)


def finite(value):
    try:
        return not (math.isnan(value) or math.isinf(value))
    except (TypeError, ValueError):
        return False


class Recorder(object):
    def __init__(self, path, hz, duration, freshness):
        self.path = path
        self.hz = hz
        self.duration = duration
        self.freshness = freshness
        self.lock = threading.RLock()
        self.values = {}
        self.first_stop_true = None
        self.stop_rising = []
        self.motor_false_events = []
        self.first_valid_odom = None
        self.samples = 0
        self.start = time.time()
        self.stop_initial_state = None
        self.stop_transition_count = 0
        self.subs = [
            rospy.Subscriber(TOPICS['stop'], Bool, self.on_stop, queue_size=10),
            rospy.Subscriber(TOPICS['stop_detail'], String,
                             lambda m: self.put('stop_detail', m.data), queue_size=10),
            rospy.Subscriber(TOPICS['motor'], Bool, self.on_motor, queue_size=10),
            rospy.Subscriber(TOPICS['odom'], Odometry, self.on_odom, queue_size=10)
        ]

    def put(self, key, value):
        now = time.time()
        with self.lock:
            self.values[key] = (value, now)

    def on_stop(self, msg):
        now = time.time()
        value = bool(msg.data)
        with self.lock:
            previous = self.values.get('stop', (None, None))[0]
            if self.stop_initial_state is None:
                self.stop_initial_state = value
            if value and self.first_stop_true is None:
                self.first_stop_true = now
            if previous is False and value is True:
                self.stop_rising.append(now)
                self.stop_transition_count += 1
                print('EVENT STOP_RISING at %.6f' % now)
            self.values['stop'] = (value, now)

    def on_motor(self, msg):
        now = time.time()
        value = bool(msg.data)
        with self.lock:
            prior = self.values.get('motor', (None, None))[0]
            if prior is True and value is False:
                self.motor_false_events.append(now)
                print('EVENT MOTOR_TRUE_TO_FALSE at %.6f (ROS only)' % now)
            self.values['motor'] = (value, now)

    def on_odom(self, msg):
        now = time.time()
        v = float(msg.twist.twist.linear.x)
        w = float(msg.twist.twist.angular.z)
        p = msg.pose.pose.position
        if not all(finite(z) for z in (v, w, p.x, p.y)):
            return
        with self.lock:
            if self.first_valid_odom is None:
                self.first_valid_odom = now
            self.values['odom'] = ((v, w, float(p.x), float(p.y)), now)

    def sample(self, now):
        with self.lock:
            d = dict(self.values)
            rise = self.stop_rising[-1] if self.stop_rising else None
            motor_false = self.motor_false_events[-1] if self.motor_false_events else None
        result = {}
        for key in ('stop', 'motor', 'odom', 'stop_detail'):
            entry = d.get(key)
            result[key] = entry[0] if entry else None
            result[key+'_age'] = max(0.0, now-entry[1]) if entry else None
        odom = result['odom']
        odom_fresh = (odom is not None and result['odom_age'] <= self.freshness)
        v, w, x, y = odom if odom is not None else (None, None, None, None)
        stop_fresh = (result['stop_age'] is not None and
                      result['stop_age'] <= self.freshness)
        return [round(now-self.start, 3), '%.6f' % now,
                clean(result['stop']), clean(result['stop_age']), stop_fresh,
                clean(result['motor']), clean(result['motor_age']),
                clean(v), clean(w), clean(x), clean(y),
                clean(result['odom_age']), odom_fresh,
                clean(result['stop_detail']),
                clean(now-rise if rise is not None else None),
                clean(now-motor_false if motor_false is not None else None)]

    def run(self):
        folder = os.path.dirname(os.path.abspath(self.path))
        if not os.path.isdir(folder):
            os.makedirs(folder)
        fields = ['elapsed_s', 'wall_time_s', 'sonar_stop', 'sonar_stop_receive_age_s',
                  'sonar_stop_fresh', 'motor_last_reported', 'motor_receive_age_s',
                  'odom_v_mps', 'odom_w_radps', 'odom_x_m', 'odom_y_m',
                  'odom_receive_age_s', 'odom_fresh', 'sonar_detail',
                  'seconds_since_observed_stop_rising',
                  'seconds_since_observed_motor_falling']
        rate = rospy.Rate(self.hz)
        print('B8.6.6 READ ONLY: no Twist, no motor service, no motor enable.')
        print('CSV: %s' % self.path)
        print('Stop freshness threshold: %.2fs; sample rate: %.1fHz' %
              (self.freshness, self.hz))
        last_report = 0
        with open(self.path, 'wb') as fp:
            writer = csv.writer(fp)
            writer.writerow(fields)
            while not rospy.is_shutdown():
                now = time.time()
                if now-self.start >= self.duration:
                    break
                row = self.sample(now)
                writer.writerow(row)
                self.samples += 1
                if now-last_report >= 1.0:
                    print('t=%.1fs sonar_stop=%s fresh=%s motors=%s motor_age=%s '
                          'odom_v=%s odom_w=%s odom_fresh=%s' %
                          (now-self.start, row[2], row[4], row[5], row[6],
                           row[7], row[8], row[12]))
                    fp.flush()
                    last_report = now
                try:
                    rate.sleep()
                except rospy.ROSInterruptException:
                    break
        print('B8.6.6 COMPLETE samples=%d' % self.samples)
        print('STOP first observed: %s' % clean(self.stop_initial_state))
        print('STOP False->True transitions observed: %d' % self.stop_transition_count)
        print('Motor True->False transitions observed: %d' % len(self.motor_false_events))
        if self.stop_initial_state is True:
            print('LIMITATION: STOP was already True; cannot measure STOP onset or latency.')
        if self.stop_transition_count == 0:
            print('LIMITATION: no STOP rising edge; stop-to-response latency is NOT measured.')
        print('LIMITATION: ROS motor false is latched status, not physical stop proof.')
        print('LIMITATION: near-zero odometry is not independent physical confirmation.')


def main():
    parser = argparse.ArgumentParser(description='Read-only sonar STOP and odometry CSV logger')
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--hz', type=float, default=20.0)
    parser.add_argument('--freshness', type=float, default=0.6)
    parser.add_argument('--output', default=os.path.expanduser(
        '~/person_detection/b8_6_6_results/b8_6_6_%s.csv' % time.strftime('%Y%m%d_%H%M%S')))
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if args.duration <= 0 or args.hz <= 0 or args.freshness <= 0:
        parser.error('duration, hz and freshness must be positive')
    rospy.init_node('b8_6_6_stop_validation_logger', anonymous=True)
    Recorder(args.output, args.hz, args.duration, args.freshness).run()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
