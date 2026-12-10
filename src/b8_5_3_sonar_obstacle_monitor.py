#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B8.5.3: read-only sonar proximity diagnostics for ROS Melodic / Python 2.7.

Does NOT enable motors, publish Twist, or command /RosAria services.
The 'CLEAR' label is deliberately disabled: sonar point samples alone do not
prove full swept-path coverage. Output: OBSTACLE or UNKNOWN, plus reason.
"""
from __future__ import print_function
import argparse
import math
import threading
import time

import rospy
from sensor_msgs.msg import PointCloud
from std_msgs.msg import String, Float32


def finite_number(value):
    return not (math.isnan(value) or math.isinf(value))


def evaluate_points(points, indices, near_m, max_echo_m):
    """Returns one frame's diagnostics; radial ranges are relative to sonar frame origin."""
    usable = []
    close = []
    missing = 0
    max_range = 0
    for i in indices:
        if i >= len(points):
            missing += 1
            continue
        p = points[i]
        x = float(p.x)
        y = float(p.y)
        if not (finite_number(x) and finite_number(y)):
            missing += 1
            continue
        radius = math.hypot(x, y)
        if radius < 0.05:
            missing += 1
            continue
        if radius >= max_echo_m:
            max_range += 1
            continue
        usable.append((i, radius))
        if radius <= near_m:
            close.append((i, radius))
    minimum = min(usable, key=lambda item: item[1]) if usable else None
    nearest_close = min(close, key=lambda item: item[1]) if close else None
    return {'usable': usable, 'close': close, 'missing': missing,
            'max_range': max_range, 'minimum': minimum,
            'nearest_close': nearest_close}


class Monitor(object):
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.last_rx = None
        self.last_frame = None
        self.near_streak = 0
        self.prev_frame_near = False
        self.status_pub = rospy.Publisher('/person/sonar_monitor/status', String,
                                          queue_size=10, latch=True)
        self.detail_pub = rospy.Publisher('/person/sonar_monitor/detail', String,
                                          queue_size=10, latch=True)
        self.distance_pub = rospy.Publisher('/person/sonar_monitor/nearest_m', Float32,
                                            queue_size=10, latch=True)
        self.sub = rospy.Subscriber(args.topic, PointCloud, self.on_points,
                                    queue_size=1)

    def on_points(self, msg):
        with self.lock:
            # Never assume that index=front/rear unless confirmed on THIS robot.
            if self.args.sector == 'front':
                idx = range(0, 8)
            elif self.args.sector == 'rear':
                idx = range(8, 16)
            else:
                idx = range(0, 16)
            frame = evaluate_points(msg.points, idx, self.args.near,
                                    self.args.max_echo)
            is_near = bool(frame['close'])
            if is_near:
                self.near_streak = self.near_streak + 1 if self.prev_frame_near else 1
            else:
                self.near_streak = 0
            self.prev_frame_near = is_near
            frame['near_streak'] = self.near_streak
            frame['stamp'] = msg.header.stamp.to_sec()
            frame['points'] = len(msg.points)
            self.last_frame = frame
            self.last_rx = time.time()

    def publish(self, event):
        now = time.time()
        with self.lock:
            last_rx, frame = self.last_rx, self.last_frame
            if last_rx is None or frame is None:
                state, reason, nearest, count, duration = ('UNKNOWN', 'NO_MESSAGES',
                                                          float('nan'), 0, float('inf'))
                usable = 0
                max_count = 0
                missing = 0
                near_index = 'n/a'
            else:
                duration = max(0., now - last_rx)
                usable = len(frame['usable'])
                count = frame['points']
                max_count = frame['max_range']
                missing = frame['missing']
                nearest = frame['minimum'][1] if frame['minimum'] else float('nan')
                near_index = frame['nearest_close'][0] if frame['nearest_close'] else 'n/a'
                if duration > self.args.stale:
                    state, reason = 'UNKNOWN', 'STALE_TOPIC'
                    nearest = float('nan')
                elif count < 16:
                    state, reason = 'UNKNOWN', 'INSUFFICIENT_POINTS'
                elif frame['near_streak'] >= self.args.confirm_frames:
                    state, reason = 'OBSTACLE', 'NEAR_ECHO_CONFIRMED'
                elif frame['close']:
                    state, reason = 'UNKNOWN', 'NEAR_ECHO_PENDING_CONFIRMATION'
                elif usable == 0:
                    state, reason = 'UNKNOWN', 'NO_VALID_ECHO'
                else:
                    # No lidar, no verified acoustic coverage, no assertion of clear path.
                    state, reason = 'UNKNOWN', 'NO_NEAR_ECHO_NOT_PROOF_OF_CLEAR_PATH'

        detail = ('state={0} reason={1} sector={2} near_threshold={3:.2f}m '
                  'nearest_radial={4} near_index={5} usable={6} max_range={7} '
                  'missing={8} points={9} rx_age={10:.2f}s').format(
                  state, reason, self.args.sector, self.args.near,
                  ('%.3fm' % nearest) if finite_number(nearest) else 'n/a',
                  near_index, usable, max_count, missing, count, duration)
        self.status_pub.publish(String(data=state))
        self.detail_pub.publish(String(data=detail))
        self.distance_pub.publish(Float32(data=nearest))
        rospy.loginfo('B8.5.3 %s', detail)


def main():
    parser = argparse.ArgumentParser(description='Read-only sonar obstacle monitor')
    parser.add_argument('--topic', default='/RosAria/sonar')
    parser.add_argument('--sector', choices=('front', 'rear', 'all'), default='front',
                        help='Index assumption only; physically verify sonar layout')
    parser.add_argument('--near', type=float, default=0.80,
                        help='Diagnostic radial near-echo threshold in m')
    parser.add_argument('--max-echo', type=float, default=5.0,
                        help='Treat greater/equal ranges as possible max-range/no echo')
    parser.add_argument('--stale', type=float, default=0.50,
                        help='Maximum time since most recent message')
    parser.add_argument('--confirm-frames', type=int, default=2)
    parser.add_argument('--hz', type=float, default=2.0)
    args = parser.parse_args(rospy.myargv()[1:])
    if args.near <= 0.05 or args.max_echo <= args.near or args.stale <= 0 or args.hz <= 0 or args.confirm_frames < 1:
        parser.error('Invalid thresholds')

    rospy.init_node('b8_5_3_sonar_obstacle_monitor', anonymous=False)
    rospy.logwarn('B8.5.3 OBSERVE ONLY. Never commands motors. Sonar index layout UNVERIFIED.')
    rospy.logwarn('UNKNOWN does NOT mean safe; points near 5.14m treated as unconfirmed max range.')
    monitor = Monitor(args)
    timer = rospy.Timer(rospy.Duration(1.0 / args.hz), monitor.publish)
    rospy.spin()
    timer.shutdown()


if __name__ == '__main__':
    main()
