#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B8 supervised person-relative microstep, ROS Melodic/Python2.

Default observe-only. --arm authorizes ONE <=0.6s bounded base pulse and exits.
No obstacle sensing, no synchronized image/depth: NOT autonomous following.
A separate human must verify clearance and tested physical STOP before each pulse.
PTU fixed forward, power tether managed, person out of swept robot footprint.
Never run alongside another /RosAria/cmd_vel publisher.
"""
from __future__ import print_function
import argparse
import math
import sys
import threading
import time
import rospy
import rosgraph
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty

# Hardcoded upper limits; cannot be raised via command line.
MAX_LINEAR = 0.02       # meters/second
MAX_ANGULAR = 0.03      # radians/second
PULSE_SEC = 0.6
MAX_TRANSLATION = 0.020 # odom displacement from pulse origin
MAX_YAW = 0.035        # rad
MAX_ODOM_AGE = 0.3
MAX_TOPIC_AGE = 0.30   # callback receive-time, NOT camera capture time
MIN_STABLE_SEC = 1.0
MIN_FRESH_VISIBLE = 5
TARGET = 3.20
APPROACH_THRESHOLD = 3.30
FAR_CUTOFF = 3.50
NEAR_CUTOFF = 3.00
HZ = 20

class State(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.data = {}
        self.last_invalid = None

    def set(self, key, value):
        with self.lock:
            stamp = time.time()
            self.data[key] = (value, stamp)
            if (key in ('visible', 'direction_valid', 'distance_valid')
                    and value is False):
                self.last_invalid = stamp

    def snapshot(self):
        with self.lock:
            return dict(self.data), self.last_invalid

def fresh(d, key, now, max_age=MAX_TOPIC_AGE):
    pair = d.get(key)
    if pair is None or pair[1] > now or now - pair[1] > max_age:
        return None
    return pair[0]

def finite(v):
    try:
        return not (math.isnan(float(v)) or math.isinf(float(v)))
    except (TypeError, ValueError, OverflowError):
        return False

def proposal(d, invalid_time, now):
    # Fail closed on ANY missing, stale, invalid or internally inconsistent input.
    if fresh(d, 'visible', now) is not True:
        return 0., 0., 'PERSON_NOT_VISIBLE_OR_STALE'
    if fresh(d, 'direction_valid', now) is not True:
        return 0., 0., 'DIRECTION_INVALID_OR_STALE'
    if fresh(d, 'direction_status', now) != 'VALID':
        return 0., 0., 'DIRECTION_STATUS_INVALID'
    if fresh(d, 'distance_valid', now) is not True:
        return 0., 0., 'DISTANCE_INVALID_OR_STALE'
    if fresh(d, 'distance_status', now) != 'VALID':
        return 0., 0., 'DISTANCE_STATUS_INVALID'
    error = fresh(d, 'direction_error', now)
    distance = fresh(d, 'distance_m', now)
    if not finite(error) or not finite(distance):
        return 0., 0., 'MISSING_VALUES'
    if invalid_time is not None and (d['direction_error'][1] <= invalid_time or
                                      d['distance_m'][1] <= invalid_time):
        return 0., 0., 'WAIT_FOR_FRESH_VALUES_AFTER_INVALID'
    error, distance = float(error), float(distance)
    if abs(error) > 1.0 or not (NEAR_CUTOFF <= distance <= FAR_CUTOFF):
        return 0., 0., 'OUTSIDE_LIMITED_VALIDATED_RANGE'
    # With unknown depth error, operator must independently verify separation.
    omega = max(-MAX_ANGULAR, min(MAX_ANGULAR, -0.25 * error)) if abs(error) > 0.08 else 0.
    linear = 0.
    # Only small positive approach when target roughly centered.
    if distance > APPROACH_THRESHOLD and abs(error) <= 0.12:
        linear = min(MAX_LINEAR, 0.10 * (distance - TARGET))
    status = ('APPROACH_AND_TURN' if linear and omega else
              'APPROACH' if linear else 'TURN_ONLY' if omega else 'CENTER_STOP')
    return linear, omega, status

def yaw(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def diff_angle(a, b):
    return math.atan2(math.sin(b-a), math.cos(b-a))

def peers():
    try:
        master = rosgraph.Master(rospy.get_name())
        for name, nodes in master.getSystemState()[0]:
            if name == '/RosAria/cmd_vel':
                return [node for node in nodes if node != rospy.get_name()]
    except Exception:
        return ['ROS_MASTER_UNREACHABLE']
    return []

def zero(pub):
    for _ in range(10):
        try:
            pub.publish(Twist())
            time.sleep(0.05)
        except Exception:
            break

def run():
    p = argparse.ArgumentParser(description='ONE manually authorized tiny person-relative pulse')
    p.add_argument('--arm', action='store_true', help='Physical motion after explicit human authorization')
    args = p.parse_args(rospy.myargv(argv=sys.argv)[1:])
    rospy.init_node('b8_supervised_person_microstep', anonymous=False)
    s = State()
    subs = []
    specs = [
        ('visible','/person/visible',Bool,lambda m:bool(m.data)),
        ('direction_valid','/person/direction_valid',Bool,lambda m:bool(m.data)),
        ('direction_status','/person/direction_status',String,lambda m:str(m.data)),
        ('direction_error','/person/direction_error',Float32,lambda m:float(m.data)),
        ('distance_valid','/person/distance_valid',Bool,lambda m:bool(m.data)),
        ('distance_status','/person/distance_status',String,lambda m:str(m.data)),
        ('distance_m','/person/distance_m',Float32,lambda m:float(m.data)),
        ('odom','/RosAria/pose',Odometry,lambda m:m),
        ('motors','/RosAria/motors_state',Bool,lambda m:bool(m.data))]
    for key, name, typ, unpack in specs:
        subs.append(rospy.Subscriber(name, typ, lambda m, k=key, f=unpack: s.set(k,f(m)), queue_size=1))
    motors_sub = subs[-1]
    rate = rospy.Rate(HZ)
    if not args.arm:
        print('B8 OBSERVE ONLY: no publisher to /RosAria/cmd_vel; no motion.')
        end = time.time() + 20.
        last = 0.
        while not rospy.is_shutdown() and time.time() < end:
            now = time.time()
            d, invalid_time = s.snapshot()
            v, w, status = proposal(d, invalid_time, now)
            if now - last >= 0.5:
                print('OBSERVE %-35s v=%+.3f m/s w=%+.3f rad/s' % (status, v, w))
                last = now
            rate.sleep()
        return
    pub = rospy.Publisher('/RosAria/cmd_vel', Twist, queue_size=1)
    enable = rospy.ServiceProxy('/RosAria/enable_motors', Empty)
    disable = rospy.ServiceProxy('/RosAria/disable_motors', Empty)
    enabled_requested = False
    try:
        rospy.wait_for_service('/RosAria/enable_motors', timeout=5.)
        rospy.wait_for_service('/RosAria/disable_motors', timeout=5.)
        until = time.time() + 5.
        while pub.get_num_connections() != 1 and time.time() < until:
            time.sleep(.05)
        if pub.get_num_connections() != 1 or peers():
            raise RuntimeError('ROSAria subscriber missing or competing velocity publisher')
        d, _ = s.snapshot()
        now = time.time()
        if fresh(d, 'odom', now, MAX_ODOM_AGE) is None or (
                motors_sub.get_num_connections() != 1 or d.get('motors',(None,None))[0] is not False):
            raise RuntimeError('Requires fresh odometry and confirmed DISABLED motor state')
        print('HARD LIMIT: one pulse <=0.6s, v<=0.02m/s, |w|<=0.03rad/s; distance only 3.0-3.5m.')
        print('MOTORS button is NOT a proven Emergency Stop until tested with a separate observer.')
        print('Must verify STOP physically, clear swept area and path, cable slack, PTU fixed/aligned,')
        print('person outside collision footprint, and a second observer by power cut-off.')
        confirm = raw_input('Type exactly STOP_TESTED_CLEAR_PATH_TWO_PEOPLE to authorize ONE pulse: ')
        if confirm != 'STOP_TESTED_CLEAR_PATH_TWO_PEOPLE':
            print('Cancelled without motor enable')
            return
        print('Preflight: require 1s stable, 5 NEW visible callbacks (max wait 8s)...')
        deadline = time.time() + 8.0
        stable = None
        seen = set()
        last_reason = ''
        while time.time() < deadline and not rospy.is_shutdown():
            now = time.time()
            d, invalid_time = s.snapshot()
            v, w, status = proposal(d, invalid_time, now)
            odom = fresh(d, 'odom', now, MAX_ODOM_AGE)
            motor_ok = (motors_sub.get_num_connections() == 1 and d.get('motors',(None,None))[0] is False)
            if odom is None or not motor_ok or pub.get_num_connections() != 1 or peers():
                raise RuntimeError('Base invalid during preflight')
            if status in ('APPROACH', 'APPROACH_AND_TURN', 'TURN_ONLY'):
                if stable is None:
                    stable = now
                    seen = set()
                if 'visible' in d:
                    seen.add(d['visible'][1])
                if now-stable >= MIN_STABLE_SEC and len(seen) >= MIN_FRESH_VISIBLE:
                    break
            else:
                stable = None
                seen = set()
                last_reason = status
            time.sleep(.05)
        else:
            raise RuntimeError('No stable actionable proposal, last=%s' % last_reason)
        # Preflight remains separate from physical clearance assessment by humans.
        d, invalid_time = s.snapshot()
        start_odom = fresh(d, 'odom', time.time(), MAX_ODOM_AGE)
        if start_odom is None or proposal(d, invalid_time, time.time())[2] not in (
                'APPROACH', 'APPROACH_AND_TURN','TURN_ONLY'):
            raise RuntimeError('Pre-enable final check failed')
        origin = start_odom.pose.pose.position
        initial_yaw = yaw(start_odom)
        enabled_requested = True
        enable()
        until = time.time() + 1.5
        while time.time() < until:
            d, _ = s.snapshot()
            if motors_sub.get_num_connections() == 1 and d.get('motors',(None,None))[0] is True:
                break
            time.sleep(.03)
        else:
            raise RuntimeError('Motor enable not positively confirmed')
        start = time.time()
        last_check = start
        count = 0
        reason = 'PULSE_TIME_LIMIT'
        while not rospy.is_shutdown() and time.time()-start < PULSE_SEC:
            now = time.time()
            d, invalid_time = s.snapshot()
            odom = fresh(d, 'odom', now, MAX_ODOM_AGE)
            if odom is None or motors_sub.get_num_connections() != 1 or d.get('motors',(None,None))[0] is not True:
                reason = 'ODOM_OR_MOTORS_INVALID'; break
            p0 = odom.pose.pose.position
            delta = math.hypot(p0.x-origin.x,p0.y-origin.y)
            dyaw = abs(diff_angle(initial_yaw,yaw(odom)))
            if delta >= MAX_TRANSLATION or dyaw >= MAX_YAW:
                reason = 'ODOM_HARD_LIMIT'; break
            if pub.get_num_connections() != 1 or (now-last_check>0.15 and peers()):
                reason = 'ROS_PEER_CHANGED'; break
            last_check = now
            v, w, status = proposal(d, invalid_time, now)
            if status not in ('APPROACH','APPROACH_AND_TURN','TURN_ONLY'):
                reason = status; break  # permanently abort on loss; no auto resume
            cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
            pub.publish(cmd)
            count += 1
            rate.sleep()
        print('B8 STOP reason=%s cycles=%d (motor disable requested in finally)' % (reason,count))
    finally:
        if enabled_requested:
            zero(pub)
            try:
                disable()
                print('B8 motor-disable service called; verify /RosAria/motors_state is False.')
            except Exception as e:
                print('CRITICAL: disable service failed: %s. Use physical STOP NOW.' % e)
        else:
            print('B8 motors not enabled by this script')

if __name__ == '__main__':
    try:
        run()
    except (Exception, KeyboardInterrupt) as e:
        print('B8 ABORT: %s' % e)
        sys.exit(1)
