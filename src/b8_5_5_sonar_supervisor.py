#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B8.5.5 sonar STOP integration into B8.4 independent process, Pioneer 3-DX.

Python 2.7 / ROS Melodic. NEVER enables motors or publishes nonzero Twist.
Observe mode: audit only. --protect: request disable_motors on violations.
--self-test: with motors already disabled, call disable_motors and check heartbeat.

IMPORTANT: This is NOT a hardware E-Stop or a safety-rated independent channel.
It depends on the ROS master, RosAria, USB link and OS scheduler. A failure of
these components can prevent the disable request. Motion without real obstacle
sensing and a verified physical stop remains unsafe.

Use as a SECOND process, not as sole protection. Do not start simultaneous
velocity command publishers. This script publishes NO /RosAria/cmd_vel messages.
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
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty

# Independent conservative ceilings; non-configurable at CLI.
MAX_CMD_LINEAR = 0.025  # m/s, tolerance over B8's 0.020 m/s ceiling
MAX_CMD_ANGULAR = 0.040 # rad/s, tolerance over B8's 0.030 rad/s ceiling
MAX_ODOM_LINEAR = 0.10  # m/s, diagnostics only; wheel odom velocity can be noisy
MAX_ODOM_ANGULAR = 0.18 # rad/s, diagnostics only
MAX_ODOM_AGE = 0.35
MAX_VISION_AGE = 0.35
MAX_SONAR_STOP_AGE = 0.60  # B8.5.4 publishes at 5 Hz. Never treat missing as permission.
MAX_CMD_AGE_WHILE_MOVING = 0.30
MAX_RUN_SEC = 1.0       # B8 pulse duration = 0.6 s; margin for scheduling
MAX_TRANSLATION = 0.030
MAX_YAW = 0.050
TICK_HZ = 30
DISABLE_VERIFY_SEC = 1.0

class Store(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.values = {}
        self.last_bad_vision = 0.0
        self.motors_false_since = None

    def put(self, key, value):
        t = time.time()
        with self.lock:
            self.values[key] = (value, t)
            if key in ('visible', 'direction_valid', 'distance_valid') and value is False:
                self.last_bad_vision = t
            if key == 'motors':
                if value is False and self.motors_false_since is None:
                    self.motors_false_since = t
                elif value is True:
                    self.motors_false_since = None

    def read(self):
        with self.lock:
            return dict(self.values), self.last_bad_vision

def last_report(data, key, now):
    """Last reported value and receive age; NOT hardware state verification."""
    item = data.get(key)
    if item is None:
        return None, None
    age = now-item[1]
    return item[0], (age if age >= 0 else None)

def current(data, key, now, max_age):
    val = data.get(key)
    if val is None or val[1] > now or now-val[1] > max_age:
        return None
    return val[0]

def heading(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def angle_delta(a,b):
    return math.atan2(math.sin(b-a), math.cos(b-a))

class Supervisor(object):
    def __init__(self, protect):
        self.protect = protect
        self.state = Store()
        self.tripped = False
        self.seen_enabled = False
        self.motion_start = None
        self.origin = None
        self.origin_yaw = None
        self.stop_requested = False
        self.stop_result = None
        self.disable = rospy.ServiceProxy('/RosAria/disable_motors', Empty)
        self.subscribers = []
        specs = [
            ('odom','/RosAria/pose',Odometry,lambda m:m),
            ('motors','/RosAria/motors_state',Bool,lambda m:bool(m.data)),
            ('command','/RosAria/cmd_vel',Twist,lambda m:m),
            ('visible','/person/visible',Bool,lambda m:bool(m.data)),
            ('direction_valid','/person/direction_valid',Bool,lambda m:bool(m.data)),
            ('direction_status','/person/direction_status',String,lambda m:str(m.data)),
            ('distance_valid','/person/distance_valid',Bool,lambda m:bool(m.data)),
            ('distance_status','/person/distance_status',String,lambda m:str(m.data)),
            ('sonar_stop','/person/sonar_stop/request',Bool,lambda m:bool(m.data)),
            ('sonar_detail','/person/sonar_stop/detail',String,lambda m:str(m.data)),
        ]
        for k, topic, typ, unpack in specs:
            self.subscribers.append(rospy.Subscriber(
                topic, typ, lambda msg, key=k, f=unpack:self.state.put(key,f(msg)),
                queue_size=1))
        rospy.on_shutdown(self.shutdown)

    def _request_disable(self):
        # Never publish a competing /cmd_vel stream; request a motor cut only.
        try:
            self.disable()
            self.stop_result = 'SERVICE_RETURNED'
        except Exception as exc:
            self.stop_result = 'SERVICE_FAILED: %s' % exc
        finally:
            self.stop_requested = True

    def trip(self, why):
        if self.tripped:
            return
        self.tripped = True
        print('B8.4 TRIP %s at %.6f' % (why, time.time()))
        if self.protect:
            t = threading.Thread(target=self._request_disable)
            t.daemon = True
            t.start()
        else:
            print('OBSERVE ONLY: would request /RosAria/disable_motors')

    def shutdown(self):
        if self.protect and self.seen_enabled and not self.tripped:
            self.trip('SUPERVISOR_SHUTDOWN')

    def check(self):
        now = time.time()
        d, bad_ts = self.state.read()
        motor_last, motor_age = last_report(d, 'motors', now)
        motor_fresh = motor_age is not None and motor_age <= 0.8
        odom = current(d,'odom',now,MAX_ODOM_AGE)
        # B8.5.5: The upstream sonar bridge NEVER grants movement permission.
        # An explicit STOP, absent message, or stale data is a STOP condition.
        # Only initiate a trip after seeing the motor enable state (or a previous
        # enable) to avoid shutting down a stationary observation experiment.
        sonar_stop = current(d, 'sonar_stop', now, MAX_SONAR_STOP_AGE)
        if self.seen_enabled or motor_last is True:
            if sonar_stop is True:
                self.trip('SONAR_STOP_REQUESTED'); return
            if sonar_stop is None:
                self.trip('SONAR_STOP_MISSING_OR_STALE'); return
            # False is not a clearance certificate: B8.5.4 *never* authorizes
            # motion, and a False result is an unexpected upstream state.
            self.trip('SONAR_STOP_UNEXPECTED_FALSE'); return

        if not motor_fresh:
            # Latched False is historical, never proof of current stop.
            # If enable was ever seen, stale data must cause a stop request.
            if self.seen_enabled or motor_last is True:
                self.trip('MOTOR_STATE_STALE')
            self.motion_start = None
            self.origin = None
            return
        if motor_last is not True:
            self.motion_start = None
            self.origin = None
            return
        self.seen_enabled = True
        if odom is None:
            self.trip('ODOMETRY_MISSING_OR_STALE'); return
        if self.motion_start is None:
            self.motion_start = now
            p = odom.pose.pose.position
            self.origin = (p.x,p.y)
            self.origin_yaw = heading(odom)
        if now-self.motion_start > MAX_RUN_SEC:
            self.trip('MOTOR_ENABLED_TOO_LONG_FOR_SINGLE_PULSE'); return
        p = odom.pose.pose.position
        dist = math.hypot(p.x-self.origin[0],p.y-self.origin[1])
        dyaw = abs(angle_delta(self.origin_yaw,heading(odom)))
        if dist > MAX_TRANSLATION or dyaw > MAX_YAW:
            self.trip('ODOMETRY_BOUND_EXCEEDED'); return
        if (abs(odom.twist.twist.linear.x) > MAX_ODOM_LINEAR or
                abs(odom.twist.twist.angular.z) > MAX_ODOM_ANGULAR):
            self.trip('ODOMETRY_SPEED_EXCEEDED'); return
        cmd = current(d,'command',now,MAX_CMD_AGE_WHILE_MOVING)
        if cmd is None:
            # After enable, the existing B8 pulse needs one control-loop tick
            # to publish its first command. No motion is authorized by us.
            if now-self.motion_start <= 0.12:
                return
            self.trip('CMD_VEL_MISSING_OR_STALE'); return
        components = (cmd.linear.x,cmd.linear.y,cmd.linear.z,
                      cmd.angular.x,cmd.angular.y,cmd.angular.z)
        if any(math.isnan(x) or math.isinf(x) for x in components):
            self.trip('NONFINITE_COMMAND'); return
        if (cmd.linear.x < -1e-5 or abs(cmd.linear.x) > MAX_CMD_LINEAR or
                abs(cmd.angular.z) > MAX_CMD_ANGULAR or
                any(abs(x) > 1e-5 for x in
                    (cmd.linear.y,cmd.linear.z,cmd.angular.x,cmd.angular.y))):
            self.trip('COMMAND_LIMIT_EXCEEDED'); return
        moving_command = abs(cmd.linear.x)>1e-4 or abs(cmd.angular.z)>1e-4
        if moving_command:
            for k, typ in [('visible',True),('direction_valid',True),
                           ('distance_valid',True),('direction_status','VALID'),
                           ('distance_status','VALID')]:
                if current(d,k,now,MAX_VISION_AGE) != typ:
                    self.trip('VISION_INVALID_%s' % k.upper()); return
            if bad_ts and d.get('command',(None,0))[1] <= bad_ts:
                self.trip('COMMAND_NOT_REFRESHED_AFTER_INVALID_VISION'); return

    def loop(self):
        print('B8.4 %s: independent ROS PROCESS, NOT hardware E-Stop.' %
              ('PROTECT' if self.protect else 'OBSERVE'))
        print('Never enables motors, never publishes /RosAria/cmd_vel.')
        print('MAX cmd=0.025 m/s, 0.040 rad/s; max motor-enabled window=1.0s;')
        print('max odom displacement 0.03m/yaw 0.05rad; missing/stale => TRIP.')
        print('B8.5.5 sonar STOP required; UNKNOWN != CLEAR; no movement authorization.')
        rate = rospy.Rate(TICK_HZ)
        last_print_time = 0
        while not rospy.is_shutdown():
            self.check()
            now = time.time()
            if now-last_print_time>1.0:
                d,_ = self.state.read()
                motor_last, motor_age = last_report(d, 'motors', now)
                motor_fresh = motor_age is not None and motor_age <= 0.8
                age_text = 'n/a' if motor_age is None else '%.2fs' % motor_age
                odom = current(d,'odom',now,MAX_ODOM_AGE)
                sonar_last, sonar_age = last_report(d, 'sonar_stop', now)
                sonar_fresh = sonar_age is not None and sonar_age <= MAX_SONAR_STOP_AGE
                sonar_age_text = 'n/a' if sonar_age is None else '%.2fs' % sonar_age
                print('B8.5.5 state motors_last_reported=%s '
                      'motor_report_age=%s motor_report_fresh=%s '
                      'odom_fresh=%s sonar_stop_last=%s sonar_stop_age=%s '
                      'sonar_stop_fresh=%s tripped=%s stop=%s' %
                      (motor_last, age_text, motor_fresh,
                       odom is not None, sonar_last, sonar_age_text,
                       sonar_fresh, self.tripped, self.stop_result))
                last_print_time = now
            if self.tripped:
                if self.protect and not self.stop_requested:
                    # Wait no longer than 1s for ROS service call; physical STOP
                    # must be used if ROS is unavailable. We cannot force cut.
                    deadline = time.time()+1.0
                    while not self.stop_requested and time.time()<deadline:
                        time.sleep(.02)
                d,_ = self.state.read()
                # Latched motors state is not independent hardware confirmation.
                print('B8.4 STOP service=%s; reported motors=%s; check physical stop.' %
                      (self.stop_result,d.get('motors',(None,None))[0]))
                return 2
            rate.sleep()
        return 0

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--protect',action='store_true',help='Requests ROSAria disable service upon trip; not a hardware E-Stop')
    p.add_argument('--self-test',action='store_true',help='Request disable with motors already disabled')
    args = p.parse_args(rospy.myargv(argv=sys.argv)[1:])
    rospy.init_node('b8_5_5_sonar_supervisor',anonymous=False,disable_signals=False)
    monitor = Supervisor(args.protect)
    if args.self_test:
        d,_ = monitor.state.read()
        deadline = time.time()+3.
        while time.time()<deadline:
            d,_ = monitor.state.read()
            if current(d,'motors',time.time(),0.8) is False:
                break
            time.sleep(.05)
        else:
            print('SELF-TEST REFUSED: motor state not freshly confirmed False')
            return 1
        try:
            rospy.wait_for_service('/RosAria/disable_motors',timeout=3.)
            monitor.disable()
            print('SELF-TEST: disable_motors service returned; ROS-layer test only.')
            time.sleep(.25)
            d,_ = monitor.state.read()
            print('SELF-TEST: motors_state=%s (latched; not physical proof)' %
                  (d.get('motors',(None,None))[0],))
            return 0
        except Exception as e:
            print('SELF-TEST FAIL: %s' % e)
            return 1
    return monitor.loop()

if __name__ == '__main__':
    try:
        sys.exit(main())
    except (KeyboardInterrupt,rospy.ROSInterruptException):
        pass
