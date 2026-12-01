#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B5.5 v5: supervised, rotation-only visual person tracking (ROS Melodic/Python2).

DEFAULT = OBSERVE ONLY (never publishes to the robot /RosAria/cmd_vel).
Real motion requires --arm, an explicit interactive check, fixed/front-aligned
PTU, manually verified camera/robot sign, functional physical E-stop, and
an observer watching the mains power tether.

This is an experimental short-duration supervised test, NOT collision avoidance
and NOT a general autonomous person-following controller.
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

# Restrictive, hard-coded experimental caps (not configurable by ROS params).
MAX_OMEGA = 0.05                  # rad/s
MAX_TOTAL_YAW = 0.12             # rad from starting pose, either direction
MAX_TRANSLATION = 0.03           # m since arming
MAX_MOTION_SESSION = 8.0         # s maximum armed operating session
MAX_ODOM_AGE = 0.35              # s
MAX_VISION_AGE = 0.35            # s; ROS callback arrival, NOT camera capture age
# motors_state is latched/event-driven, not periodic. Do NOT impose a
# time-to-live on its last message; instead require a live ROS subscriber
# connection AND fresh odometry at every decision point.
PUBLISH_HZ = 10.0
STARTUP_WAIT = 5.0               # s
MIN_CONSECUTIVE_VALID = 3        # control cycles
POSITIONING_DELAY = 8.0           # seconds, before motor enable / session timer
PRE_ARM_STABLE_SECONDS = 1.5      # require continuously valid person before motor enable
PRE_ARM_MAX_WAIT = 5.0           # abort if valid tracking does not stabilize
MIN_VALID_TOPIC_UPDATES = 5      # fresh visible messages (not just repeated control snapshots)


class State(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.values = {}

    def set(self, key, value):
        with self.lock:
            self.values[key] = (value, time.time())

    def get(self):
        with self.lock:
            return dict(self.values)


def yaw(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def angle_delta(a, b):
    return math.atan2(math.sin(b-a), math.cos(b-a))


def valid_value(snapshot, key, now, max_age):
    if key not in snapshot:
        return None
    value, stamp = snapshot[key]
    if stamp > now or now - stamp > max_age:
        return None
    return value


def vision_proposal(snapshot, now):
    """Return (omega, reason). Fail closed on any invalid/missing input."""
    visible = valid_value(snapshot, 'visible', now, MAX_VISION_AGE)
    direction_valid = valid_value(snapshot, 'direction_valid', now, MAX_VISION_AGE)
    angular_valid = valid_value(snapshot, 'angular_valid', now, MAX_VISION_AGE)
    direction_status = valid_value(snapshot, 'direction_status', now, MAX_VISION_AGE)
    angular_status = valid_value(snapshot, 'angular_status', now, MAX_VISION_AGE)
    error = valid_value(snapshot, 'direction_error', now, MAX_VISION_AGE)
    proposed = valid_value(snapshot, 'omega', now, MAX_VISION_AGE)
    if visible is None:
        return 0.0, 'STALE_VISIBLE_TOPIC'
    if visible is False:
        return 0.0, 'PERSON_NOT_VISIBLE'
    if direction_valid is None or direction_status is None:
        return 0.0, 'STALE_DIRECTION_TOPIC'
    if angular_valid is None or angular_status is None:
        return 0.0, 'STALE_ANGULAR_TOPIC'
    if direction_valid is not True or direction_status != 'VALID':
        return 0.0, 'INVALID_DIRECTION'
    if angular_valid is not True:
        return 0.0, 'INVALID_ANGULAR_CONTROLLER'
    if angular_status not in ('CENTER_STOP', 'TURN_LEFT_PROPOSAL', 'TURN_RIGHT_PROPOSAL'):
        return 0.0, 'INVALID_ANGULAR_STATUS'
    if error is None or proposed is None:
        return 0.0, 'STALE_ERROR_OR_OMEGA'
    e = float(error)
    omega = float(proposed)
    if math.isnan(e) or math.isinf(e) or math.isnan(omega) or math.isinf(omega):
        return 0.0, 'NONFINITE_PROPOSAL'
    if abs(e) > 1.0 or abs(omega) > 0.21:
        return 0.0, 'PROPOSAL_OUT_OF_RANGE'
    if angular_status == 'CENTER_STOP':
        if abs(omega) > 0.001:
            return 0.0, 'CENTER_HAS_NONZERO_OMEGA'
        return 0.0, 'CENTER_STOP'
    # IMPORTANT: sign verified by operator in OBSERVE mode with PTU fixed.
    if angular_status == 'TURN_LEFT_PROPOSAL' and not (e < -0.06 and omega > 0.0):
        return 0.0, 'LEFT_SIGN_MISMATCH'
    if angular_status == 'TURN_RIGHT_PROPOSAL' and not (e > 0.06 and omega < 0.0):
        return 0.0, 'RIGHT_SIGN_MISMATCH'
    return max(-MAX_OMEGA, min(MAX_OMEGA, omega)), angular_status


def vision_diagnostics(snapshot, now):
    """String summarizing latest callback ages/values (arrival time only)."""
    keys = ('visible', 'direction_valid', 'direction_status', 'direction_error',
            'angular_valid', 'angular_status', 'omega')
    fields = []
    for key in keys:
        item = snapshot.get(key)
        if item is None:
            fields.append('%s=missing' % key)
            continue
        val, stamp = item
        if isinstance(val, float):
            vstr = '%.3f' % val
        else:
            vstr = str(val)
        fields.append('%s=%s(age=%.3fs)' % (key, vstr, max(0.0, now - stamp)))
    return ' | '.join(fields)


def other_velocity_publishers():
    """ROS master-level publisher check. Abort if introspection fails."""
    pubs, _, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    for topic, nodes in pubs:
        if topic == '/RosAria/cmd_vel':
            return [node for node in nodes if node != rospy.get_name()]
    return []


def base_measurement(snapshot, now, motor_sub):
    odom = valid_value(snapshot, 'odom', now, MAX_ODOM_AGE)
    # The motor state is published latched and only on a state change.
    # An old but still-connected sample is expected while motors are off.
    # If the publisher drops, we do not trust that sample anymore.
    motors = snapshot.get('motors', (None, None))[0] if motor_sub.get_num_connections() == 1 else None
    return odom, motors


def publish_zero(cmd):
    zero = Twist()
    for _ in range(10):
        try:
            cmd.publish(zero)
            time.sleep(0.05)
        except Exception:
            break


def run():
    parser = argparse.ArgumentParser(description='B5.5 bounded rotation-only visual tracking')
    parser.add_argument('--arm', action='store_true', help='Enable short physical supervised test')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    rospy.init_node('b5_5_rotation_only_person_tracking', anonymous=False)
    state = State()
    rospy.Subscriber('/person/visible', Bool, lambda m: state.set('visible', bool(m.data)), queue_size=1)
    rospy.Subscriber('/person/direction_valid', Bool, lambda m: state.set('direction_valid', bool(m.data)), queue_size=1)
    rospy.Subscriber('/person/direction_status', String, lambda m: state.set('direction_status', m.data), queue_size=1)
    rospy.Subscriber('/person/direction_error', Float32, lambda m: state.set('direction_error', m.data), queue_size=1)
    rospy.Subscriber('/person/angular_controller_valid', Bool, lambda m: state.set('angular_valid', bool(m.data)), queue_size=1)
    rospy.Subscriber('/person/angular_controller_status', String, lambda m: state.set('angular_status', m.data), queue_size=1)
    rospy.Subscriber('/person/angular_velocity_dry_run', Float32, lambda m: state.set('omega', m.data), queue_size=1)
    rospy.Subscriber('/RosAria/pose', Odometry, lambda m: state.set('odom', m), queue_size=1)
    motor_sub = rospy.Subscriber('/RosAria/motors_state', Bool, lambda m: state.set('motors', bool(m.data)), queue_size=1)
    rate = rospy.Rate(PUBLISH_HZ)

    if not args.arm:
        print('B5.5 V5 OBSERVE ONLY: no motor commands are published.')
        print('Keep PTU locked facing straight forward; position one person left / center / right.')
        print('Confirm: image LEFT -> +omega (CCW), RIGHT -> -omega (CW), CENTER -> zero.')
        print('Also visually verify that the camera is forward-aligned with the BASE, not merely PTU.')
        end = time.time() + 20.0
        last = 0.0
        while time.time() < end and not rospy.is_shutdown():
            now = time.time()
            snapshot = state.get()
            omega, status = vision_proposal(snapshot, now)
            if now - last > 0.5:
                print('OBSERVE %-28s suggested_omega=%+.3f rad/s' % (status, omega))
                if status not in ('CENTER_STOP', 'TURN_LEFT_PROPOSAL', 'TURN_RIGHT_PROPOSAL'):
                    print('OBSERVE DIAGNOSTICS: %s' % vision_diagnostics(snapshot, now))
                last = now
            rate.sleep()
        return 0

    cmd = rospy.Publisher('/RosAria/cmd_vel', Twist, queue_size=1)
    enable = rospy.ServiceProxy('/RosAria/enable_motors', Empty)
    disable = rospy.ServiceProxy('/RosAria/disable_motors', Empty)
    enable_requested = False
    try:
        rospy.wait_for_service('/RosAria/enable_motors', timeout=STARTUP_WAIT)
        rospy.wait_for_service('/RosAria/disable_motors', timeout=STARTUP_WAIT)
        deadline = time.time() + STARTUP_WAIT
        while time.time() < deadline and cmd.get_num_connections() == 0 and not rospy.is_shutdown():
            time.sleep(0.05)
        if cmd.get_num_connections() != 1:
            raise RuntimeError('Expected exactly one ROSAria cmd_vel subscriber')
        if other_velocity_publishers():
            raise RuntimeError('Other cmd_vel publishers: %r' % other_velocity_publishers())
        snapshot = state.get()
        now = time.time()
        odom, motors = base_measurement(snapshot, now, motor_sub)
        if odom is None or motors is not False:
            raise RuntimeError('Need fresh odometry and initially disabled motors (odom_fresh=%s motor_state=%s motor_topic_connected=%s)' % (odom is not None, motors, motor_sub.get_num_connections()))
        print('B5.5 ARM PREFLIGHT: physical E-stop verified, second person present,')
        print('tether managed, clear FULL rotational sweep, PTU fixed + aligned forward,')
        print('image orientation and left/right sign verified in --observe mode,')
        print('no other publishers to /RosAria/cmd_vel, no person near the base.')
        print('Rotation only: |omega|<=%.2f rad/s, |yaw|<=%.2f rad, runtime<=%.1f s.' %
              (MAX_OMEGA, MAX_TOTAL_YAW, MAX_MOTION_SESSION))
        answer = raw_input('Type exactly VERIFIED_AND_ARM, otherwise abort: ')
        if answer != 'VERIFIED_AND_ARM':
            print('Cancelled without enabling motors')
            return 1
        print('B5.5 POSITIONING: %d-second countdown; motors remain disabled.' % int(POSITIONING_DELAY))
        print('Place the person at the intended starting position; keep the PTU fixed.')
        for remaining in range(int(POSITIONING_DELAY), 0, -1):
            if rospy.is_shutdown():
                raise RuntimeError('ROS shutdown during positioning countdown')
            # Keep checking the base while waiting; no cmd_vel is sent here.
            odom_wait, motors_wait = base_measurement(state.get(), time.time(), motor_sub)
            if odom_wait is None or motors_wait is not False or cmd.get_num_connections() != 1:
                raise RuntimeError('Pre-arm base became invalid during positioning countdown')
            print('B5.5 starts in %d s...' % remaining)
            time.sleep(1.0)
        print('B5.5 POSITIONING complete; checking vision, odometry and motor state.')
        snapshot = state.get()
        now = time.time()
        odom, motors = base_measurement(snapshot, now, motor_sub)
        if odom is None or motors is not False or cmd.get_num_connections() != 1:
            raise RuntimeError('Pre-arm invalid: odom_fresh=%s motor_state=%s motor_topic_connected=%s cmd_subscribers=%s' % (odom is not None, motors, motor_sub.get_num_connections(), cmd.get_num_connections()))
        if other_velocity_publishers():
            raise RuntimeError('Another cmd_vel publisher is active')
        # Require a continuously valid person with actual new detection messages
        # before enabling the motors. This does not make old camera frames fresh:
        # ROS topics have no acquisition timestamps; do not remove this caveat.
        print('B5.5 V5: waiting for %.1fs of continuously valid vision (max %.1fs).' %
              (PRE_ARM_STABLE_SECONDS, PRE_ARM_MAX_WAIT))
        valid_start = None
        last_visible_stamp = None
        valid_updates = 0
        stable_deadline = time.time() + PRE_ARM_MAX_WAIT
        last_failure = 'NOT_READY'
        while time.time() < stable_deadline and not rospy.is_shutdown():
            now = time.time()
            snapshot = state.get()
            odom, motors = base_measurement(snapshot, now, motor_sub)
            if odom is None or motors is not False or cmd.get_num_connections() != 1:
                raise RuntimeError('Base invalid during stable-vision preflight')
            if other_velocity_publishers():
                raise RuntimeError('Another cmd_vel publisher is active during stable-vision preflight')
            _, vst = vision_proposal(snapshot, now)
            if vst not in ('CENTER_STOP', 'TURN_LEFT_PROPOSAL', 'TURN_RIGHT_PROPOSAL'):
                valid_start = None
                valid_updates = 0
                last_visible_stamp = None
                last_failure = vst
            else:
                if valid_start is None:
                    valid_start = now
                visible_stamp = snapshot.get('visible', (None, None))[1]
                if visible_stamp is not None and visible_stamp != last_visible_stamp:
                    valid_updates += 1
                    last_visible_stamp = visible_stamp
                if (now - valid_start >= PRE_ARM_STABLE_SECONDS and
                        valid_updates >= MIN_VALID_TOPIC_UPDATES):
                    break
            time.sleep(0.05)
        else:
            raise RuntimeError('Vision not stable before arm: last=%s; %s' %
                               (last_failure, vision_diagnostics(state.get(), time.time())))
        # Recheck once more directly before enabling the robot.
        snapshot = state.get()
        now = time.time()
        odom, motors = base_measurement(snapshot, now, motor_sub)
        _, vst = vision_proposal(snapshot, now)
        if odom is None or motors is not False or vst not in (
                'CENTER_STOP', 'TURN_LEFT_PROPOSAL', 'TURN_RIGHT_PROPOSAL'):
            raise RuntimeError('Final pre-enable check failed: %s' % vst)
        print('B5.5 V5: pre-arm vision stable; %d fresh visible updates.' % valid_updates)
        origin = odom
        initial_yaw = yaw(odom)
        enable_requested = True
        enable()
        deadline = time.time() + 2.0
        while time.time() < deadline and not rospy.is_shutdown():
            snapshot = state.get()
            odom, motors = base_measurement(snapshot, time.time(), motor_sub)
            if motors is True:
                break
            time.sleep(0.05)
        if motors is not True or odom is None:
            raise RuntimeError('Motors or odometry not confirmed after enable')
        start = time.time()
        good_samples = 0
        last_report = 0.0
        last_peer_check = 0.0
        reason = 'ROS shutdown'
        last_vision_status = None
        while not rospy.is_shutdown():
            now = time.time()
            snapshot = state.get()
            odom, motors = base_measurement(snapshot, now, motor_sub)
            if now - start >= MAX_MOTION_SESSION:
                reason = 'Session time limit'
                break
            if cmd.get_num_connections() != 1:
                reason = 'Lost cmd_vel subscriber'
                break
            if now - last_peer_check > 0.5:
                if other_velocity_publishers():
                    reason = 'Competing cmd_vel publisher detected'
                    break
                last_peer_check = now
            if odom is None or motors is not True:
                reason = 'Stale odometry or motor status'
                break
            p = odom.pose.pose.position
            p0 = origin.pose.pose.position
            translation = math.hypot(p.x-p0.x, p.y-p0.y)
            rotation = angle_delta(initial_yaw, yaw(odom))
            if translation >= MAX_TRANSLATION:
                reason = 'Unexpected translation limit'
                break
            if abs(rotation) >= MAX_TOTAL_YAW:
                reason = 'Hard odometry yaw limit'
                break
            proposed, status = vision_proposal(snapshot, now)
            if status in ('CENTER_STOP', 'TURN_LEFT_PROPOSAL', 'TURN_RIGHT_PROPOSAL'):
                good_samples = min(MIN_CONSECUTIVE_VALID, good_samples+1)
            else:
                good_samples = 0
                reason = status
                print('B5.5 V5 VISION LOSS: %s' % vision_diagnostics(snapshot, now))
                break  # fail closed: no automatic resume or stale-data coast
            omega = proposed if good_samples >= MIN_CONSECUTIVE_VALID else 0.0
            # No motion if too close to the hard angular boundary to be useful.
            if (rotation >= MAX_TOTAL_YAW - 0.02 and omega > 0.0) or (rotation <= -MAX_TOTAL_YAW + 0.02 and omega < 0.0):
                omega = 0.0
                status = 'YAW_SOFT_STOP'
            msg = Twist()  # ALL linear components are zero
            msg.angular.z = omega
            cmd.publish(msg)
            if now-last_report > 0.5:
                print('B5.5 %-22s omega=%+.3f yaw=%+.3f trans=%.3f elapsed=%.1f' %
                      (status, omega, rotation, translation, now-start))
                last_report = now
            rate.sleep()
        print('B5.5 STOP reason: %s' % reason)
        print('B5.5 V5: no automatic resume; re-arm requires new session.')
        return 0 if reason == 'Session time limit' else 1
    except (Exception, KeyboardInterrupt) as exc:
        print('B5.5 ABORT: %s' % exc)
        return 1
    finally:
        # Not a substitute for E-stop. Must remain under direct human supervision.
        publish_zero(cmd)
        if enable_requested:
            try:
                disable()
                deadline = time.time() + 2.0
                confirmed = False
                while time.time() < deadline:
                    if base_measurement(state.get(), time.time(), motor_sub)[1] is False:
                        confirmed = True
                        break
                    time.sleep(0.05)
                print('B5.5 motor disable confirmed: %s' % confirmed)
                if not confirmed:
                    print('WARNING: use physical E-stop; motor disable not confirmed.')
            except Exception as exc:
                print('WARNING: disable service failed: %s; USE PHYSICAL E-STOP.' % exc)


if __name__ == '__main__':
    sys.exit(run())
