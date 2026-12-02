#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B5.8 controlled integrated following evaluation, OBSERVE ONLY.

Python 2.7 / ROS Melodic. Never publishes any ROS message, motor service,
Twist command or robot actuator request. B5.6 is a *separate* dry-run process.

This is receive-time sampling, NOT synchronized frames: all ROS topics are
unheadered. Every interpretation of a multi-topic snapshot is indicative.

Usage:
  python b5_8_controlled_following_validation.py
  python b5_8_controlled_following_validation.py --phase-seconds 15
"""
from __future__ import print_function

import argparse
import collections
import csv
import datetime
import math
import os
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String

TOPICS = (
    ('visible', '/person/visible', Bool, 'bool'),
    ('direction_valid', '/person/direction_valid', Bool, 'bool'),
    ('direction_status', '/person/direction_status', String, 'str'),
    ('direction_error', '/person/direction_error', Float32, 'float'),
    ('distance_valid', '/person/distance_valid', Bool, 'bool'),
    ('distance_status', '/person/distance_status', String, 'str'),
    ('distance_m', '/person/distance_m', Float32, 'float'),
    ('linear_status', '/person/linear_controller_status', String, 'str'),
    ('linear_proposal', '/person/linear_velocity_dry_run', Float32, 'float'),
    ('following_status', '/person/following_v1/status', String, 'str'),
    ('following_valid', '/person/following_v1/valid', Bool, 'bool'),
    ('following_cmd', '/person/following_v1/cmd_vel_dry_run', Twist, 'twist'),
)

# B5.6 settings copied for auditing only, not for modifying the controller.
TARGET_M = 3.50
DEADBAND_M = 0.15
MAX_APPROACH_M = 4.00
MIN_DISTANCE_M = 3.00
ALIGNMENT_ERROR_LIMIT = 0.15
FRESH_S = 0.35

# Physically perform each action, keeping the Pioneer stationary.
PHASES = (
    ('CENTER_NEAR', 'Stand centered, at roughly 3.5 m indicated distance.'),
    ('LEFT', 'Move to camera LEFT. Keep full body in image.'),
    ('RIGHT', 'Move to camera RIGHT. Keep full body in image.'),
    ('FAR_CENTER', 'Stand centered at a MEASURED safe distance in 3.65-4.0 m estimator range; never approach a hazard.'),
    ('LOST', 'Step OUT of image, remain clear of robot.'),
    ('REACQUIRE', 'Return to camera center, at a safe distance.'),
)

BASE_COLS = [
    'phase', 'phase_elapsed_s', 'elapsed_s', 'wall_iso',
    'status_cmd_skew_ms', 'direction_distance_skew_ms',
    'all_core_fresh', 'following_fresh', 'direction_coherent',
    'distance_coherent', 'forward_opportunity',
    'linear_forward', 'integrated_forward', 'integrated_turn',
    'conflict_forward_no_valid', 'conflict_turn_no_direction', 'note',
]
COLUMNS = list(BASE_COLS)
for name, _topic, _typ, shape in TOPICS:
    if shape == 'twist':
        COLUMNS += ['following_v', 'following_w', name + '_age_s', name + '_seq']
    else:
        COLUMNS += [name, name + '_age_s', name + '_seq']


def now_monotonic():
    return time.monotonic() if hasattr(time, 'monotonic') else time.time()


def finite(v):
    try:
        return not (math.isnan(float(v)) or math.isinf(float(v)))
    except (ValueError, TypeError, OverflowError):
        return False


def yes(v):
    return 'True' if v else 'False'


def fmt(v):
    if v is None:
        return ''
    if isinstance(v, bool):
        return yes(v)
    if isinstance(v, float):
        return '%.6f' % v
    return str(v)


class Receiver(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.values = {}
        self.seq = collections.defaultdict(int)
        self.subscribers = []
        for name, topic, msg_type, shape in TOPICS:
            self.subscribers.append(rospy.Subscriber(
                topic, msg_type, self.receive, callback_args=(name, shape),
                queue_size=1))

    def receive(self, msg, extra):
        name, shape = extra
        if shape == 'twist':
            v = (float(msg.linear.x), float(msg.angular.z))
        elif shape == 'bool':
            v = bool(msg.data)
        elif shape == 'float':
            v = float(msg.data)
        else:
            v = str(msg.data)
        with self.lock:
            self.seq[name] += 1
            self.values[name] = (v, now_monotonic(), self.seq[name])

    def snapshot(self):
        with self.lock:
            return dict(self.values)


def value(data, name):
    r = data.get(name)
    return r[0] if r else None


def age(data, name, clock):
    r = data.get(name)
    return max(0.0, clock - r[1]) if r else None


def fresh(data, name, clock, max_age):
    a = age(data, name, clock)
    return a is not None and a <= max_age


def sample(data, clock, start, phase, phase_start, max_age):
    row = dict((x, '') for x in COLUMNS)
    row['phase'] = phase
    row['phase_elapsed_s'] = '%.3f' % (clock - phase_start)
    row['elapsed_s'] = '%.3f' % (clock - start)
    row['wall_iso'] = datetime.datetime.now().isoformat()
    row['note'] = 'UNSTAMPED_ASYNC_TOPICS_RECEIVE_TIME_ONLY'
    for name, _topic, _typ, shape in TOPICS:
        rec = data.get(name)
        if rec is None:
            continue
        if shape == 'twist':
            row['following_v'] = fmt(rec[0][0])
            row['following_w'] = fmt(rec[0][1])
        else:
            row[name] = fmt(rec[0])
        row[name + '_age_s'] = fmt(age(data, name, clock))
        row[name + '_seq'] = str(rec[2])

    direction_fields = ('visible', 'direction_valid', 'direction_status', 'direction_error')
    distance_fields = ('distance_valid', 'distance_status', 'distance_m')
    following_fields = ('following_valid', 'following_status', 'following_cmd')
    direction_fresh = all(fresh(data, k, clock, max_age) for k in direction_fields)
    distance_fresh = all(fresh(data, k, clock, max_age) for k in distance_fields)
    following_fresh = all(fresh(data, k, clock, max_age) for k in following_fields)
    e, d = value(data, 'direction_error'), value(data, 'distance_m')
    direction_ok = (direction_fresh and value(data, 'visible') is True and
                    value(data, 'direction_valid') is True and
                    value(data, 'direction_status') == 'VALID' and
                    finite(e) and abs(float(e)) <= 1.0)
    distance_ok = (distance_fresh and value(data, 'distance_valid') is True and
                   value(data, 'distance_status') in ('VALID', 'IN_RANGE', 'DISTANCE_VALID') and
                   finite(d) and MIN_DISTANCE_M <= float(d) <= MAX_APPROACH_M)
    opportunity = (direction_ok and distance_ok and
                   abs(float(e)) <= ALIGNMENT_ERROR_LIMIT and
                   float(d) > TARGET_M + DEADBAND_M)
    linear_ready = (fresh(data, 'linear_proposal', clock, max_age) and
                    fresh(data, 'linear_status', clock, max_age) and
                    finite(value(data, 'linear_proposal')) and
                    value(data, 'linear_status') == 'FORWARD_PROPOSAL' and
                    float(value(data, 'linear_proposal')) > 0.0001)
    cmd = value(data, 'following_cmd')
    v = cmd[0] if cmd else None
    w = cmd[1] if cmd else None
    forward = (following_fresh and finite(v) and v > 0.0001 and
               value(data, 'following_status') in ('APPROACH', 'APPROACH_AND_TURN'))
    turn = (following_fresh and finite(w) and abs(w) > 0.0001)
    row['all_core_fresh'] = yes(direction_fresh and distance_fresh)
    row['following_fresh'] = yes(following_fresh)
    row['direction_coherent'] = yes(direction_ok)
    row['distance_coherent'] = yes(distance_ok)
    row['forward_opportunity'] = yes(opportunity)
    row['linear_forward'] = yes(linear_ready)
    row['integrated_forward'] = yes(forward)
    row['integrated_turn'] = yes(turn)
    row['conflict_forward_no_valid'] = yes(bool(forward and not (direction_ok and distance_ok)))
    row['conflict_turn_no_direction'] = yes(bool(turn and not direction_ok))
    if fresh(data, 'following_status', clock, max_age) and fresh(data, 'following_cmd', clock, max_age):
        row['status_cmd_skew_ms'] = fmt(abs(data['following_status'][1] - data['following_cmd'][1]) * 1000.)
    if fresh(data, 'direction_error', clock, max_age) and fresh(data, 'distance_m', clock, max_age):
        row['direction_distance_skew_ms'] = fmt(abs(data['direction_error'][1] - data['distance_m'][1]) * 1000.)
    return row


def summary(rows, path, max_age):
    out = [
        'B5.8 CONTROLLED FOLLOWING VALIDATION - OBSERVE ONLY',
        'CSV: %s' % path,
        'Samples: %d | maximum callback receive age %.2f s' % (len(rows), max_age),
        'NO motor commands published. No physical following validation.',
        'All input topics lack common camera frame stamps; snapshot comparisons are INDICATIVE.',
        'Reported distance is NOT physically calibrated or safety-rated.',
        '', 'PER-PHASE SUMMARY:',
    ]
    for phase, _desc in PHASES:
        chunk = [r for r in rows if r['phase'] == phase]
        if not chunk:
            out.append('%s: NO DATA' % phase)
            continue
        counts = collections.Counter(r['following_status'] for r in chunk if r['following_fresh'] == 'True')
        out.append('%s: n=%d direction_ok=%d distance_ok=%d opportunity=%d linear_proposal=%d integrated_forward=%d integrated_turn=%d fresh_following=%d' % (
            phase, len(chunk), sum(r['direction_coherent'] == 'True' for r in chunk),
            sum(r['distance_coherent'] == 'True' for r in chunk),
            sum(r['forward_opportunity'] == 'True' for r in chunk),
            sum(r['linear_forward'] == 'True' for r in chunk),
            sum(r['integrated_forward'] == 'True' for r in chunk),
            sum(r['integrated_turn'] == 'True' for r in chunk),
            sum(r['following_fresh'] == 'True' for r in chunk)))
        out.append('  status: ' + (', '.join('%s=%d' % x for x in sorted(counts.items())) or 'NO FRESH STATUS'))
    opportunities = [r for r in rows if r['forward_opportunity'] == 'True']
    out += [
        '', 'INTEGRATION AUDIT:',
        'Forward opportunities in receive-time snapshots: %d' % len(opportunities),
        'Linear proposal while opportunity: %d' % sum(r['linear_forward'] == 'True' for r in opportunities),
        'Integrated forward while opportunity: %d' % sum(r['integrated_forward'] == 'True' for r in opportunities),
        'Integrated forward in all phases: %d' % sum(r['integrated_forward'] == 'True' for r in rows),
        'Forward output / invalid snapshot flags (NOT proven failures): %d' % sum(r['conflict_forward_no_valid'] == 'True' for r in rows),
        'Turn output / invalid snapshot flags (NOT proven failures): %d' % sum(r['conflict_turn_no_direction'] == 'True' for r in rows),
        'Missing/stale integrated output samples: %d' % sum(r['following_fresh'] == 'False' for r in rows),
        '', 'CRITICAL SOFTWARE AUDIT: B5.6 compute() currently reads direction_valid but does not check it.',
        'Do not use B5.6 output to control hardware. Validate source alignment and frame timestamps.',
        'Without working obstacle detection + verified depth + bounded test area, no autonomous forward driving.',
    ]
    if not opportunities:
        out.append('RESULT: no fully qualifying forward opportunity occurred; integrated forward NOT tested.')
    else:
        out.append('RESULT: at least one candidate forward opportunity observed; inspect CSV around timestamps.')
    return '\n'.join(out) + '\n'


def run():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--phase-seconds', type=float, default=12.,
                   help='Seconds per test phase (default 12, 8..60)')
    p.add_argument('--hz', type=float, default=10., help='Sample rate (1..20, default 10)')
    p.add_argument('--max-age', type=float, default=FRESH_S,
                   help='Max receive-age seconds (0.15..0.35, default 0.35)')
    p.add_argument('--wait-ready', type=float, default=30.,
                   help='Max wait for fresh B5.6 output before trial (5..120 s)')
    p.add_argument('--output-dir', default=os.path.expanduser('~/person_detection/b5_8_results'))
    args = p.parse_args(rospy.myargv()[1:])
    if not (finite(args.phase_seconds) and 8 <= args.phase_seconds <= 60 and
            finite(args.hz) and 1 <= args.hz <= 20 and
            finite(args.max_age) and 0.15 <= args.max_age <= 0.35 and
            finite(args.wait_ready) and 5 <= args.wait_ready <= 120):
        p.error('Invalid argument range')
    rospy.init_node('b5_8_controlled_following_validation', anonymous=True)
    receiver = Receiver()
    print('B5.8 OBSERVE ONLY. Motor commands NEVER published.')
    print('Start B5.6 BEFORE B5.8; physical robot motors must be disabled.')
    deadline = now_monotonic() + args.wait_ready
    ready_start = None
    while not rospy.is_shutdown() and now_monotonic() < deadline:
        t = now_monotonic()
        s = receiver.snapshot()
        ready = all(fresh(s, k, t, args.max_age) for k in
                    ('following_cmd', 'following_status', 'following_valid'))
        # B5.6 publishes only after its 8-second countdown.
        if ready:
            ready_start = t if ready_start is None else ready_start
            if t - ready_start >= 1.0:
                break
        else:
            ready_start = None
        time.sleep(0.1)
    else:
        if not rospy.is_shutdown():
            print('ABORT: fresh B5.6 command/status/valid did not persist for 1s')
        return 2
    if rospy.is_shutdown():
        return 2
    print('B5.6 outputs detected. Do NOT enable Pioneer motors.')
    for n in range(3, 0, -1):
        print('Experiment starts in %d s' % n)
        time.sleep(1)

    folder = os.path.abspath(os.path.expanduser(args.output_dir))
    if not os.path.isdir(folder):
        os.makedirs(folder)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(folder, 'b5_8_%s.csv' % stamp)
    report_path = os.path.join(folder, 'b5_8_%s_summary.txt' % stamp)
    rows = []
    start = now_monotonic()
    rate = rospy.Rate(args.hz)
    print('CSV: %s' % path)
    with open(path, 'w') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        try:
            for phase, instruction in PHASES:
                if rospy.is_shutdown():
                    break
                phase_start = now_monotonic()
                print('\n=== %s (%d sec) ===' % (phase, int(args.phase_seconds)))
                print('PERSON ACTION: %s' % instruction)
                next_print = phase_start
                while not rospy.is_shutdown() and now_monotonic() - phase_start < args.phase_seconds:
                    clock = now_monotonic()
                    s = receiver.snapshot()
                    r = sample(s, clock, start, phase, phase_start, args.max_age)
                    w.writerow(r)
                    rows.append(r)
                    if clock >= next_print:
                        print(' %s t=%4.1fs status=%-32s d=%-7s e=%-7s v=%-7s w=%-7s' % (
                            phase, clock - phase_start,
                            r['following_status'] or 'MISSING',
                            r['distance_m'] or 'n/a', r['direction_error'] or 'n/a',
                            r['following_v'] or 'n/a', r['following_w'] or 'n/a'))
                        next_print = clock + 1.
                    rate.sleep()
        except KeyboardInterrupt:
            print('Keyboard interrupt: writing partial report')
        f.flush()
    report = summary(rows, path, args.max_age)
    with open(report_path, 'w') as f:
        f.write(report)
    print('\n' + report)
    print('SUMMARY: %s' % report_path)
    return 0


if __name__ == '__main__':
    raise SystemExit(run())
