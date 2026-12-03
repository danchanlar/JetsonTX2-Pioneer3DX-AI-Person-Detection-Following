#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B6: stationary monocular range calibration audit, ROS Melodic / Python 2.7.

NEVER publishes any ROS commands. Records a user-measured ground-truth distance,
raw bbox heights, raw K/height and asynchronously received estimator outputs.
Inputs are NOT synchronized camera frames; results are for characterization only.
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import threading
import time
from collections import Counter
from datetime import datetime

import rospy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

K_M_PX = 1569.33  # from the existing A4 V2 distance_estimator_v2.py
IMAGE_WIDTH = 1280.0
IMAGE_HEIGHT = 720.0
CONFIDENCE_THRESHOLD = 0.70
EDGE_MARGIN = 20.0
AGE_LIMIT_S = 0.35  # receive-time, not camera capture-time


def finite(x):
    try:
        return not (math.isnan(float(x)) or math.isinf(float(x)))
    except (TypeError, ValueError, OverflowError):
        return False


def median(a):
    a = sorted(a)
    n = len(a)
    if n == 0:
        return None
    if n % 2:
        return a[n // 2]
    return (a[n // 2 - 1] + a[n // 2]) / 2.0


def percentile(a, p):
    a = sorted(a)
    if not a:
        return None
    i = p / 100.0 * (len(a) - 1)
    lo = int(math.floor(i))
    hi = int(math.ceil(i))
    return a[lo] + (i - lo) * (a[hi] - a[lo])


def fmt(x, digits=3):
    return 'n/a' if x is None else ('%%.%df' % digits) % x


class Recorder(object):
    def __init__(self, truth, seconds, warmup, out_dir):
        self.truth = truth
        self.seconds = seconds
        self.warmup = warmup
        self.lock = threading.RLock()
        self.latest = {}
        self.counts = Counter()
        self.raw_accepted = []
        self.estimated = []
        self.heights = []
        self.confidences = []
        self.last_log = 0.0
        self.capture = False
        self.started = None
        self.end_at = None
        if not os.path.isdir(out_dir):
            os.makedirs(out_dir)
        suffix = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.path = os.path.join(out_dir, 'b6_3m_%s.csv' % suffix)
        self.summary_path = os.path.join(out_dir, 'b6_3m_%s_summary.txt' % suffix)
        self.handle = open(self.path, 'wb')
        self.csv = csv.writer(self.handle)
        self.csv.writerow(['time_iso', 'elapsed_s', 'truth_m', 'bbox_confidence',
                           'bbox_height_px', 'bbox_center_x', 'bbox_edge_clipped',
                           'bbox_quality', 'raw_distance_m', 'raw_error_m',
                           'visible_snapshot', 'visible_age_s',
                           'distance_valid_snapshot', 'distance_valid_age_s',
                           'distance_status_snapshot', 'distance_status_age_s',
                           'published_distance_snapshot_m', 'published_distance_age_s',
                           'published_distance_error_snapshot_m',
                           'warning'])
        rospy.Subscriber('/person/visible', Bool, self.on_simple,
                         callback_args='visible', queue_size=1)
        rospy.Subscriber('/person/distance_valid', Bool, self.on_simple,
                         callback_args='distance_valid', queue_size=1)
        rospy.Subscriber('/person/distance_status', String, self.on_simple,
                         callback_args='distance_status', queue_size=1)
        rospy.Subscriber('/person/distance_m', Float32, self.on_simple,
                         callback_args='distance_m', queue_size=1)
        rospy.Subscriber('/person/bbox', Float32MultiArray, self.on_bbox,
                         queue_size=1)

    def on_simple(self, msg, key):
        val = msg.data
        with self.lock:
            self.latest[key] = (val, time.time())

    def snap(self, key, now):
        entry = self.latest.get(key)
        if entry is None:
            return None, None
        value, timestamp = entry
        age = now - timestamp
        if age < 0 or age > AGE_LIMIT_S:
            return None, age
        return value, age

    def on_bbox(self, msg):
        with self.lock:
            if not self.capture:
                return
            now = time.time()
            self.counts['bbox_total'] += 1
            values = list(msg.data)
            if len(values) != 9 or not all(finite(v) for v in values):
                self.counts['invalid_bbox_format_or_nan'] += 1
                return
            left, top, right, bottom, cx, cy, width, height, confidence = [float(v) for v in values]
            geometry = (0 <= left < right <= IMAGE_WIDTH and
                        0 <= top < bottom <= IMAGE_HEIGHT and
                        width > 0 and height > 0 and
                        abs((right - left) - width) <= 2 and
                        abs((bottom - top) - height) <= 2 and
                        abs((left + right) / 2.0 - cx) <= 2 and
                        abs((top + bottom) / 2.0 - cy) <= 2)
            edge = (left <= EDGE_MARGIN or top <= EDGE_MARGIN or
                    right >= IMAGE_WIDTH - EDGE_MARGIN or
                    bottom >= IMAGE_HEIGHT - EDGE_MARGIN)
            visible, a_vis = self.snap('visible', now)
            valid, a_valid = self.snap('distance_valid', now)
            status, a_status = self.snap('distance_status', now)
            estimate, a_est = self.snap('distance_m', now)
            raw = K_M_PX / height if height > 0 else None
            accepted = (geometry and not edge and confidence >= CONFIDENCE_THRESHOLD and
                        visible is True and raw is not None and 2.8 <= raw <= 4.2)
            if not geometry:
                quality = 'INVALID_GEOMETRY'
            elif edge:
                quality = 'CLIPPED_BBOX'
            elif confidence < CONFIDENCE_THRESHOLD:
                quality = 'LOW_CONFIDENCE'
            elif visible is not True:
                quality = 'VISIBILITY_NOT_TRUE_OR_STALE'
            elif raw is None or raw < 2.8 or raw > 4.2:
                quality = 'OUTSIDE_MONITORING_RANGE'
            else:
                quality = 'BBOX_CANDIDATE'
            self.counts['quality_' + quality] += 1
            self.confidences.append(confidence)
            if accepted:
                self.raw_accepted.append(raw)
                self.heights.append(height)
            # This is only receive-time proximity. Do not claim same frame.
            estimated_fresh = (valid is True and status == 'VALID' and
                               estimate is not None and finite(estimate))
            if estimated_fresh:
                self.counts['distance_valid_snapshot'] += 1
                self.estimated.append(float(estimate))
            warning = 'TOPICS_NOT_FRAME_SYNCHRONIZED'
            self.csv.writerow([datetime.now().isoformat(), fmt(now - self.started),
                               fmt(self.truth), fmt(confidence, 4), fmt(height, 1),
                               fmt(cx, 1), edge, quality, fmt(raw),
                               fmt(raw - self.truth) if raw is not None else 'n/a',
                               visible, fmt(a_vis), valid, fmt(a_valid),
                               status, fmt(a_status), fmt(float(estimate)) if estimate is not None else 'n/a',
                               fmt(a_est), fmt(float(estimate) - self.truth) if estimated_fresh else 'n/a',
                               warning])
            if now - self.last_log >= 2.0:
                print('B6 bbox=%s conf=%.3f h=%.1f raw=%s m valid=%s est=%s m' %
                      (quality, confidence, height, fmt(raw), valid,
                       fmt(float(estimate)) if estimated_fresh else 'n/a'))
                self.last_log = now

    def run(self):
        print('B6 OBSERVE-ONLY. No RosAria or motor command required.')
        print('Keep robot/camera fixed, person steady and fully in view.')
        print('Ground truth = %.3f m. Measure CAMERA lens to person reference point.' % self.truth)
        print('Warmup %s s; capture %s s.' % (self.warmup, self.seconds))
        time.sleep(self.warmup)
        with self.lock:
            self.started = time.time()
            self.capture = True
        try:
            while not rospy.is_shutdown() and time.time() - self.started < self.seconds:
                time.sleep(0.1)
        finally:
            with self.lock:
                self.capture = False
            self.finish()

    def finish(self):
        self.handle.flush()
        self.handle.close()
        raw = self.raw_accepted
        est = self.estimated
        def stats(vals):
            if not vals:
                return 'n=0: unavailable'
            errors = [v - self.truth for v in vals]
            return ('n=%d, median=%.3f m, mean=%.3f m, '
                    'bias=%.3f m, MAE=%.3f m, p10=%.3f m, p90=%.3f m' %
                    (len(vals), median(vals), sum(vals)/len(vals),
                     sum(errors)/len(errors),
                     sum(abs(e) for e in errors)/len(errors),
                     percentile(vals, 10), percentile(vals, 90)))
        implied_k = [self.truth * h for h in self.heights]
        text = [
            'B6 MONOCULAR DISTANCE CALIBRATION AUDIT — OBSERVE ONLY',
            'CSV: ' + self.path,
            'Reference lens-to-person distance: %.3f m (user measured, not independently verified)' % self.truth,
            'Estimator K from A4 V2: %.2f m*px, raw range K/bbox_height' % K_M_PX,
            'Total bbox messages: %d' % self.counts['bbox_total'],
            'Candidate raw bbox distances: ' + stats(raw),
            'Valid estimator receive-time snapshots (NOT synchronized): ' + stats(est),
            'Implied K from THIS ONE position: median=%s m*px (diagnostic ONLY)' % fmt(median(implied_k), 2),
            'BBox confidence median: ' + fmt(median(self.confidences), 3),
            'Status counts: ' + ', '.join('%s=%d' % (k,v) for k,v in sorted(self.counts.items())),
            '',
            'LIMITATIONS:',
            '- One reference position cannot validate a distance model over multiple ranges.',
            '- Bbox height changes with subject height, clothing, pose, occlusion and clipping.',
            '- /person/bbox and estimator topics lack common frame timestamps.',
            '- Receive-age is not image capture age; snapshots are indicative only.',
            '- DO NOT use this measurement to authorize robot movement.',
            '- Repeat at multiple physically measured reference distances for validation.',
        ]
        with open(self.summary_path, 'w') as f:
            f.write('\n'.join(text) + '\n')
        print('\n'.join(text))
        print('SUMMARY: ' + self.summary_path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-truth', type=float, default=3.0)
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--warmup', type=float, default=5.0)
    parser.add_argument('--out-dir', default=os.path.expanduser('~/person_detection/b6_results'))
    args = parser.parse_args(rospy.myargv()[1:])
    if not finite(args.ground_truth) or not 0.5 <= args.ground_truth <= 15:
        parser.error('ground-truth must be between 0.5 and 15 m')
    if not finite(args.duration) or not 5 <= args.duration <= 180:
        parser.error('duration must be from 5 to 180 seconds')
    if not finite(args.warmup) or not 0 <= args.warmup <= 60:
        parser.error('warmup must be from 0 to 60 seconds')
    rospy.init_node('b6_distance_calibration_monitor', anonymous=True)
    Recorder(args.ground_truth, args.duration, args.warmup, args.out_dir).run()


if __name__ == '__main__':
    main()
