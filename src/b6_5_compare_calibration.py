#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""B6.5: observe-only paired comparison of two monocular distance constants.

ROS Melodic / Python 2.7. Reads /person/bbox and /person/visible.
Publishes NOTHING. Does not change the running A4 V2 estimator or B5 controllers.
Bbox/visibility have no common capture timestamp; receive-time quality is only
indicative. Estimates are NOT validated for physical robot motion.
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
from std_msgs.msg import Bool, Float32MultiArray

OLD_K = 1569.33
CANDIDATE_K = 1530.92
IMAGE_WIDTH = 1280.0
IMAGE_HEIGHT = 720.0
MIN_CONF = 0.70
EDGE_MARGIN = 20.0
VIS_AGE_LIMIT = 0.35
# Keep the deployed A4 V2 monitor bounds and confidence criteria unchanged.
MIN_MONITOR_M = 2.8
MAX_MONITOR_M = 4.2


def finite(x):
    try:
        return not (math.isnan(float(x)) or math.isinf(float(x)))
    except (TypeError, ValueError, OverflowError):
        return False


def median(a):
    a = sorted(a)
    if not a:
        return None
    n = len(a)
    return a[n // 2] if n % 2 else (a[n // 2 - 1] + a[n // 2]) / 2.0


def pct(a, p):
    a = sorted(a)
    if not a:
        return None
    x = p * (len(a) - 1) / 100.0
    i = int(math.floor(x))
    j = int(math.ceil(x))
    return a[i] + (x - i) * (a[j] - a[i])


def stats(values, truth):
    if not values:
        return 'n=0: unavailable'
    errors = [v - truth for v in values]
    return ('n=%d, mean=%.4f m, median=%.4f m, bias=%+.4f m, '
            'MAE=%.4f m, p10=%.4f m, p90=%.4f m' %
            (len(values), sum(values) / len(values), median(values),
             sum(errors) / len(errors), sum(abs(e) for e in errors) / len(errors),
             pct(values, 10), pct(values, 90)))


class Recorder(object):
    def __init__(self, truth, duration, warmup, out_dir):
        self.truth = truth
        self.duration = duration
        self.warmup = warmup
        self.lock = threading.RLock()
        self.vis = None
        self.vis_time = None
        self.active = False
        self.start = None
        self.cnt = Counter()
        self.old = []
        self.new = []
        self.last_print = 0.0
        if not os.path.isdir(out_dir):
            os.makedirs(out_dir)
        suffix = 'b6_5_%s_%s' % (str(truth).replace('.', 'p'),
                                datetime.now().strftime('%Y%m%d_%H%M%S'))
        self.csv_path = os.path.join(out_dir, suffix + '.csv')
        self.summary_path = os.path.join(out_dir, suffix + '_summary.txt')
        self.f = open(self.csv_path, 'wb')
        self.writer = csv.writer(self.f)
        self.writer.writerow(['time_iso', 'elapsed_s', 'truth_m', 'bbox_height_px',
                              'confidence', 'visible_receive_snapshot',
                              'visible_receive_age_s', 'quality',
                              'old_K_m_px', 'old_distance_m', 'old_error_m',
                              'candidate_K_m_px', 'candidate_distance_m',
                              'candidate_error_m', 'paired_accepted'])
        rospy.Subscriber('/person/visible', Bool, self.on_visible, queue_size=1)
        rospy.Subscriber('/person/bbox', Float32MultiArray,
                         self.on_bbox, queue_size=1)

    def on_visible(self, msg):
        with self.lock:
            self.vis = bool(msg.data)
            self.vis_time = time.time()

    def on_bbox(self, msg):
        with self.lock:
            if not self.active:
                return
            now = time.time()
            self.cnt['total_bbox'] += 1
            vals = list(msg.data)
            if len(vals) != 9 or not all(finite(v) for v in vals):
                self.cnt['invalid_message'] += 1
                return
            left, top, right, bottom, cx, cy, width, height, confidence = [float(v) for v in vals]
            geometry = (0.0 <= left < right <= IMAGE_WIDTH and
                        0.0 <= top < bottom <= IMAGE_HEIGHT and
                        width > 0.0 and height > 0.0 and
                        abs(right - left - width) <= 2.0 and
                        abs(bottom - top - height) <= 2.0 and
                        abs((left + right) / 2.0 - cx) <= 2.0 and
                        abs((top + bottom) / 2.0 - cy) <= 2.0)
            clipped = (left <= EDGE_MARGIN or top <= EDGE_MARGIN or
                       right >= IMAGE_WIDTH - EDGE_MARGIN or
                       bottom >= IMAGE_HEIGHT - EDGE_MARGIN)
            age = None if self.vis_time is None else now - self.vis_time
            visible = self.vis if age is not None and 0 <= age <= VIS_AGE_LIMIT else None
            old_dist = OLD_K / height if height > 0 else None
            new_dist = CANDIDATE_K / height if height > 0 else None
            if not geometry:
                quality = 'INVALID_GEOMETRY'
            elif clipped:
                quality = 'CLIPPED_BBOX'
            elif confidence < MIN_CONF:
                quality = 'LOW_CONFIDENCE'
            elif visible is not True:
                quality = 'NOT_VISIBLE_OR_STALE'
            elif old_dist is None or not MIN_MONITOR_M <= old_dist <= MAX_MONITOR_M:
                quality = 'OUTSIDE_ORIGINAL_MONITOR_RANGE'
            else:
                quality = 'PAIRED_CANDIDATE'
            accepted = quality == 'PAIRED_CANDIDATE'
            self.cnt[quality] += 1
            if accepted:
                self.old.append(old_dist)
                self.new.append(new_dist)
            def f(x):
                return '' if x is None else '%.6f' % x
            self.writer.writerow([datetime.now().isoformat(), f(now - self.start),
                                  f(self.truth), f(height), f(confidence), visible,
                                  f(age), quality, f(OLD_K), f(old_dist),
                                  f(old_dist - self.truth) if old_dist is not None else '',
                                  f(CANDIDATE_K), f(new_dist),
                                  f(new_dist - self.truth) if new_dist is not None else '',
                                  accepted])
            if now - self.last_print >= 2.0:
                print('B6.5 quality=%s conf=%.3f h=%.1f old=%s m candidate=%s m' %
                      (quality, confidence, height, f(old_dist), f(new_dist)))
                self.last_print = now

    def finish(self):
        self.f.flush()
        self.f.close()
        old_mae = sum(abs(v - self.truth) for v in self.old) / len(self.old) if self.old else None
        new_mae = sum(abs(v - self.truth) for v in self.new) / len(self.new) if self.new else None
        rows = [
            'B6.5 PAIRED K COMPARISON — OBSERVE ONLY / NO MOTION',
            'CSV: %s' % self.csv_path,
            'Ground truth (camera lens to person reference): %.3f m (user-measured)' % self.truth,
            'Original K: %.2f m*px; candidate K: %.2f m*px' % (OLD_K, CANDIDATE_K),
            'Total bbox messages: %d' % self.cnt['total_bbox'],
            'Same accepted bounding boxes for both K constants (original monitor range 2.8–4.2 m).',
            'Original estimator FORMULA on raw bbox (not deployed filtered estimator): %s' % stats(self.old, self.truth),
            'Candidate estimator FORMULA on same raw bbox: %s' % stats(self.new, self.truth),
            'MAE improvement (positive = candidate better): %s m' %
            ('%.4f' % (old_mae - new_mae) if old_mae is not None else 'n/a'),
            'BBox reasons: %s' % ', '.join('%s=%d' % (k, v) for k, v in sorted(self.cnt.items())),
            'LIMITATIONS: This uses raw K/height, without the A4 V2 median/warmup state.',
            'Visibility and bbox are different unstamped topics; receive-age is not capture-age.',
            'Candidate was inferred from prior positions: test here is validation of this trial only, not independent safety proof.',
            'No commands or publishers. Never connect these outputs to robot actuation.',
            'SUMMARY: %s' % self.summary_path
        ]
        result = '\n'.join(rows) + '\n'
        with open(self.summary_path, 'w') as f:
            f.write(result)
        print(result)

    def run(self):
        print('B6.5 OBSERVE ONLY — no RosAria or motor output.')
        print('Keep robot/camera fixed and person still, fully visible.')
        print('Reference: %.2f m | warmup %.1f s | capture %.1f s' %
              (self.truth, self.warmup, self.duration))
        rospy.sleep(self.warmup)
        with self.lock:
            self.start = time.time()
            self.active = True
        try:
            while not rospy.is_shutdown() and time.time() - self.start < self.duration:
                time.sleep(0.1)
        finally:
            with self.lock:
                self.active = False
            self.finish()


def main():
    parser = argparse.ArgumentParser(description='B6.5 paired K comparison (dry-run only)')
    parser.add_argument('--ground-truth', type=float, required=True, choices=[3.0, 3.5])
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--warmup', type=float, default=5.0)
    parser.add_argument('--out-dir', default=os.path.expanduser('~/person_detection/b6_5_results'))
    args = parser.parse_args()
    if args.duration < 5 or args.duration > 180 or args.warmup < 0 or args.warmup > 30:
        parser.error('duration must be 5..180 s and warmup 0..30 s')
    rospy.init_node('b6_5_k_comparison', anonymous=True, disable_signals=False)
    Recorder(args.ground_truth, args.duration, args.warmup, args.out_dir).run()


if __name__ == '__main__':
    main()
