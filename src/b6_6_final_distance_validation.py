#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""B6.6: paired, observe-only distance-estimator validation (ROS Melodic/Py2.7).

Both models process the SAME bounding boxes and visibility callbacks. Each has
its own median(5), 3-consecutive warmup and rejection state. Nothing here
publishes to /person/distance_* or any motion topic. DO NOT use for actuation.
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import sys
import threading
import time
from collections import Counter, deque
from datetime import datetime

import rospy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

K_OLD = 1569.33
K_NEW = 1530.92
IMAGE_WIDTH = 1280.0
IMAGE_HEIGHT = 720.0
MIN_CONF = 0.70
EDGE = 20.0
GEO_TOL = 2.0
MIN_RANGE = 2.8
MAX_RANGE = 4.2
MAX_JUMP = 40.0
MAX_JUMP_FRAC = 0.15
BBOX_TIMEOUT = 0.8
VISIBLE_TIMEOUT = 1.0


def median(a):
    s = sorted(a)
    n = len(s)
    return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2.0


def finite(x):
    return not (math.isnan(x) or math.isinf(x))


def stats(values, truth):
    if not values:
        return 'n=0: unavailable'
    n = len(values)
    mean = sum(values) / n
    errors = [x - truth for x in values]
    mae = sum(abs(e) for e in errors) / n
    return ('n=%d, mean=%.4f m, median=%.4f m, bias=%+.4f m, MAE=%.4f m'
            % (n, mean, median(values), mean - truth, mae))


class Model(object):
    def __init__(self, label, k):
        self.label = label
        self.k = k
        self.heights = deque(maxlen=5)
        self.last_height = None
        self.consecutive = 0
        self.valid = False
        self.distance = None
        self.status = 'WAITING_FOR_DATA'
        self.counters = Counter()

    def reject(self, reason):
        self.status = reason
        self.valid = False
        self.distance = None
        self.last_height = None
        self.consecutive = 0
        self.heights.clear()
        self.counters['reject_' + reason] += 1

    def process(self, height):
        raw = self.k / height
        if raw < MIN_RANGE or raw > MAX_RANGE:
            self.reject('OUTSIDE_MONITORING_RANGE')
            return
        if self.last_height is not None:
            jump = abs(height - self.last_height)
            if jump > max(MAX_JUMP, MAX_JUMP_FRAC * self.last_height):
                self.reject('HEIGHT_DISCONTINUITY')
                return
        self.last_height = height
        self.heights.append(height)
        self.consecutive += 1
        self.counters['quality_pass'] += 1
        if self.consecutive < 3:
            self.status = 'WARMING_UP'
            self.valid = False
            self.distance = None
            return
        self.distance = self.k / median(self.heights)
        self.valid = True
        self.status = 'VALID'
        self.counters['accepted'] += 1


class PairedAudit(object):
    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.old = Model('original', K_OLD)
        self.new = Model('candidate', K_NEW)
        self.visible = False
        self.last_visible = None
        self.last_bbox = None
        self.count_all = 0
        self.count_recorded = 0
        self.paired_count = 0
        self.paired_old = []
        self.paired_new = []
        self.old_all = []
        self.new_all = []
        self.status_counts = Counter()
        self.started = time.time()
        self.record_start = self.started + args.warmup
        self.record_end = self.record_start + args.duration

        outdir = os.path.expanduser(args.outdir)
        if not os.path.isdir(outdir):
            os.makedirs(outdir)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        disttag = ('%.2f' % args.ground_truth).replace('.', 'p')
        base = os.path.join(outdir, 'b6_6_%sm_%s' % (disttag, stamp))
        self.csv_path = base + '.csv'
        self.summary_path = base + '_summary.txt'
        self.fd = open(self.csv_path, 'wb') if sys.version_info[0] < 3 else open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.fd)
        self.writer.writerow(['receive_unix_s', 'elapsed_capture_s', 'ground_truth_m',
                              'visible_rx', 'confidence', 'bbox_height_px',
                              'original_status', 'original_valid', 'original_distance_m',
                              'candidate_status', 'candidate_valid', 'candidate_distance_m',
                              'paired_valid'])

        self.old_valid_pub = rospy.Publisher('/person/b6_6/original/valid', Bool, queue_size=1)
        self.old_dist_pub = rospy.Publisher('/person/b6_6/original/distance_m', Float32, queue_size=1)
        self.old_status_pub = rospy.Publisher('/person/b6_6/original/status', String, queue_size=1)
        self.new_valid_pub = rospy.Publisher('/person/b6_6/candidate/valid', Bool, queue_size=1)
        self.new_dist_pub = rospy.Publisher('/person/b6_6/candidate/distance_m', Float32, queue_size=1)
        self.new_status_pub = rospy.Publisher('/person/b6_6/candidate/status', String, queue_size=1)
        rospy.Subscriber('/person/visible', Bool, self.on_visible, queue_size=1)
        rospy.Subscriber('/person/bbox', Float32MultiArray, self.on_bbox, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.on_timer)

    def reject_both(self, reason):
        self.old.reject(reason)
        self.new.reject(reason)

    def on_visible(self, msg):
        with self.lock:
            self.last_visible = time.time()
            self.visible = bool(msg.data)
            if not self.visible:
                self.reject_both('PERSON_NOT_VISIBLE')

    def on_bbox(self, msg):
        with self.lock:
            now = time.time()
            self.count_all += 1
            self.last_bbox = now
            confidence = None
            height = None
            reason = None
            if self.last_visible is None:
                reason = 'NO_VISIBILITY_DATA'
            elif now - self.last_visible > VISIBLE_TIMEOUT:
                reason = 'STALE_VISIBILITY'
            elif not self.visible:
                reason = 'PERSON_NOT_VISIBLE'
            elif len(msg.data) != 9:
                reason = 'INVALID_BBOX_FORMAT'
            else:
                a = list(msg.data)
                if not all(finite(x) for x in a):
                    reason = 'NONFINITE_BBOX'
                else:
                    left, top, right, bottom, cx, cy, width, height, confidence = a
                    if confidence < MIN_CONF:
                        reason = 'LOW_CONFIDENCE'
                    elif (not (0.0 <= left < right <= IMAGE_WIDTH) or
                          not (0.0 <= top < bottom <= IMAGE_HEIGHT) or
                          width <= 0.0 or height <= 0.0):
                        reason = 'INVALID_GEOMETRY'
                    elif (abs(right - left - width) > GEO_TOL or
                          abs(bottom - top - height) > GEO_TOL or
                          abs(0.5 * (left + right) - cx) > GEO_TOL or
                          abs(0.5 * (top + bottom) - cy) > GEO_TOL):
                        reason = 'INCONSISTENT_GEOMETRY'
                    elif (left <= EDGE or top <= EDGE or
                          right >= IMAGE_WIDTH - EDGE or
                          bottom >= IMAGE_HEIGHT - EDGE):
                        reason = 'CLIPPED_BBOX'

            if reason:
                self.reject_both(reason)
            else:
                self.old.process(height)
                self.new.process(height)

            if self.record_start <= now < self.record_end:
                self.count_recorded += 1
                self.status_counts[self.old.status] += 1
                self.status_counts['candidate:' + self.new.status] += 1
                old_d = self.old.distance if self.old.valid else None
                new_d = self.new.distance if self.new.valid else None
                if old_d is not None:
                    self.old_all.append(old_d)
                if new_d is not None:
                    self.new_all.append(new_d)
                paired = old_d is not None and new_d is not None
                if paired:
                    self.paired_count += 1
                    self.paired_old.append(old_d)
                    self.paired_new.append(new_d)
                self.writer.writerow(['%.6f' % now, '%.3f' % (now - self.record_start),
                                      '%.3f' % self.args.ground_truth, int(self.visible),
                                      '%.4f' % confidence if confidence is not None else '',
                                      '%.2f' % height if height is not None else '',
                                      self.old.status, int(self.old.valid),
                                      '%.5f' % old_d if old_d is not None else '',
                                      self.new.status, int(self.new.valid),
                                      '%.5f' % new_d if new_d is not None else '',
                                      int(paired)])

    def on_timer(self, _event):
        with self.lock:
            now = time.time()
            if self.last_visible is None:
                state = 'NO_VISIBILITY_DATA'
            elif now - self.last_visible > VISIBLE_TIMEOUT:
                state = 'STALE_VISIBILITY'
            elif not self.visible:
                state = 'PERSON_NOT_VISIBLE'
            elif self.last_bbox is None:
                state = 'WAITING_FOR_BBOX'
            elif now - self.last_bbox > BBOX_TIMEOUT:
                state = 'STALE_BBOX'
            else:
                state = None
            if state:
                for m in (self.old, self.new):
                    if m.status != state or m.valid:
                        m.reject(state)
            self.old_valid_pub.publish(Bool(data=self.old.valid))
            self.old_status_pub.publish(String(data=self.old.status))
            self.new_valid_pub.publish(Bool(data=self.new.valid))
            self.new_status_pub.publish(String(data=self.new.status))
            # Never republish old values on the distance topics after invalidation.
            if self.old.valid:
                self.old_dist_pub.publish(Float32(data=self.old.distance))
            if self.new.valid:
                self.new_dist_pub.publish(Float32(data=self.new.distance))

    def finish(self):
        with self.lock:
            try:
                self.timer.shutdown()
            except Exception:
                pass
            self.fd.flush()
            self.fd.close()
            truth = self.args.ground_truth
            lines = [
                'B6.6 PAIRED FILTERED ESTIMATOR VALIDATION — OBSERVE ONLY / NO MOTION',
                'CSV: %s' % self.csv_path,
                'Ground truth (lens-to-person reference): %.3f m (user-measured)' % truth,
                'Both models share input callbacks; independent median(5), warmup(3), range 2.8–4.2 m.',
                'Original K=%.2f | Candidate K=%.2f m*px' % (K_OLD, K_NEW),
                'Recording duration: %.1f s; warmup: %.1f s' % (self.args.duration, self.args.warmup),
                'Total bbox messages including warmup: %d; recorded: %d' % (self.count_all, self.count_recorded),
                'Original valid filtered output: %s' % stats(self.old_all, truth),
                'Candidate valid filtered output: %s' % stats(self.new_all, truth),
                'PAIRED valid bbox events: %d' % self.paired_count,
                'Original on paired events: %s' % stats(self.paired_old, truth),
                'Candidate on paired events: %s' % stats(self.paired_new, truth),
            ]
            if self.paired_count:
                old_mae = sum(abs(x - truth) for x in self.paired_old) / self.paired_count
                new_mae = sum(abs(x - truth) for x in self.paired_new) / self.paired_count
                lines.append('PAIRED MAE difference (old-new): %+.4f m' % (old_mae - new_mae))
            lines.extend([
                'Original status counts: ' + ', '.join('%s=%d' % (k, v) for k, v in sorted(self.status_counts.items()) if not k.startswith('candidate:')),
                'Candidate status counts: ' + ', '.join('%s=%d' % (k[10:], v) for k, v in sorted(self.status_counts.items()) if k.startswith('candidate:')),
                'LIMITATIONS: Input bbox/visible are unstamped asynchronous topics; no capture-time coherence.',
                'Measurements apply only to this person, pose, setup and reference positions.',
                'Do not interpret ROS valid=true as motion safety. No motor commands in this script.',
                'SUMMARY: %s' % self.summary_path,
            ])
            summary = '\n'.join(lines) + '\n'
            with open(self.summary_path, 'w') as f:
                f.write(summary)
            print(summary)


def main():
    parser = argparse.ArgumentParser(description='B6.6 paired FILTERED estimator comparison, monitor only')
    parser.add_argument('--ground-truth', type=float, required=True)
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--warmup', type=float, default=5.0)
    parser.add_argument('--outdir', default='~/person_detection/b6_6_results')
    args = parser.parse_args(rospy.myargv()[1:])
    if not (args.ground_truth in (3.0, 3.5)):
        parser.error('Use only measured 3.0 or 3.5 m reference positions')
    if not (5.0 <= args.duration <= 180.0 and 0 <= args.warmup <= 30.0):
        parser.error('duration 5..180 s; warmup 0..30 s')
    rospy.init_node('b6_6_paired_distance_validation', anonymous=False)
    audit = PairedAudit(args)
    print('B6.6 OBSERVE ONLY. Both K values run on identical bbox input.')
    print('Ground truth %.2f m; warmup %.1f s, capture %.1f s' % (args.ground_truth, args.warmup, args.duration))
    print('No publishers to /person/distance_* or /RosAria/* or /cmd_vel.')
    try:
        while not rospy.is_shutdown() and time.time() < audit.record_end:
            rospy.sleep(0.1)
    except rospy.ROSInterruptException:
        pass
    finally:
        audit.finish()


if __name__ == '__main__':
    main()
