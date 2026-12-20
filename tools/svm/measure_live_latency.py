#!/usr/bin/env python3
"""Measure local SVM/GCN stages without treating source clock age as latency.

Run inside the sourced ROS workspace. Does not restart or reconfigure nodes.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=45.)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cameras', action='store_true',
                        help='also sample latest source-stamp skew across four camera topics')
    args = parser.parse_args()
    if args.duration <= 0 or args.output.exists():
        parser.error('use a positive duration and a new output path')
    rospy.init_node('vip3_local_latency', anonymous=True)
    lock = threading.Lock()
    values, arrivals, stamps = defaultdict(list), defaultdict(list), defaultdict(dict)
    wall_samples = []
    latest_cameras = {}

    def image(msg, name):
        received = time.monotonic()
        with lock:
            arrivals[name].append(received)
            stamps[name][msg.header.stamp.to_nsec()] = received
            if name.startswith('cam_'):
                latest_cameras[name] = (received, msg.header.stamp.to_sec())

    def status(msg):
        data = json.loads(msg.data)
        if data.get('timing'):
            with lock:
                for key, value in data['timing'].items():
                    if isinstance(value, (float, int)):
                        values['svm_' + key].append(value)

    def slots(msg):
        data = json.loads(msg.data)
        with lock:
            for key in ('inference_ms', 'queue_age_ms', 'received_to_result_ms'):
                if key in data:
                    values['gcn_' + key].append(data[key])

    subscribers = [rospy.Subscriber(topic, CompressedImage,
                                   lambda m, n=name: image(m, n),
                                   queue_size=1, buff_size=2**22)
                   for name, topic in (('bev', '/perception/svm/clean_bev/compressed'),
                                       ('overlay', '/perception/gcn/overlay/compressed'))]
    subscribers += [rospy.Subscriber('/perception/svm/status', String, status, queue_size=1),
                    rospy.Subscriber('/perception/gcn/slots', String, slots, queue_size=1)]
    if args.cameras:
        subscribers += [rospy.Subscriber('/cam_'+view+'/image_jpeg/compressed', CompressedImage,
                                        lambda m, n='cam_'+view: image(m, n),
                                        queue_size=1, buff_size=2**22)
                        for view in ('front', 'rear', 'left', 'right')]
    start = time.monotonic()
    wall_start = time.time()
    while time.monotonic() - start < args.duration and not rospy.is_shutdown():
        time.sleep(.1)
        wall_samples.append((time.monotonic()-start, time.time()-wall_start))
        if args.cameras:
            with lock:
                now = time.monotonic()
                if (len(latest_cameras) == 4
                        and all(0 <= now-t <= .5 and stamp > 0 for t, stamp in latest_cameras.values())):
                    source_times = [stamp for _, stamp in latest_cameras.values()]
                    values['camera_latest_source_skew_ms'].append((max(source_times)-min(source_times))*1000)
    end = time.monotonic()
    for subscriber in subscribers:
        subscriber.unregister()

    def stats(series):
        return dict(n=len(series), p50=float(np.percentile(series, 50)),
                    p95=float(np.percentile(series, 95)), max=float(max(series))) if len(series) else dict(n=0)

    with lock:
        matched = [(t - stamps['bev'][stamp])*1000
                   for stamp, t in stamps['overlay'].items() if stamp in stamps['bev']]
        values['bev_to_overlay_ms'] = matched
        report = dict(duration_s=end-start, stages={k: stats(v) for k, v in values.items()}, streams={})
        for name, times in arrivals.items():
            report['streams'][name] = dict(
                frames=len(times), hz=len(times)/(end-start),
                gap_ms=stats(np.diff(times)*1000),
                max_silence_including_edges_ms=float(max(np.diff([start]+times+[end]))*1000))
    offsets = [wall-mono for mono, wall in wall_samples]
    changes = np.diff(offsets)
    report['wall_clock'] = dict(
        offset_range_s=[float(min(offsets)), float(max(offsets))] if offsets else [],
        jumps=[dict(monotonic_elapsed_s=wall_samples[i+1][0], correction_s=float(change))
               for i, change in enumerate(changes) if abs(change) > .1])
    report['scope'] = ('Local receipt/compute timings and same-source-stamp BEV-to-overlay receipt. '
                       'Excludes MORAI rendering, pre-ROS transport and GUI display. '
                       'Monotonic intervals do not jump with wall-clock corrections.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
