#!/usr/bin/env python3
"""Frames of the fixed cameras of a field world and the ground-truth pose of the rover during a closed-loop stack run
(SIM side only: the executor never sees these topics). 자리값 기반 SIM 결과; truth is for evaluation only.

Run in the sim container while the stack runs with compose.field_scenarios.yaml (run_turned_start.sh, README_KO.md):
  docker exec ubts-steer-sim-1 /ros_entrypoint.sh python3 -B /field_tools/gz_cam_grab.py \
      --out /field_out/<run> --seconds 200 [--cams top,start,side] [--every 1] [--stop-file /field_out/<run>/STOP]
gz topics: /field/camera/<name> (gz.msgs.Image, 10 Hz, 960x540; a camera renders only while subscribed, so pick
few), /sim/ground_truth (gz.msgs.Odometry of base_footprint in the world frame = (s, d) of the field world).
Writes <out>/<cam>/<cam>_000001.jpg ... (frame order), <out>/<cam>_stamps.csv (index, SIM time), <out>/truth.csv
(t, x, y, z, yaw, vx, vy, wz), <out>/GRAB.json (counts, first/last SIM time).
"""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

LABEL = '자리값 기반 SIM 결과 · 참값(평가 전용) · 현장 성능 아님'
CAMERA_TOPIC = '/field/camera/%s'          # make_gz_worlds.CAMERA_TOPIC


def main(argv=None):
    p = argparse.ArgumentParser(prog='gz_cam_grab', description=__doc__.splitlines()[0])
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seconds', type=float, default=200.)
    p.add_argument('--cams', default='top,start')
    p.add_argument('--every', type=int, default=1, help='keep every n-th frame of each camera')
    p.add_argument('--quality', type=int, default=85)
    p.add_argument('--stop-file', default=None)
    p.add_argument('--no-truth', action='store_true')
    args = p.parse_args(argv)
    from gz.msgs10.image_pb2 import Image as ImageMsg
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.transport13 import Node
    from PIL import Image
    cams = [c for c in args.cams.split(',') if c]
    args.out.mkdir(parents=True, exist_ok=True)
    for c in cams:
        (args.out / c).mkdir(exist_ok=True)
    q = queue.Queue(maxsize=600)
    counts = {c: 0 for c in cams}
    kept = {c: 0 for c in cams}
    dropped = {c: 0 for c in cams}
    stamps = {c: [] for c in cams}
    truth = []
    lock = threading.Lock()

    def on_image(cam):
        def cb(msg):
            with lock:
                counts[cam] += 1
                n = counts[cam]
            if (n - 1) % max(1, args.every):
                return
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            try:
                q.put_nowait((cam, t, msg.width, msg.height, bytes(msg.data)))
            except queue.Full:
                with lock:
                    dropped[cam] += 1
        return cb

    def on_truth(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        p_, o = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2. * (o.w * o.z + o.x * o.y), 1. - 2. * (o.y * o.y + o.z * o.z))
        with lock:
            truth.append((t, p_.x, p_.y, p_.z, yaw, msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z))

    def writer():
        while True:
            item = q.get()
            if item is None:
                return
            cam, t, w, h, data = item
            if len(data) < w * h * 3:
                continue
            with lock:
                kept[cam] += 1
                k = kept[cam]
                stamps[cam].append((k, t))
            Image.frombytes('RGB', (w, h), data[:w * h * 3]).save(args.out / cam / ('%s_%06d.jpg' % (cam, k)),
                                                                   quality=args.quality)
    th = threading.Thread(target=writer, daemon=True)
    th.start()
    node = Node()
    for c in cams:
        if not node.subscribe(ImageMsg, CAMERA_TOPIC % c, on_image(c)):
            print('subscribe failed: %s' % (CAMERA_TOPIC % c), flush=True)
    if not args.no_truth:
        node.subscribe(Odometry, '/sim/ground_truth', on_truth)
    started = time.monotonic()
    last = started
    while time.monotonic() - started < args.seconds:
        if args.stop_file and os.path.exists(args.stop_file):
            break
        time.sleep(.2)
        if time.monotonic() - last > 10.:
            last = time.monotonic()
            with lock:
                print('frames %s, truth %d, queue %d' % (dict(kept), len(truth), q.qsize()), flush=True)
    q.put(None)
    th.join(timeout=60.)
    with lock:
        rows = list(truth)
        st = {c: list(v) for c, v in stamps.items()}
    (args.out / 'truth.csv').write_bytes(('t_s,x_m,y_m,z_m,yaw_rad,vx_m_s,vy_m_s,wz_rad_s\n' + ''.join(
        '%.4f,%.4f,%.4f,%.4f,%.6f,%.4f,%.4f,%.5f\n' % r for r in rows)).encode('ascii'))
    for c in cams:
        (args.out / ('%s_stamps.csv' % c)).write_bytes(('index,t_s\n' + ''.join('%d,%.4f\n' % r for r in st[c]))
                                                       .encode('ascii'))
    summary = dict(label=LABEL, cams={c: dict(received=counts[c], saved=kept[c], dropped=dropped[c],
                                              t_first=st[c][0][1] if st[c] else None,
                                              t_last=st[c][-1][1] if st[c] else None) for c in cams},
                   truth=dict(samples=len(rows), t_first=rows[0][0] if rows else None,
                              t_last=rows[-1][0] if rows else None),
                   wall_s=round(time.monotonic() - started, 1), every=args.every)
    (args.out / 'GRAB.json').write_bytes((json.dumps(summary, indent=1, ensure_ascii=False) + '\n').encode('utf-8'))
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
