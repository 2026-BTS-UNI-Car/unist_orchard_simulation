"""Full-resolution reader of one recording's mapping_source/sensors.jsonl.gz (2026-11-28, Jetson re-check). Read-only.

Only two topics are parsed: /scan and /imu/data_raw. Every other row (GNSS /gps/*, camera, rover, /imu/mag, status) is
skipped by its topic name, taken from the first 300 characters of the line, before the line is parsed; its content is
never decoded, stored or printed.

The stream is the one the PC caches had (gridmap_1121/eval_localizer.py and imu_sources.py / gb_imu1003.py):
  - one scan entry per /scan row, in file order; t_s = max(0, bag_time_ns / 1e9 - metadata started_at);
    stamp = header stamp (sec + nanosec 1e-9); ranges with null -> NaN, float32, ALL beams, full range
  - IMU: /imu/data_raw rows in file order: header stamp, orientation xyzw, angular velocity, linear acceleration,
    t = bag time - start
cache_like(): the exact g1 cache from the same rows (every 8th beam, < range_min or >= min(20, range_max) -> NaN, float16).
"""
import gzip
import json
import re
from datetime import datetime
from pathlib import Path

import numpy as np

TOPIC = re.compile(r'"topic"\s*:\s*"([^"]*)"')
WANT = ('/scan', '/imu/data_raw')


def extract(recording, out_prefix):
    recording = Path(recording)
    meta = json.loads((recording / 'metadata.json').read_bytes().decode('utf-8'))
    start = datetime.fromisoformat(meta['started_at']).timestamp()
    del meta
    t_s, stamp, rmin, rmax, amin, ainc, ranges = [], [], [], [], [], [], []
    it, ist, iq, iw, ia = [], [], [], [], []
    skipped = {}
    no_topic = 0
    truncated = False
    with gzip.open(recording / 'mapping_source' / 'sensors.jsonl.gz', 'rt', encoding='utf-8') as stream:
        try:
            for line in stream:
                m = TOPIC.search(line, 0, 300)
                if m is None:
                    no_topic += 1
                    continue
                topic = m.group(1)
                if topic not in WANT:
                    skipped[topic] = skipped.get(topic, 0) + 1
                    continue
                row = json.loads(line)
                if row['topic'] != topic:
                    raise ValueError('topic mismatch')
                msg = row['message']
                s = msg['header']['stamp']
                st = s['sec'] + s['nanosec'] * 1e-9
                if topic == '/scan':
                    r = msg['ranges']
                    if None in r:
                        r = [v if v is not None else np.nan for v in r]
                    ranges.append(np.asarray(r, dtype=np.float32))
                    t_s.append(max(0., row['bag_time_ns'] / 1e9 - start))
                    stamp.append(st)
                    rmin.append(float(msg['range_min']))
                    rmax.append(float(msg['range_max']))
                    amin.append(float(msg['angle_min']))
                    ainc.append(float(msg['angle_increment']))
                else:
                    it.append(row['bag_time_ns'] / 1e9 - start)
                    ist.append(st)
                    iq.append([msg['orientation'][k] for k in 'xyzw'])
                    iw.append([msg['angular_velocity'][k] for k in 'xyz'])
                    ia.append([msg['linear_acceleration'][k] for k in 'xyz'])
        except EOFError:
            truncated = True
    nb = {len(r) for r in ranges}
    if len(nb) != 1:
        raise ValueError('beam count varies: %s' % sorted(nb))
    if len(set(amin)) != 1 or len(set(ainc)) != 1:
        raise ValueError('scan geometry varies')
    out_prefix = Path(out_prefix)
    np.save(str(out_prefix) + '_ranges.npy', np.vstack(ranges))
    np.savez(str(out_prefix) + '_meta.npz', t_s=np.asarray(t_s), stamp=np.asarray(stamp), range_min=np.asarray(rmin),
             range_max=np.asarray(rmax), angle_min=np.float64(amin[0]), angle_increment=np.float64(ainc[0]))
    np.savez(str(out_prefix) + '_imu.npz', t=np.asarray(it), stamp=np.asarray(ist), q=np.asarray(iq), w=np.asarray(iw),
             a=np.asarray(ia))
    return dict(scans=len(ranges), beams=nb.pop(), imu=len(ist), skipped_topics=skipped, no_topic_lines=no_topic,
                truncated=truncated, range_min=sorted(set(rmin)), range_max=sorted(set(rmax)))


def load(out_prefix):
    out_prefix = str(out_prefix)
    meta = dict(np.load(out_prefix + '_meta.npz'))
    meta['ranges'] = np.load(out_prefix + '_ranges.npy', mmap_mode='r')
    return meta


def cache_like(meta, step=8):
    """Exactly what eval_localizer.py stored in the g1 cache, from the same rows."""
    rng = meta['ranges']
    n = rng.shape[0]
    out = np.empty((n, (rng.shape[1] + step - 1) // step), dtype=np.float16)
    for k in range(n):
        values = np.array(rng[k, ::step], dtype=np.float32)
        values[~np.isfinite(values) | (values < float(meta['range_min'][k])) | (values >= min(20., float(meta['range_max'][k])))] = np.nan
        out[k] = values.astype(np.float16)
    geometry = (float(meta['angle_min']), float(meta['angle_increment']) * step)
    return out, geometry


def full_beams(meta, step=1):
    """All beams (or every step-th), float32 as recorded; NaN outside [range_min, range_max] of each scan."""
    rng = np.array(meta['ranges'][:, ::step], dtype=np.float32)
    lo = meta['range_min'].astype(np.float32)[:, None]
    hi = meta['range_max'].astype(np.float32)[:, None]
    rng[~np.isfinite(rng) | (rng < lo) | (rng > hi)] = np.nan
    geometry = (float(meta['angle_min']), float(meta['angle_increment']) * step)
    return rng, geometry


def load_imu(out_prefix):
    return dict(np.load(str(out_prefix) + '_imu.npz'))
