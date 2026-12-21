"""Replay the field-study LiDAR/IMU localizer on one restored recording."""

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np

import ms_reader
from localizer import DEFAULT, Localizer


def replay(recording, output, beam_stride):
    if output.exists():
        raise FileExistsError(output)
    with tempfile.TemporaryDirectory() as scratch:
        prefix = Path(scratch) / 'scan'
        info = ms_reader.extract(recording, prefix)
        if info['truncated'] or info['scans'] < 2 or info['imu'] < 2:
            raise ValueError('An intact mapping source with LiDAR and raw IMU is required')
        meta = ms_reader.load(prefix)
        beams, (angle_min, increment) = ms_reader.full_beams(meta, beam_stride)
        imu = ms_reader.load_imu(prefix)
        order = np.argsort(imu['stamp'], kind='stable')
        stamp = imu['stamp'][order]
        order = order[np.r_[True, np.diff(stamp) > 0]]
        if len(order) < 2:
            raise ValueError('Insufficient distinct IMU timestamps')
        imu = {name: imu[name][order] for name in ('stamp', 'q', 'w', 'a')}
        angles = angle_min + increment * np.arange(beams.shape[1])
        scans = dict(stamp=meta['stamp'], beams=beams, ang=angles, inc=increment)
        result = Localizer(dict(DEFAULT, nhc=1, imu='rva'), beams.shape[1]).run(scans, imu)
        del meta
    with output.open('xb') as stream:
        np.savez_compressed(stream, **result)
    return dict(scans=info['scans'], imu_samples=info['imu'], beams=beams.shape[1],
                matched=int(np.count_nonzero(result['ok'])), output=output.name)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path, help='Restored recording directory')
    parser.add_argument('output', type=Path, help='New pose NPZ file')
    parser.add_argument('--beam-stride', type=int, choices=(1, 2, 4, 8), default=1)
    args = parser.parse_args()
    print(json.dumps(replay(args.recording, args.output, args.beam_stride)))
