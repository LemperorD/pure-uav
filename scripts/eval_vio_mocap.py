#!/usr/bin/env python3
"""Evaluate LOCAL_FRD TUM positions against a Z-up rigid body in a mocap JSONL log."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def load_mocap(path, name, epoch):
    times, positions, quaternions = [], [], []
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            body = row.get('drones', {}).get(name, {})
            position = np.array(body.get('position_m', [np.nan] * 3), dtype=float)
            quaternion = np.array(body.get('orientation', [np.nan] * 4), dtype=float)
            if not (np.all(np.abs(position) < 1000) and .95 < np.linalg.norm(quaternion) < 1.05):
                position, quaternion = [np.nan] * 3, [np.nan] * 4
            times.append((row['timestamp_ms'] - epoch * 1000) / 1000)
            positions.append(position)
            quaternions.append(quaternion)
    return np.array(times), np.array(positions), np.array(quaternions)


def require_increasing(times, name):
    if len(times) < 2 or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError(f'{name} needs at least two strictly increasing timestamps')


def interpolate(times, xy, queries, max_gap):
    right = np.searchsorted(times, queries, side='right').clip(1, len(times) - 1)
    left = right - 1
    gap = times[right] - times[left]
    fraction = (queries - times[left]) / gap
    result = xy[left] + fraction[:, None] * (xy[right] - xy[left])
    valid = (gap <= max_gap) & (fraction >= 0) & (fraction <= 1) & np.isfinite(result).all(axis=1)
    # Exact samples remain valid even if the adjacent sample was dropped.
    exact = np.searchsorted(times, queries).clip(0, len(times) - 1)
    hit = times[exact] == queries
    result[hit] = xy[exact[hit]]
    valid[hit] = np.isfinite(result[hit]).all(axis=1)
    return valid, result


def gyro_sync(imu_times, gyro, mocap_times, quats, max_offset, max_gap):
    """Find t_mocap = t_imu + offset, using rotation magnitude only."""
    half_window = .2
    centers = np.arange(imu_times[0] + half_window, imu_times[-1] - half_window, .04)
    speed = np.linalg.norm(gyro, axis=1)
    area = np.r_[0.0, np.cumsum(.5 * (speed[:-1] + speed[1:]) * np.diff(imu_times))]
    mean_speed = (np.interp(centers + half_window, imu_times, area) -
                  np.interp(centers - half_window, imu_times, area)) / (2 * half_window)
    valid = np.isfinite(quats).all(axis=1)
    if valid.sum() < 2:
        raise ValueError('clock alignment needs at least two valid mocap orientations')
    rotation = Slerp(mocap_times[valid], Rotation.from_quat(quats[valid]))
    gaps = np.r_[0, np.cumsum(~valid[1:] | ~valid[:-1] | (np.diff(mocap_times) > max_gap))]

    def search(lo, hi, step):
        results = []
        for offset in np.arange(lo, hi + step / 2, step):
            start, end = centers + offset - half_window, centers + offset + half_window
            i = (np.searchsorted(mocap_times, start, side='right') - 1).clip(0, len(mocap_times) - 1)
            j = np.searchsorted(mocap_times, end).clip(0, len(mocap_times) - 1)
            keep = valid[i] & valid[j] & (gaps[i] == gaps[j])
            keep &= (start >= rotation.times[0]) & (end <= rotation.times[-1])
            if keep.sum() < 100:
                continue
            measured = (rotation(start[keep]).inv() * rotation(end[keep])).magnitude() / (2 * half_window)
            if np.std(measured) < .01 or np.std(mean_speed[keep]) < .01:
                continue
            correlation = np.corrcoef(measured, mean_speed[keep])[0, 1]
            results.append((float(correlation), float(offset), int(keep.sum())))
        if not results:
            raise ValueError('insufficient overlapping rotational motion for clock alignment')
        return max(results)

    _, coarse, _ = search(-max_offset, max_offset, .05)
    return search(max(-max_offset, coarse - .05), min(max_offset, coarse + .05), .005)


def load_tum(path, epoch):
    data = np.loadtxt(path, usecols=(0, 1, 2), ndmin=2)
    data[:, 0] -= epoch
    require_increasing(data[:, 0], path)
    if not np.isfinite(data).all():
        raise ValueError(f'{path} contains non-finite positions')
    return data


def align_xy(estimate, truth):
    # LOCAL_FRD is right-handed with down positive. Match the Z-up reference handedness first.
    estimate = estimate * [1, -1]
    e, t = estimate.mean(0), truth.mean(0)
    u, _, vt = np.linalg.svd((estimate - e).T @ (truth - t))
    rotation = u @ np.diag([1, np.linalg.det(u @ vt)]) @ vt
    return np.diag([1, -1]) @ rotation, t - e @ rotation


def rms(error):
    return float(np.sqrt(np.mean(np.sum(error ** 2, axis=1))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mocap', required=True, type=Path)
    parser.add_argument('--drone', default='drone1')
    parser.add_argument('--imu', required=True, type=Path)
    parser.add_argument('--estimate', nargs=3, metavar=('LABEL', 'ALL_TUM', 'SAFE_TUM'), action='append', required=True)
    parser.add_argument('--offset', type=float, help='Use t_mocap = t_imu + OFFSET instead of searching')
    parser.add_argument('--max-offset', type=float, default=8.)
    parser.add_argument('--tail-start-mocap', type=float, help='Mocap Unix seconds for the start of a 3 s comparison')
    parser.add_argument('--plot', type=Path, help='Save the XY trajectory overlay')
    args = parser.parse_args()
    if not np.isfinite(args.max_offset) or args.max_offset < .05:
        parser.error('--max-offset must be at least 0.05 seconds')
    if args.offset is not None and not np.isfinite(args.offset):
        parser.error('--offset must be finite')
    if args.tail_start_mocap is not None and not np.isfinite(args.tail_start_mocap):
        parser.error('--tail-start-mocap must be finite')

    with args.imu.open() as stream:
        samples = list(csv.DictReader(stream))
    epoch = int(samples[0]['timestamp_us']) // 1000000
    imu_times = np.array([(int(r['timestamp_us']) - epoch * 1000000) / 1e6 for r in samples])
    gyro = np.array([[float(r[key]) for key in ('gx', 'gy', 'gz')] for r in samples])
    mocap_times, positions, quats = load_mocap(args.mocap, args.drone, epoch)
    require_increasing(imu_times, args.imu)
    require_increasing(mocap_times, args.mocap)
    max_mocap_gap, max_est_gap = .025, .075
    if args.offset is None:
        correlation, offset, count = gyro_sync(imu_times, gyro, mocap_times, quats, args.max_offset, max_mocap_gap)
        print(f'Clock offset {offset:+.3f} s, angular speed correlation {correlation:.3f}, {count} samples')
    else:
        offset = args.offset
        print(f'Clock offset {offset:+.3f} s (specified)')
    tracks = [(name, load_tum(Path(all_path), epoch), load_tum(Path(safe_path), epoch))
              for name, all_path, safe_path in args.estimate]
    start = max(data[0, 0] for _, data, _ in tracks)
    valid_mocap_times = mocap_times[np.isfinite(positions[:, 0])]
    if not len(valid_mocap_times):
        raise ValueError('no valid mocap positions')
    end = min(min(data[-1, 0] for _, data, _ in tracks), valid_mocap_times[-1] - offset)
    grid = np.arange(np.ceil(start * 10) / 10, end + 1e-9, .1)
    tail_start = args.tail_start_mocap - epoch - offset if args.tail_start_mocap is not None else end - 3.
    tail_times = np.array([tail_start, tail_start + 3., end])
    common, reference = interpolate(mocap_times, positions[:, :2], grid + offset, max_mocap_gap)
    tail_common, tail_reference = interpolate(mocap_times, positions[:, :2], tail_times + offset, max_mocap_gap)
    estimates = []
    for name, data, safe in tracks:
        valid, xy = interpolate(data[:, 0], data[:, 1:3], grid, max_est_gap)
        tail_valid, tail_xy = interpolate(data[:, 0], data[:, 1:3], tail_times, max_est_gap)
        common &= valid
        tail_common &= tail_valid
        estimates.append((name, xy, tail_xy, safe[:, 0]))
    if common.sum() < 10:
        raise ValueError('fewer than 10 shared pose samples')
    intervals = np.convolve(common, np.ones(31, dtype=int), 'valid') == 31 if len(common) >= 31 else np.array([], bool)
    print(f'{common.sum()} shared samples, {intervals.sum()} continuous 3 s windows')
    if tail_common[:2].all():
        print(f'Tail reference displacement {np.linalg.norm(tail_reference[1] - tail_reference[0]):.3f} m')
    plot_tracks = []
    for name, xy, tail_xy, safe_times in estimates:
        rotation, origin = align_xy(xy[common], reference[common])
        aligned = xy @ rotation + origin
        error = aligned - reference
        tail_estimate = tail_xy @ rotation + origin
        tail_error = tail_estimate - tail_reference
        displacement = np.linalg.norm(tail_estimate[1] - tail_estimate[0]) if tail_common[:2].all() else np.nan
        tail_delta_error = np.linalg.norm(tail_error[1] - tail_error[0]) if tail_common[:2].all() else np.nan
        end_error = np.linalg.norm(tail_error[2]) if tail_common[2] else np.nan
        local_rms = rms((error[30:] - error[:-30])[intervals]) if intervals.any() else np.nan
        print(f'{name}: XY RMS {rms(error[common]):.3f} m, 3 s RMS {local_rms:.3f} m, '
              f'tail displacement {displacement:.3f} m, tail vector error {tail_delta_error:.3f} m, '
              f'last error {end_error:.3f} m, publishable {len(safe_times)}, '
              f'max publish interval {np.diff(safe_times).max():.3f} s')
        plot_tracks.append((name, aligned))
    if args.plot:
        import matplotlib.pyplot as plt

        fig, axis = plt.subplots(figsize=(9, 5.5), layout='constrained')
        origin = reference[common][0]
        for i, (name, xy) in enumerate([('Mocap', reference), *plot_tracks]):
            points = np.where(common[:, None], xy - origin, np.nan)
            line, = axis.plot(*points.T, label=name, linewidth=2 if i == 0 else 1.6,
                              linestyle='--' if i == 1 else '-')
            color = line.get_color()
            axis.scatter(*(points[common][0]), facecolor='white', edgecolor=color, zorder=4)
            axis.scatter(*(points[common][-1]), color=color, marker='s', zorder=4)
        axis.set(title='Horizontal trajectory after clock alignment', xlabel='X (m)', ylabel='Y (m)', aspect='equal')
        axis.grid(alpha=.25)
        axis.legend(frameon=False)
        fig.savefig(args.plot, dpi=180)


if __name__ == '__main__':
    main()
