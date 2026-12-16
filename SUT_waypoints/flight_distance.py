# -*- coding: utf-8 -*-
"""
Distance each drone actually flew in the real letter flights, from the
start of forming the first letter to the end of the last one -- takeoff, the
rise over the pads, the return to the pads and the landing are left out.

    python3 flight_distance.py                      # every real, complete run in results/
    python3 flight_distance.py results/results_20261008_150504 ...
    python3 flight_distance.py --sim                # include simulation runs too

Pure numpy, no ROS. Reads what sut_waypoints_crazyswarm.py logs:
results/results_<timestamp>/sut_log_<timestamp>_<cf>.csv and run_info.json.

THE WINDOW
  Every phase between `rise` and `to_pads` in the run's plan (run_info.json),
  i.e. from the first log row of the move into the first letter to the last
  row of the hold of the last one:
      to_S, S, to_U, U, to_T, T     for an S -> U -> T show
      to_T, T, to_U, U              for compare_formations_En.m (T -> U)
  The distance is the length of the measured path through that window: the
  sum of |p[k] - p[k-1]| over consecutive logged positions (x, y, z from
  /cfX/pose, 20 Hz).

WHAT IS PRINTED, PER DRONE
  flown     the measured path length in the window, m
  planned   the straight-line length of the same legs in the plan
            (run_info.json), m -- what a perfect goTo would fly
  smooth    the same path length after a centred moving average of
            SMOOTH_SAMPLES poses (0.25 s at 20 Hz), m. See `holds`: the raw
            sum counts every bit of jitter, and how much smoothing removes
            only the jitter is a judgement call -- the length keeps falling
            as the window grows -- so both are given, and `flown` is the
            number that involves no choice.
  ratio     flown / planned
  holds     the part of `flown` logged while holding S, U and T. The drone is
            meant to stand still there, so this is tracking noise plus real
            hover drift, and it is included in `flown`: summing a 20 Hz pose
            counts every centimetre of jitter. Compare runs on the same setup
            rather than reading `flown - planned` as tracking error.
  per-phase columns, for the breakdown.

  Everything goes to results/flight_distance.csv as well, one row per
  run and drone.
"""
import csv
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS_ROOT = os.path.join(HERE, 'results')
OUT_CSV = os.path.join(RESULTS_ROOT, 'flight_distance.csv')

# The phases before the first letter and after the last one.
BEFORE = 'rise'
AFTER = 'to_pads'
SMOOTH_SAMPLES = 5      # poses in the moving average of the `smooth` column


def read_log(path):
    """(phase list, (n, 3) positions) of one drone's log, rows with a position."""
    phases, pos = [], []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                p = [float(r['x']), float(r['y']), float(r['z'])]
            except (TypeError, ValueError):
                continue
            phases.append(r['phase'])
            pos.append(p)
    return phases, np.array(pos, dtype=float).reshape(-1, 3)


def window(info):
    """The plan's phases from forming the first letter to the end of the last."""
    plan = list(dict.fromkeys(row['phase'] for row in info['plan']))
    if BEFORE not in plan or AFTER not in plan:
        raise SystemExit(f'ABORT: the plan has no {BEFORE!r} / {AFTER!r} phase: {plan}')
    return plan[plan.index(BEFORE) + 1:plan.index(AFTER)]


def flown(phases, pos, WINDOW):
    """Path length in the window, total and per phase. None if the window is
    not complete in this log (an aborted run)."""
    if any(ph not in phases for ph in WINDOW):
        return None
    first = phases.index(WINDOW[0])
    last = len(phases) - 1 - phases[::-1].index(WINDOW[-1])
    window = pos[first:last + 1]
    step = np.linalg.norm(np.diff(window, axis=0), axis=1)
    k = np.ones(SMOOTH_SAMPLES) / SMOOTH_SAMPLES
    smooth = np.column_stack([np.convolve(window[:, i], k, mode='valid') for i in range(3)])
    smooth_total = float(np.linalg.norm(np.diff(smooth, axis=0), axis=1).sum())
    # A step belongs to the phase of the row it arrives at.
    per_phase = {ph: 0.0 for ph in WINDOW}
    for k, d in zip(range(first + 1, last + 1), step):
        if phases[k] in per_phase:
            per_phase[phases[k]] += d
    return float(step.sum()), smooth_total, per_phase


def planned(info, drone, WINDOW):
    """Straight-line length of the plan's legs in the window, per phase."""
    per_phase = {ph: 0.0 for ph in WINDOW}
    prev = None
    for row in info['plan']:
        target = np.array(row['targets'][drone], dtype=float)
        if prev is not None and row['phase'] in per_phase:
            per_phase[row['phase']] += float(np.linalg.norm(target - prev))
        prev = target
    return sum(per_phase.values()), per_phase


def find_runs(include_sim):
    runs = []
    for d in sorted(glob.glob(os.path.join(RESULTS_ROOT, 'results_*'))):
        path = os.path.join(d, 'run_info.json')
        if not os.path.isfile(path):
            continue
        with open(path) as f:
            info = json.load(f)
        if info.get('outcome') == 'complete' and (include_sim or not info.get('simulation')):
            runs.append(d)
    return runs


def analyse(run_dir):
    with open(os.path.join(run_dir, 'run_info.json')) as f:
        info = json.load(f)
    WINDOW = window(info)
    holds = [ph for ph in WINDOW if not ph.startswith('to_')]
    rows = []
    for drone in info['drones']:
        logs = glob.glob(os.path.join(run_dir, f'sut_log_*_{drone}.csv'))
        if not logs:
            print(f'  {drone}: no log')
            continue
        result = flown(*read_log(logs[0]), WINDOW)
        if result is None:
            print(f'  {drone}: the log does not cover {WINDOW[0]} .. {WINDOW[-1]} -- skipped')
            continue
        total, smooth_total, per_phase = result
        plan_total, _ = planned(info, drone, WINDOW)
        rows.append({'run': os.path.basename(run_dir),
                     'simulation': info.get('simulation'),
                     'waypoints': os.path.basename(info.get('waypoint_dir', '')),
                     'drone': drone, 'pad': info['drone_pad'].get(drone, ''),
                     'flown_m': total, 'smooth_m': smooth_total, 'planned_m': plan_total,
                     'ratio': total / plan_total if plan_total > 0 else float('nan'),
                     'holds_m': sum(per_phase[ph] for ph in holds),
                     **{f'{ph}_m': per_phase[ph] for ph in WINDOW}})
    return info, rows, WINDOW


def print_run(run_dir, info, rows, WINDOW):
    kind = 'simulation' if info.get('simulation') else 'real'
    print(f'\n{os.path.basename(run_dir)}  ({kind}, {os.path.basename(info.get("waypoint_dir", ""))}, '
          f'{info.get("outcome")})  phases {" ".join(WINDOW)}')
    head = (f'  {"drone":5s} {"pad":5s} {"flown":>7s} {"smooth":>7s} {"planned":>8s} {"ratio":>6s} {"holds":>6s}  '
            + ' '.join(f'{ph:>6s}' for ph in WINDOW))
    print(head)
    for r in rows:
        print(f'  {r["drone"]:5s} {r["pad"]:5s} {r["flown_m"]:7.3f} {r["smooth_m"]:7.3f} '
              f'{r["planned_m"]:8.3f} '
              f'{r["ratio"]:6.2f} {r["holds_m"]:6.3f}  '
              + ' '.join(f'{r[f"{ph}_m"]:6.3f}' for ph in WINDOW))
    if rows:
        f = np.array([r['flown_m'] for r in rows])
        sm = np.array([r['smooth_m'] for r in rows])
        p = np.array([r['planned_m'] for r in rows])
        print(f'  {"all":5s} {"":5s} {f.sum():7.3f} {sm.sum():7.3f} {p.sum():8.3f} '
              f'{f.sum() / p.sum():6.2f}   (mean per drone {f.mean():.3f} m, smoothed '
              f'{sm.mean():.3f} m, planned {p.mean():.3f} m)')


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    runs = [os.path.abspath(a) for a in args] or find_runs('--sim' in sys.argv)
    if not runs:
        raise SystemExit(f'No complete {"" if "--sim" in sys.argv else "real "}runs in {RESULTS_ROOT}')
    print('Distance flown from forming the first letter to the end of the last '
          '(takeoff, rise, return and landing excluded), m')
    every = []
    for run_dir in runs:
        info, rows, WINDOW = analyse(run_dir)
        print_run(run_dir, info, rows, WINDOW)
        every += rows
    if every:
        with open(OUT_CSV, 'w', newline='') as f:
            fields = list(dict.fromkeys(k for r in every for k in r))
            w = csv.DictWriter(f, fieldnames=fields, restval='')
            w.writeheader()
            for r in every:
                w.writerow({k: f'{v:.4f}' if isinstance(v, float) else v for k, v in r.items()})
        print(f'\nWritten: {OUT_CSV}')


if __name__ == '__main__':
    main()
