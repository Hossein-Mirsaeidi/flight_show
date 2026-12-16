# -*- coding: utf-8 -*-
"""
Crazyswarm2 flight show: eight drones take off, fly the waypoints in the CSV
files of the pads they stand on -- which spell S, then U, then T -- return over
their pads and land.
No LEDs. Every run is logged.

The waypoints are not computed here. generate_sut_waypoints.py writes one CSV
per pad into waypoints/, and this script flies whatever is in them -- after
checking it. The safety logic is the same as ../flight_show: the whole plan is
built and checked before anything arms, a 20 Hz watchdog lands everyone if
anything goes wrong in flight, and Ctrl-C lands them too.

RUNNING IT (real drones)
  1. ~/crazyflie-lab-config/launch.sh sut     (crazyflie_server + Lighthouse/mocap)
  2. source ~/crazyswarm2_ws/install/setup.bash
  3. python3 sut_waypoints_crazyswarm.py

RUNNING IT (simulation -- no hardware, no radio)
    [term 1]$ ~/crazyflie-lab-config/launch.sh sut backend:=sim rviz:=True
    [term 2]$ python3 sut_waypoints_crazyswarm.py --ros-args -p use_sim_time:=True

  `sut` makes launch.sh load crazyflies_sut.yaml -- the eight drones on their
  pads, with the odom topic on. Without it you get the five-drone flight_show
  config and the show refuses to start.

  use_sim_time is not optional: crazyflie_sim runs its own /clock, and it is
  how the script knows it is in simulation (--sim forces it). In simulation
  positions and attitudes come from TF (world -> cfX) because crazyflie_sim
  publishes no pose topic, and the pre-flight checklist prompt is skipped.
  Everything else -- the checks, the watchdog, the logs -- is the same code.

  Options (before --ros-args):
    --waypoints DIR   fly the CSVs in DIR instead of ./waypoints
    --onboard         upload the show to the drones and let them fly it from
                      their own memory -- see ONBOARD MODE
    --no-log          do not write the flight logs (they are ON by default)
    --sim             force simulation mode

THE WAYPOINT FILES
  waypoints/pad<k>.csv, one per PAD, not per drone.
      time,x,y,z,phase
  `time` is when the drone must arrive at the row, in seconds after takeoff
  has finished; the leg into a row lasts time[k] - time[k-1], the first leg
  starting from the takeoff hover at t = 0. `phase` names that leg and is what
  the log records as the flight phase. All files must share the same time and
  phase columns, row for row: the drones fly them as one swarm, every drone
  starting every leg together. See generate_sut_waypoints.py.

  The Hybrid-Munkres-PSO-QL plan of the MATLAB planner
  (hybrid_munkres_pso_ql_V1_SU_with_MunkresPso.m) is turned into the same
  files by hybrid_sut_waypoints.py, in waypoints_hybrid/. Its pads are not
  the generator's, so set the drones down where that script prints, and in
  simulation start the server with `launch.sh sut_hybrid`:
      python3 hybrid_sut_waypoints.py
      python3 sut_waypoints_crazyswarm.py --waypoints waypoints_hybrid

WHICH DRONE FLIES WHICH FILE
  Decided at startup from where the drones are standing, so they can be set
  down on the pads in any order. Each file's first waypoint is straight above
  its pad; every drone is paired with the file whose first waypoint is
  nearest to its measured position (match_start_slots -- a full assignment,
  so two drones can never be handed the same pad), and the pairing is printed
  before the checklist prompt. Names in crazyflies_sut.yaml, and the order of
  its initial_position lines, play no part in it.

  Each drone takes off straight up from wherever it is actually standing, and
  the first leg flies it from there to its pad's first waypoint. A drone more
  than START_TOLERANCE from the pad it was given -- one set down between pads,
  or two on top of one pad -- gets a printed warning, not an abort: the
  clearance check is run from the MEASURED start positions, so a misplaced
  drone that would cut across another is refused on that, and one that would
  not is allowed to fly.

ONBOARD MODE (--onboard)
  By default this PC sends every drone a goTo at the start of every leg, so
  the show needs the PC and the radio the whole time: if the script dies or a
  drone's radio drops, that drone finishes the leg it is on and then hovers
  there while the others carry on. With --onboard each drone is given its
  whole path before takeoff instead, as a trajectory in its own memory
  (crazyflie_py's Trajectory, one piece per CSV row), and after one start
  command it flies the show on its own clock, PC or no PC.

  It is the same flight: each piece is exactly the polynomial goTo would plan
  for that leg (leg_piece), so every pre-flight check above holds unchanged.
  What changes is when the commands go out:
    - on the ground, before the checklist prompt: the trajectories are built
      from where the drones stand and uploaded, one per drone. A drone holds
      TRAJECTORY_MAX_PIECES pieces (31), so the files may have at most that
      many rows.
    - after the prompt: if any drone has moved more than START_RECHECK since
      its trajectory was built, the show is refused (nothing is armed yet).
    - after takeoff: one start command per drone, unicast so every drone
      acknowledges it, then nothing until the landing.
  The PC still sends takeoff, start and land, and still runs the watchdog and
  writes the logs over the radio. A land command overrides a running
  trajectory, so every in-flight abort works as in goTo mode.

  One extra in-flight check: a drone further than TRACKING_ABORT from the last
  TRACKING_LAG seconds of its planned path lands everyone -- it missed its
  start command, or lost its trajectory. (goTo mode logs the same number in
  track_err but does not act on it.)

  If the radio is lost: a drone with an onboard trajectory flies the rest of
  the show and then holds its last waypoint, over its pad, until it is told to
  land or its battery runs down -- nothing on board lands it. Once the link is
  back, land them from any terminal with
      ros2 service call /all/land crazyflie_interfaces/srv/Land \\
          "{height: 0.04, duration: {sec: 2}}"
  and keep a hand on the kill switch as always.

  In simulation, --onboard needs the crazyflie_sim fix in crazyflie_sil.py
  (startTrajectory) from 2026-12-06: the firmware bindings installed since
  2025-12 take two more arguments, and without it the simulator crashes at
  the start command.

SAFETY (see CRAZYFLIE_LAB_SAFETY_FA.md) -- every flight, not just the first:
  - The show is refused before takeoff if: the number of pad files is not the
    number of drones; the files disagree on time or phase; any waypoint leaves
    SAFE_BOUNDS, is above MAX_FLIGHT_HEIGHT or below MIN_WAYPOINT_HEIGHT; any
    leg would need a top speed above MAX_PEAK_SPEED; or any two drones would
    pass closer than MIN_SEPARATION at any point of the plan, takeoff included.
  - In flight the watchdog lands everyone if a drone leaves SAFE_BOUNDS, if
    two drones come within SEPARATION_ABORT, or if a pose goes stale -- and,
    with --onboard, if a drone falls off its trajectory (TRACKING_ABORT).
  - CONFIRM the Lighthouse/mocap world origin and axes line up with
    SAFE_BOUNDS and with the waypoint files.
  - Eight drones on one or two radios is a lot of traffic. If poses arrive
    late the staleness watchdog will say so; spread the drones over more
    radios/channels rather than raising POSE_TIMEOUT.
  - Keep a hand on the joystick/kill switch anyway.

LOGS
  results/results_<timestamp>/
      sut_log_<timestamp>_<cfname>.csv   one row per drone per watchdog tick
      run_info.json                      config, mode (goto/onboard), drone ->
                                         pad pairing, plan, outcome, each
                                         drone's worst track_err
      waypoints/pad<k>.csv               the exact files that were flown
  Columns of the per-drone log:
      time          ROS clock, s (sim time in simulation)
      t_show        s since the takeoff command
      phase         flight phase: preflight, takeoff, a CSV phase, landing,
                    emergency or interrupted
      pad           the pad file this drone was given (e.g. pad3)
      step          index of the CSV row being flown to (-1 outside the CSV)
      target_x/y/z  the waypoint that leg is flying to (blank outside the CSV)
      x, y, z       measured position, m
      vx, vy, vz    velocity, m/s
      vel_source    'odom' -- the onboard state estimate from /cfX/odom; or
                    'diff' -- differenced from consecutive poses. odom is used
                    whenever it is fresh; crazyflies_sut.yaml turns it on, giving
                    the estimator's velocity (see VELOCITY below)
      qx..qw        attitude quaternion (world frame)
      roll, pitch, yaw   the same attitude in degrees (ZYX / yaw-pitch-roll)
      pose_age      s between this tick and the pose it used
      battery       V, from /cfX/status when it is published (blank in sim)
      plan_x/y/z    where the plan had the drone at the moment the pose was
                    measured (blank outside the CSV rows), so x - plan_x is
                    the tracking error with no allowance for lag
      track_err     m, distance from the pose to the nearest point of the
                    planned path over the TRACKING_LAG s before it -- the
                    number TRACKING_ABORT is held against in onboard mode

VELOCITY
  The /cfX/pose topic carries position and attitude but not velocity. For the
  onboard estimator's velocity the odom topic has to be on, as it is in
  ~/crazyflie-lab-config/crazyflies_sut.yaml:
      all:
        firmware_logging:
          enabled: true
          default_topics:
            pose:   {frequency: 20}
            odom:   {frequency: 10}
            status: {frequency: 1}
  Without it (and always in simulation) velocity is the difference of two
  consecutive poses, which is noisier but needs nothing extra on the radio.
"""
import csv
import json
import math
import os
import shutil
import sys
from collections import namedtuple
from datetime import datetime
from itertools import permutations

import numpy as np
from crazyflie_py import Crazyswarm
from crazyflie_py.uav_trajectory import Polynomial4D, Trajectory

# ---------------------------------------------------------------------------
# CONFIG -- verify every value here against the real cage before flying.
# ---------------------------------------------------------------------------

# The cage, as in ../flight_show. A drone that leaves it in flight is
# emergency-landed by the watchdog.
SAFE_BOUNDS = {'x_min': -1.5, 'x_max': 1.5,
               'y_min': -1.5, 'y_max': 1.5,
               'z_min': 0.00, 'z_max': 1.50}

# No waypoint may be above this (it is the plan's ceiling, below the cage roof
# z_max, which is what the in-flight watchdog uses) or below the floor margin.
MAX_FLIGHT_HEIGHT = 1.20
MIN_WAYPOINT_HEIGHT = 0.30  # m, keeps waypoints out of ground effect

N_DRONES = 8            # the show wants exactly this many

TAKEOFF_HEIGHT = 0.5    # m, absolute hover height right after takeoff
LAND_HEIGHT = 0.04      # m, land() target -- a few cm above the floor
TAKEOFF_TIME = 2.0      # s
LAND_TIME = 2.0         # s
LAND_STAGGER = 0.3      # s, delay between each drone's landing
EMERGENCY_LAND_TIME = 1.5   # s, faster descent when the watchdog trips

START_TOLERANCE = 0.25  # m, warn if a drone stands further than this from the
                        # pad it is paired with. A warning, NOT an abort --
                        # see WHICH DRONE FLIES WHICH FILE in the docstring.

MIN_SEPARATION = 0.18   # m, refuse to fly if any planned path gets closer,
                        # measured with vertical gaps scaled down by
                        # DOWNWASH_Z_SCALE
DOWNWASH_Z_SCALE = 2.0  # the plan's clearance is taken on an ellipsoid: a
                        # vertical gap counts for 1/2 of the same horizontal
                        # gap, because a drone above another blows down on it.
                        # The tilted letters put some drones partly above
                        # others; this keeps that from passing as clearance.
                        # Same value as in generate_sut_waypoints.py. The
                        # in-flight SEPARATION_ABORT stays a plain distance.
SEPARATION_ABORT = 0.16 # m, land everyone if two drones actually get this close
MAX_PEAK_SPEED = 1.0    # m/s, refuse a leg whose goTo would peak faster.
GOTO_PEAK_FACTOR = 35.0 / 16.0  # goTo's top speed / the leg's average speed
                                # (the 7th-order rest-to-rest polynomial)
GOTO_SMOOTH = np.array([0.0, 0.0, 0.0, 0.0, 35.0, -84.0, 70.0, -20.0])
                        # that polynomial, s(u) = 35u^4 - 84u^5 + 70u^6 - 20u^7
                        # for u in [0, 1]: the firmware's goTo from rest to rest

# --- Onboard mode (--onboard), see ONBOARD MODE in the docstring ----------
TRAJECTORY_ID = 0       # trajectory slot the show is uploaded to on each drone
TRAJECTORY_MAX_PIECES = 4096 // 132     # the firmware's 4096-byte trajectory
                                        # memory / 132 bytes a piece = 31 rows
START_RECHECK = 0.05    # m, refuse to take off if a drone has moved this far
                        # since its trajectory was built from where it stood
TRACKING_LAG = 1.0      # s, a drone may run this far behind its planned path
                        # without it counting as tracking error. Real drones
                        # here trail it by 0.5-0.6 s (2026-10-08 hardware logs);
                        # allowing for that, the worst was 9 cm off the path.
TRACKING_ABORT = 0.3   # m, onboard mode: land everyone if a drone is this far
                        # from the last TRACKING_LAG s of its planned path --
                        # it missed the start command or lost its trajectory.
                        # goTo mode only logs the same number (track_err).

SIM_WORLD_FRAME = 'world'   # sim only: TF parent frame the simulator broadcasts

ENABLE_LOGGING = True   # write the flight logs. --no-log turns it off for a run.
LOG_RATE_HZ = 20.0      # watchdog poll / log rate (the pose topic is 20 Hz)
POSE_TIMEOUT = 30.0      # s, land everyone if a drone's pose stops arriving.
                        # Set to None to disable (not recommended).
ODOM_TIMEOUT = 0.5      # s, an odom message older than this is not used for
                        # velocity -- the log falls back to differencing poses

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WAYPOINT_DIR = os.path.join(HERE, 'waypoints')

# ---------------------------------------------------------------------------
# The plan
# ---------------------------------------------------------------------------

# One command for the whole swarm: `targets` is an (n, 3) array of absolute
# world positions, one row per drone, in the same order as the `cfs` list.
Step = namedtuple('Step', 'label targets duration')

_timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

# Anchored to __file__ so the logs land here however the script is launched,
# and created only once the monitor starts, so an aborted pre-flight leaves no
# empty folder behind.
RESULTS_ROOT = os.path.join(HERE, 'results')
_results_dir = os.path.join(RESULTS_ROOT, f'results_{_timestamp}')


def read_waypoint_file(path):
    """Rows of (time, x, y, z, phase) from one drone's CSV."""
    rows = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        missing = {'time', 'x', 'y', 'z', 'phase'} - set(reader.fieldnames or [])
        if missing:
            raise SystemExit(f'ABORT: {path} has no column(s) {sorted(missing)} -- '
                             'expected time,x,y,z,phase')
        for k, r in enumerate(reader, 2):
            try:
                rows.append((float(r['time']), float(r['x']), float(r['y']),
                             float(r['z']), (r['phase'] or '').strip()))
            except (TypeError, ValueError):
                raise SystemExit(f'ABORT: {path} line {k} is not numbers: {r}')
    if not rows:
        raise SystemExit(f'ABORT: {path} has no waypoints')
    return rows


def _natural_key(name):
    """Sort pad2 before pad10."""
    digits = ''.join(c for c in name if c.isdigit())
    return (name.rstrip('0123456789'), int(digits) if digits else -1, name)


def load_waypoints(waypoint_dir, n):
    """Read every pad's CSV and turn them into one list of swarm Steps.

    Refuses the show unless there are exactly n files and they all agree on
    time and phase row for row. Returns (steps, pads, files): the targets in
    each Step are in `pads` order -- one row per FILE, not yet per drone; see
    assign_pads -- and files maps each pad name to the path it was read from.
    """
    if not os.path.isdir(waypoint_dir):
        raise SystemExit(f'ABORT: no waypoint directory {waypoint_dir} -- run '
                         'generate_sut_waypoints.py first')
    files = {os.path.splitext(f)[0]: os.path.join(waypoint_dir, f)
             for f in os.listdir(waypoint_dir) if f.lower().endswith('.csv')}
    pads = sorted(files, key=_natural_key)
    if len(pads) != n:
        raise SystemExit(f'ABORT: {n} drones but {len(pads)} waypoint files in '
                         f'{waypoint_dir} ({", ".join(pads) or "none"}) -- every '
                         'drone needs a pad and every pad a drone. Stale files from '
                         'an older layout? Delete them and re-run the generator.')

    data = {p: read_waypoint_file(files[p]) for p in pads}
    ref_name = pads[0]
    ref = data[ref_name]
    for p in pads[1:]:
        rows = data[p]
        if len(rows) != len(ref):
            raise SystemExit(f'ABORT: {p}.csv has {len(rows)} rows, '
                             f'{ref_name}.csv has {len(ref)}')
        for k, (a, b) in enumerate(zip(ref, rows)):
            if abs(a[0] - b[0]) > 1e-6 or a[4] != b[4]:
                raise SystemExit(f'ABORT: row {k + 1} differs between {ref_name}.csv '
                                 f'(t={a[0]}, {a[4]}) and {p}.csv (t={b[0]}, '
                                 f'{b[4]}) -- the swarm flies every leg together, so '
                                 'time and phase must match in every file')

    steps = []
    prev_t = 0.0
    for k, row in enumerate(ref):
        t, phase = row[0], row[4]
        duration = t - prev_t
        if duration <= 0:
            raise SystemExit(f'ABORT: row {k + 1} (t={t}) is not after the row before '
                             f'it (t={prev_t}) -- times must increase, starting > 0')
        targets = np.array([data[p][k][1:4] for p in pads], dtype=float)
        steps.append(Step(phase, targets, duration))
        prev_t = t
    return steps, pads, {p: files[p] for p in pads}


def match_start_slots(measured_xy, declared_xy):
    """Work out which pad each drone is actually standing on.

    As in ../flight_show: slots[i] is the index of the pad matched to drone i.
    It is a full assignment rather than a per-drone nearest lookup, because
    two drones can both be closest to the same pad -- two set down beside
    each other -- and picking each drone's nearest independently would hand
    that pad to both. Every pairing is tried and the one with the smallest
    worst offset wins, ties broken on the total, which gives each drone its
    nearest pad whenever the pads can be shared out that way at all.
    """
    cost = np.linalg.norm(np.asarray(measured_xy, dtype=float)[:, None, :]
                          - np.asarray(declared_xy, dtype=float)[None, :, :], axis=-1)
    n = len(cost)
    if n <= 8:      # 8! = 40320 pairings, well under a second
        return list(min(permutations(range(n)),
                        key=lambda p: (max(cost[i, p[i]] for i in range(n)),
                                       sum(cost[i, p[i]] for i in range(n)))))

    # Too many drones to enumerate: take the closest drone/pad pair, then the
    # closest of what is left, and so on.
    slots = [-1] * n
    taken = set()
    for i, j in sorted(np.ndindex(cost.shape), key=lambda ij: cost[ij]):
        if slots[i] == -1 and j not in taken:
            slots[i] = j
            taken.add(j)
    return slots


def assign_pads(steps, pads, names, measured):
    """Give every drone the pad file it is standing on.

    Returns (steps, drone_pads): the same Steps with their targets reordered
    into drone order, and drone_pads[i] the pad name drone i was given.
    """
    starts = steps[0].targets[:, :2]
    slots = match_start_slots(measured[:, :2], starts)
    drone_pads = [pads[j] for j in slots]

    print('Pairing (each drone flies the file of the pad it stands on):')
    bad = []
    for i, (name, j) in enumerate(zip(names, slots)):
        off = np.linalg.norm(measured[i, :2] - starts[j])
        print(f'  {name}: measured ({measured[i, 0]:+.2f}, {measured[i, 1]:+.2f}, '
              f'{measured[i, 2]:.2f})  -> {pads[j]} ({starts[j, 0]:+.2f}, '
              f'{starts[j, 1]:+.2f})  off {off:.2f} m')
        if off > START_TOLERANCE:
            bad.append(f'{name} ({off:.2f} m from {pads[j]})')
    if bad:
        print(f'  NOTE: {", ".join(bad)} -- further than START_TOLERANCE='
              f'{START_TOLERANCE} m from the pad it was given. Is a drone between '
              'pads, or two on one? The clearance check below is run from the '
              'measured positions, so the show is only refused if that matters; '
              'if the offsets are a surprise, fix the placement before the '
              'checklist prompt.')
    steps = [Step(s.label, s.targets[slots], s.duration) for s in steps]
    return steps, drone_pads


# ---------------------------------------------------------------------------
# Pre-flight checks -- run on the plan itself, before anything takes off.
# ---------------------------------------------------------------------------

def path_clearance(a, b, steps=40):
    """Smallest distance between any two drones while moving from a to b.

    goTo flies a smooth polynomial along a straight line, with the same time
    profile for every drone when the durations match, so sampling the linear
    interpolation is the right model of a synchronised leg. z is divided by
    DOWNWASH_Z_SCALE first, so this is the ellipsoid clearance.
    """
    if len(a) < 2:
        return float('inf')
    squash = np.array([1.0, 1.0, DOWNWASH_Z_SCALE])
    a, b = np.asarray(a, dtype=float) / squash, np.asarray(b, dtype=float) / squash
    worst = float('inf')
    for k in range(steps + 1):
        pts = a + (b - a) * (k / steps)
        d = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=-1)
        d[np.triu_indices(len(pts))] = np.inf     # ignore self- and duplicate pairs
        worst = min(worst, d.min())
    return worst


def check_clearance(steps, ground, takeoff_targets):
    """Sample every leg of the plan, takeoff included, for the tightest squeeze."""
    waypoints = [ground, takeoff_targets] + [s.targets for s in steps]
    labels = ['ground', 'takeoff'] + [f'{s.label} (row {k + 1})' for k, s in enumerate(steps)]

    worst, worst_where = float('inf'), ''
    for i in range(len(waypoints) - 1):
        d = path_clearance(waypoints[i], waypoints[i + 1])
        if d < worst:
            worst, worst_where = d, f'{labels[i]} -> {labels[i + 1]}'

    ok = worst >= MIN_SEPARATION
    print(f'Clearance check: tightest separation {worst:.2f} m (vertical gaps '
          f'counted 1/{DOWNWASH_Z_SCALE:g}) '
          f'(during {worst_where}), limit {MIN_SEPARATION:.2f} m -- '
          f'{"OK" if ok else "TOO CLOSE"}')
    return ok


def check_bounds(steps):
    """Verify every waypoint is inside SAFE_BOUNDS and between the height limits."""
    roof = SAFE_BOUNDS['z_max']
    ceiling = min(roof, MAX_FLIGHT_HEIGHT)
    floor = max(SAFE_BOUNDS['z_min'], MIN_WAYPOINT_HEIGHT)
    targets = np.vstack([s.targets for s in steps])
    lo, hi = targets.min(axis=0), targets.max(axis=0)
    print(f'Bounds check: plan spans x [{lo[0]:+.2f}, {hi[0]:+.2f}] '
          f'y [{lo[1]:+.2f}, {hi[1]:+.2f}] z [{lo[2]:.2f}, {hi[2]:.2f}]')
    print(f'              limit x [{SAFE_BOUNDS["x_min"]:+.2f}, {SAFE_BOUNDS["x_max"]:+.2f}] '
          f'y [{SAFE_BOUNDS["y_min"]:+.2f}, {SAFE_BOUNDS["y_max"]:+.2f}] '
          f'z [{floor:.2f}, {ceiling:.2f}]')
    ok = (lo[0] >= SAFE_BOUNDS['x_min'] and hi[0] <= SAFE_BOUNDS['x_max'] and
          lo[1] >= SAFE_BOUNDS['y_min'] and hi[1] <= SAFE_BOUNDS['y_max'] and
          lo[2] >= floor and hi[2] <= ceiling)
    print('              fits.' if ok else
          '              DOES NOT FIT -- move or shrink the letters in '
          'generate_sut_waypoints.py (LETTER_CENTRE, LETTER_HEIGHT, LETTER_TILT, SHOW_HEIGHT).')
    return ok


def check_speed(steps, takeoff_targets, names):
    """Refuse any leg whose goTo would have to peak faster than MAX_PEAK_SPEED."""
    prev = takeoff_targets
    worst, worst_where = 0.0, ''
    for k, s in enumerate(steps):
        dist = np.linalg.norm(s.targets - prev, axis=1)
        peak = GOTO_PEAK_FACTOR * dist / s.duration
        i = int(np.argmax(peak))
        if peak[i] > worst:
            worst, worst_where = peak[i], (f'{names[i]} on {s.label} (row {k + 1}): '
                                           f'{dist[i]:.2f} m in {s.duration:.1f} s')
        prev = s.targets
    ok = worst <= MAX_PEAK_SPEED
    print(f'Speed check: fastest leg peaks at {worst:.2f} m/s ({worst_where}), '
          f'limit {MAX_PEAK_SPEED:.2f} m/s -- {"OK" if ok else "TOO FAST"}')
    return ok


# ---------------------------------------------------------------------------
# Onboard trajectories -- the same legs, flown from each drone's own memory
# ---------------------------------------------------------------------------

def leg_position(a, b, duration, t):
    """Where a goTo from a to b, started t seconds ago, has got to."""
    u = min(max(t / duration, 0.0), 1.0)
    return a + (b - a) * np.polyval(GOTO_SMOOTH[::-1], u)


def leg_piece(a, b, duration):
    """One trajectory piece that flies exactly the polynomial goTo(b) would
    plan from rest at a -- so an uploaded show is the goTo show, and every
    pre-flight check above holds for it unchanged."""
    s = GOTO_SMOOTH / duration ** np.arange(8)
    axes = [np.r_[a[k], np.zeros(7)] + (b[k] - a[k]) * s for k in range(3)]
    return Polynomial4D(duration, *axes, np.zeros(8))     # yaw 0, as goTo uses


def build_trajectories(steps, takeoff_targets):
    """One Trajectory per drone, from its takeoff hover through every row."""
    trajs = []
    for i in range(len(takeoff_targets)):
        traj = Trajectory()
        traj.polynomials = []
        prev = takeoff_targets[i]
        for s in steps:
            traj.polynomials.append(leg_piece(prev, s.targets[i], s.duration))
            prev = s.targets[i]
        traj.duration = sum(s.duration for s in steps)
        trajs.append(traj)
    return trajs


# ---------------------------------------------------------------------------
# State: position, attitude, velocity
# ---------------------------------------------------------------------------

def quat_to_euler_deg(qx, qy, qz, qw):
    """Roll, pitch, yaw in degrees (ZYX convention) from a unit quaternion."""
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class StateSource:
    """Where drone states come from: the pose/odom topics, or TF in simulation.

    On hardware crazyflie_server publishes /cfX/pose (position + attitude) and,
    if enabled in crazyflies.yaml, /cfX/odom (adds the estimator's velocity).
    crazyflie_sim publishes neither -- it only broadcasts TF -- so in sim the
    position and attitude are read out of the TF tree and velocity is always
    differenced. Everything downstream (pre-flight checks, watchdog, logging)
    is identical either way.
    """

    def __init__(self, node, cfs, names, sim=False, world_frame=SIM_WORLD_FRAME):
        self.node = node
        self.cfs = cfs
        self.names = names
        self.sim = sim
        self.world_frame = world_frame
        self._odom = {}             # name -> (velocity, stamp)
        self._last = {}             # name -> (position, stamp) used for differencing
        self._vel = {}              # name -> last differenced velocity
        if sim:
            from rclpy.time import Time
            from tf2_ros.buffer import Buffer
            from tf2_ros.transform_listener import TransformListener
            self._zero_time = Time()
            self._buffer = Buffer()
            self._listener = TransformListener(self._buffer, node)
        else:
            try:
                from nav_msgs.msg import Odometry
            except ImportError:
                Odometry = None
            self._subs = []
            if Odometry is not None:
                for name in names:
                    self._subs.append(node.create_subscription(
                        Odometry, f'/{name}/odom',
                        lambda msg, name=name: self._on_odom(name, msg), 10))

    def _on_odom(self, name, msg):
        v = msg.twist.twist.linear
        self._odom[name] = ([v.x, v.y, v.z],
                            msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)

    def has_odom(self):
        return bool(self._odom)

    def _read_pose(self, cf, name):
        """Return (position, quaternion xyzw, stamp_seconds), or Nones if never seen."""
        if self.sim:
            try:
                tr = self._buffer.lookup_transform(self.world_frame, name, self._zero_time)
            except Exception:
                return None, None, None     # frame not published (yet)
            t, q = tr.transform.translation, tr.transform.rotation
            return ([t.x, t.y, t.z], [q.x, q.y, q.z, q.w],
                    tr.header.stamp.sec + tr.header.stamp.nanosec / 1e9)
        if not cf.poseStamped:
            return None, None, None
        q = cf.pose['orientation']
        return (list(cf.position), [q.x, q.y, q.z, q.w],
                cf.poseStamped['timestamp_sec'] + cf.poseStamped['timestamp_nsec'] / 1e9)

    def _velocity(self, name, pos, stamp, now):
        """Estimator velocity from odom when fresh, else differenced poses."""
        odom = self._odom.get(name)
        # Keep the differencing history current either way, so a dropped odom
        # stream falls back to a sensible number straight away.
        last = self._last.get(name)
        if last is None or stamp > last[1]:
            if last is not None:
                dt = stamp - last[1]
                self._vel[name] = [(p - q) / dt for p, q in zip(pos, last[0])]
            self._last[name] = (pos, stamp)
        if odom is not None and abs(now - odom[1]) <= ODOM_TIMEOUT:
            return odom[0], 'odom'
        if name in self._vel:
            return self._vel[name], 'diff'
        return [float('nan')] * 3, 'none'

    def read(self, now=None):
        """Every drone's state, in row order. Each entry is a dict, or None if
        that drone has never been seen."""
        out = []
        for cf, name in zip(self.cfs, self.names):
            pos, quat, stamp = self._read_pose(cf, name)
            if pos is None:
                out.append(None)
                continue
            state = {'pos': pos, 'quat': quat, 'stamp': stamp}
            if now is not None:
                state['vel'], state['vel_source'] = self._velocity(name, pos, stamp, now)
            out.append(state)
        return out

    def ready(self):
        """True once every drone has produced at least one measurement."""
        return all(s is not None for s in self.read())

    def describe(self):
        return (f'TF ({self.world_frame} -> cfX), simulation'
                if self.sim else '/cfX/pose (+ /cfX/odom for velocity, if enabled)')


class FlightMonitor:
    """Polls every drone's state: logs it, and trips if anything looks unsafe."""

    LOG_COLUMNS = ['time', 't_show', 'phase', 'pad', 'step', 'target_x', 'target_y', 'target_z',
                   'x', 'y', 'z', 'vx', 'vy', 'vz', 'vel_source',
                   'qx', 'qy', 'qz', 'qw', 'roll', 'pitch', 'yaw',
                   'pose_age', 'battery', 'plan_x', 'plan_y', 'plan_z', 'track_err']

    def __init__(self, timeHelper, source):
        self.timeHelper = timeHelper
        self.source = source
        self.names = source.names
        self.label = 'preflight'
        self.pads = [''] * len(self.names)  # pad file each drone flies, once assigned
        self.step_index = -1
        self.targets = None         # (n, 3) waypoint of the current leg, or None
        self.t0 = None              # time of the takeoff command
        self.legs = []              # (t_begin, start (n, 3), end (n, 3), duration)
        self.track_abort = False    # trip on TRACKING_ABORT (onboard mode only)
        self.worst_track = np.zeros(len(self.names))
        self.tripped = False
        self.reason = ''
        self.rows_written = 0
        self._files = []
        self._writers = []

    def set_phase(self, label, step_index=-1, targets=None):
        """Name what the swarm is doing. Outside the CSV rows (step_index -1:
        takeoff, landing, emergency) there is no planned path, so the
        tracking check stops."""
        self.label = label
        self.step_index = step_index
        self.targets = targets
        if step_index < 0:
            self.legs = []

    def add_leg(self, t_begin, start, end, duration):
        """Record a leg of the plan: every drone flies start -> end over
        `duration` from t_begin, along goTo's polynomial."""
        self.legs.append((t_begin, start, end, duration))

    def _planned(self, i, t):
        """Where drone i should have been at time t, or None before the plan."""
        leg = None
        for candidate in self.legs:
            if candidate[0] > t:
                break
            leg = candidate
        if leg is None:
            return None
        t_begin, start, end, duration = leg
        return leg_position(start[i], end[i], duration, t - t_begin)

    def _tracking(self, i, pos, stamp):
        """(planned position at the pose's own time, distance from the pose to
        the last TRACKING_LAG s of the planned path), or Nones without a plan.

        Taken at the pose's stamp, not now, so a late pose is held against
        where the drone was meant to be when it was measured, not where it is
        meant to be by the time the pose arrives."""
        if not self.legs:
            return None, None
        planned = self._planned(i, stamp)
        errs = [np.linalg.norm(pos - p) for p in
                (self._planned(i, stamp - lag) for lag in np.linspace(0.0, TRACKING_LAG, 21))
                if p is not None]
        return planned, (min(errs) if errs else None)

    def start(self):
        """Open the CSVs, if logging is on. The watchdog does not depend on it."""
        if not ENABLE_LOGGING:
            print('Flight logging is OFF (--no-log).')
            return
        os.makedirs(_results_dir, exist_ok=True)
        for name in self.names:
            path = os.path.join(_results_dir, f'sut_log_{_timestamp}_{name}.csv')
            f = open(path, 'w', newline='')
            w = csv.writer(f)
            w.writerow(self.LOG_COLUMNS)
            self._files.append(f)
            self._writers.append(w)
        print(f'Logging to {_results_dir}/sut_log_{_timestamp}_<name>.csv')

    def _trip(self, reason):
        if not self.tripped:
            self.tripped = True
            self.reason = reason
            print(f'!! {reason} -- EMERGENCY LANDING ALL')

    def _write(self, now, states, tracking):
        if not self._writers:
            return
        t_show = '' if self.t0 is None else f'{now - self.t0:.3f}'

        def fmt(v, digits=3):
            return '' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.{digits}f}'

        for i, (w, s, cf) in enumerate(zip(self._writers, states, self.source.cfs)):
            target = (['', '', ''] if self.targets is None
                      else [f'{v:.3f}' for v in self.targets[i]])
            roll, pitch, yaw = quat_to_euler_deg(*s['quat'])
            battery = getattr(cf, 'status', None) or {}
            planned, err = tracking[i]
            plan = ['', '', ''] if planned is None else [f'{v:.3f}' for v in planned]
            w.writerow([f'{now:.3f}', t_show, self.label, self.pads[i],
                        self.step_index, *target,
                        *(fmt(v) for v in s['pos']),
                        *(fmt(v) for v in s['vel']), s['vel_source'],
                        *(fmt(v, 4) for v in s['quat']),
                        fmt(roll, 2), fmt(pitch, 2), fmt(yaw, 2),
                        fmt(now - s['stamp']), fmt(battery.get('battery'), 2),
                        *plan, fmt(err)])
        self.rows_written += 1

    def poll(self):
        """Read every drone's state once. Returns False if the show must stop."""
        now = self.timeHelper.time()
        states = self.source.read(now)

        lost = [n for n, s in zip(self.names, states) if s is None]
        if lost:
            self._trip(f'no position for {", ".join(lost)}')
            return False
        positions = np.array([s['pos'] for s in states], dtype=float)

        tracking = [self._tracking(i, positions[i], s['stamp']) for i, s in enumerate(states)]
        self._write(now, states, tracking)

        for i, (name, (_, err)) in enumerate(zip(self.names, tracking)):
            if err is None:
                continue
            self.worst_track[i] = max(self.worst_track[i], err)
            if self.track_abort and err > TRACKING_ABORT:
                self._trip(f'{name} is {err:.2f} m off its trajectory (limit '
                           f'{TRACKING_ABORT:.2f} m) -- did it miss the start command, '
                           'or lose its trajectory?')

        for name, (x, y, z) in zip(self.names, positions):
            if (x < SAFE_BOUNDS['x_min'] or x > SAFE_BOUNDS['x_max'] or
                    y < SAFE_BOUNDS['y_min'] or y > SAFE_BOUNDS['y_max'] or
                    z > SAFE_BOUNDS['z_max']):
                # z_min is deliberately not a trip: drones are below it on the
                # ground, during takeoff and all through the landing.
                self._trip(f'{name} left the safe area '
                           f'(x={x:.2f}, y={y:.2f}, z={z:.2f})')

        if len(positions) > 1:
            d = np.linalg.norm(positions[:, None, :] - positions[None, :, :], axis=-1)
            d[np.triu_indices(len(positions))] = np.inf
            i, j = np.unravel_index(np.argmin(d), d.shape)
            if d[i, j] < SEPARATION_ABORT:
                self._trip(f'{self.names[i]} and {self.names[j]} are '
                           f'{d[i, j]:.2f} m apart (limit {SEPARATION_ABORT:.2f} m)')

        if POSE_TIMEOUT is not None:
            for name, s in zip(self.names, states):
                age = now - s['stamp']
                if abs(age) > 1e5:
                    # Not a tracking failure: the pose stamps and this script
                    # are on different clocks.
                    self._trip(f'{name}: pose timestamps are {age:.0f} s away from '
                               'the script clock -- in simulation run with '
                               '--ros-args -p use_sim_time:=True')
                elif age > POSE_TIMEOUT:
                    self._trip(f'{name} lost tracking (pose is {age:.1f} s old)')

        return not self.tripped

    def close(self):
        for f in self._files:
            f.close()


def safe_sleep(timeHelper, monitor, duration):
    """Sleep while polling the watchdog. Returns False if the show must stop.

    The final nap is clipped to the deadline, so the legs do not drift late by
    up to one poll period each.
    """
    end = timeHelper.time() + duration
    while True:
        if timeHelper.isShutdown():
            monitor._trip('ROS shutdown requested')
            return False
        remaining = end - timeHelper.time()
        if remaining <= 0:
            return True
        if not monitor.poll():
            return False
        timeHelper.sleep(min(1.0 / LOG_RATE_HZ, remaining))


def land_all(allcfs, timeHelper, monitor, duration):
    """Land everyone at once. Keeps logging through the descent, but nothing
    it sees can stop the landing."""
    allcfs.land(targetHeight=LAND_HEIGHT, duration=duration)
    end = timeHelper.time() + duration + 1.0
    while timeHelper.time() < end and not timeHelper.isShutdown():
        try:
            monitor.poll()
        except Exception:
            pass
        timeHelper.sleep(1.0 / LOG_RATE_HZ)
    try:
        allcfs.arm(False)
    except Exception:
        pass        # brushed Crazyflies (cf21) have no arming service


def write_run_info(info):
    if not ENABLE_LOGGING or not os.path.isdir(_results_dir):
        return
    with open(os.path.join(_results_dir, 'run_info.json'), 'w') as f:
        json.dump(info, f, indent=2, default=lambda o: o.tolist()
                  if isinstance(o, np.ndarray) else str(o))


def copy_waypoints(files):
    if not ENABLE_LOGGING or not os.path.isdir(_results_dir):
        return
    dest = os.path.join(_results_dir, 'waypoints')
    os.makedirs(dest, exist_ok=True)
    for path in files.values():
        shutil.copy2(path, dest)


def _arg_value(flag, default):
    """Value after `flag` on the command line (before --ros-args), or default."""
    argv = sys.argv[:sys.argv.index('--ros-args')] if '--ros-args' in sys.argv else sys.argv
    if flag in argv:
        k = argv.index(flag)
        if k + 1 >= len(argv):
            raise SystemExit(f'{flag} needs a value')
        return argv[k + 1]
    return default


# ---------------------------------------------------------------------------

def main():
    global ENABLE_LOGGING
    if '--no-log' in sys.argv:
        ENABLE_LOGGING = False
    onboard = '--onboard' in sys.argv
    waypoint_dir = os.path.abspath(_arg_value('--waypoints', DEFAULT_WAYPOINT_DIR))

    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    allcfs = swarm.allcfs

    if not allcfs.crazyflies:
        raise SystemExit('ABORT: no Crazyflies found. Is crazyflie_server running '
                         '(launch.sh sut) and are the robots enabled in crazyflies_sut.yaml?')

    sim = '--sim' in sys.argv or bool(allcfs.get_parameter('use_sim_time').value)
    if sim:
        print('Simulation detected (use_sim_time is set).')

    # Name order, so cf1 lands first and the logs and the CSVs line up.
    cfs = sorted(allcfs.crazyflies, key=lambda cf: (len(cf.prefix), cf.prefix))
    names = [cf.prefix[1:] for cf in cfs]
    n = len(cfs)
    if N_DRONES is not None and n != N_DRONES:
        raise SystemExit(f'ABORT: the show needs exactly {N_DRONES} drones -- {n} '
                         f'are enabled ({", ".join(names)}). Was the server started with '
                         '`launch.sh sut` (crazyflies_sut.yaml)?')

    # Read and check the files before waiting on any tracking, so a typo in a
    # CSV costs nothing.
    steps, pads, files = load_waypoints(waypoint_dir, n)
    print(f'Waypoints: {waypoint_dir} -- {", ".join(pads)}, {len(steps)} rows each, phases '
          f'{list(dict.fromkeys(s.label for s in steps))}')

    source = StateSource(allcfs, cfs, names, sim=sim)

    # Wait for the first position from every drone -- absolute goTo and the
    # watchdog are both worthless without tracking.
    print(f'Waiting for positions from all Crazyflies via {source.describe()}...')
    deadline = timeHelper.time() + 10.0
    while timeHelper.time() < deadline and not source.ready():
        timeHelper.sleepForRate(20.0)
    missing = [nm for nm, s in zip(names, source.read()) if s is None]
    if missing and sim:
        raise SystemExit(f'ABORT: no TF for {{{",".join(missing)}}} under '
                         f'\'{SIM_WORLD_FRAME}\'. Is the sim running '
                         '(launch.sh sut backend:=sim), and does SIM_WORLD_FRAME match '
                         'world_tf_name in server.yaml?')
    if missing:
        raise SystemExit(f'ABORT: no pose on /{{{",".join(missing)}}}/pose. Check the '
                         'Lighthouse/mocap system and firmware_logging in crazyflies_sut.yaml.')

    # Give odom a moment to show up too, so the printout below is truthful.
    if not sim:
        timeHelper.sleep(0.5)
        print('Velocity source: ' + ('/cfX/odom (onboard estimate)' if source.has_odom()
                                     else 'differenced poses (/cfX/odom not published -- '
                                          'see VELOCITY in the docstring)'))
        volts = [(nm, cf.status.get('battery')) for nm, cf in zip(names, cfs)
                 if getattr(cf, 'status', None)]
        if volts:
            print('Battery: ' + ', '.join(f'{nm} {v:.2f} V' for nm, v in volts))

    measured = np.array([s['pos'] for s in source.read()], dtype=float)
    print(f'Using {n} Crazyflies: {names}')
    # From here on steps[k].targets[i] is drone i's waypoint, whatever pad it
    # is on -- every check below runs on the plan as it will actually be flown.
    steps, drone_pads = assign_pads(steps, pads, names, measured)

    # Check the whole plan, from where the drones are actually standing.
    ground = measured.copy()
    takeoff_targets = np.column_stack([measured[:, :2], np.full(n, TAKEOFF_HEIGHT)])
    total = (1.0 + TAKEOFF_TIME + 1.0 + sum(s.duration for s in steps)
             + (n - 1) * LAND_STAGGER + LAND_TIME + 1.0)
    print(f'Show plan: {len(steps)} legs, {total:.1f} s from arming to motors off')
    bounds_ok = check_bounds(steps)
    speed_ok = check_speed(steps, takeoff_targets, names)
    clearance_ok = check_clearance(steps, ground, takeoff_targets)
    if not (bounds_ok and speed_ok and clearance_ok):
        raise SystemExit('ABORT: the waypoints do not fit the cage, are too fast, or '
                         'bring drones too close. Fix the CSVs (or the generator) and '
                         're-run.')

    if onboard:
        # Upload on the ground, before the checklist, so a failed upload costs
        # nothing and the operator sees it worked before anything arms.
        if len(steps) > TRAJECTORY_MAX_PIECES:
            raise SystemExit(f'ABORT: --onboard needs one trajectory piece per CSV row and '
                             f'a drone holds {TRAJECTORY_MAX_PIECES}; these files have '
                             f'{len(steps)} rows. Fly them without --onboard.')
        trajs = build_trajectories(steps, takeoff_targets)
        print(f'Onboard mode: uploading {len(steps)} pieces ({132 * len(steps)} of 4096 '
              f'bytes, {trajs[0].duration:.1f} s) to each drone...')
        t = timeHelper.time()
        for cf, traj in zip(cfs, trajs):
            cf.uploadTrajectory(TRAJECTORY_ID, 0, traj)
        print(f'  uploaded to {n} drones in {timeHelper.time() - t:.1f} s')
    else:
        print('goTo mode: one command per drone per leg from this PC '
              '(--onboard uploads the show to the drones instead).')

    if sim:
        print('Simulation: skipping the pre-flight checklist prompt.')
    else:
        input('Press Enter once the pre-flight checklist '
              '(CRAZYFLIE_LAB_SAFETY_FA.md) is complete...')

    if onboard:
        # Each trajectory starts where its drone stood when it was built.
        # One nudged on its pad during the checklist would make its first
        # setpoint jump, and would fly a plan the clearance check never saw.
        now_xy = np.array([s['pos'][:2] if s else [np.nan, np.nan]
                           for s in source.read()], dtype=float)
        moved = np.linalg.norm(now_xy - measured[:, :2], axis=1)
        if not np.all(moved <= START_RECHECK):
            raise SystemExit('ABORT: ' + ', '.join(
                f'{nm} ' + ('has no position' if np.isnan(m) else f'moved {m:.2f} m')
                for nm, m in zip(names, moved)
                if not m <= START_RECHECK) + f' since its trajectory was built (limit '
                f'{START_RECHECK:.2f} m). Nothing is armed -- re-run to rebuild the plan.')

    run_info = {
        'timestamp': _timestamp,
        'simulation': sim,
        'mode': 'onboard' if onboard else 'goto',
        'drones': names,
        'waypoint_dir': waypoint_dir,
        'waypoint_files': files,
        'drone_pad': dict(zip(names, drone_pads)),
        'measured_start': {nm: measured[i] for i, nm in enumerate(names)},
        'plan': [{'row': k + 1, 'phase': s.label, 'duration': s.duration,
                  'targets': {nm: s.targets[i] for i, nm in enumerate(names)}}
                 for k, s in enumerate(steps)],
        'config': {k: globals()[k] for k in (
            'SAFE_BOUNDS', 'MAX_FLIGHT_HEIGHT', 'MIN_WAYPOINT_HEIGHT', 'TAKEOFF_HEIGHT',
            'LAND_HEIGHT', 'TAKEOFF_TIME', 'LAND_TIME', 'LAND_STAGGER',
            'EMERGENCY_LAND_TIME', 'MIN_SEPARATION', 'SEPARATION_ABORT',
            'DOWNWASH_Z_SCALE', 'MAX_PEAK_SPEED', 'LOG_RATE_HZ', 'POSE_TIMEOUT', 'ODOM_TIMEOUT',
            'TRACKING_LAG', 'TRACKING_ABORT', 'START_RECHECK')},
        'velocity_source': 'diff' if sim or not source.has_odom() else 'odom',
        'outcome': 'not started',
    }

    monitor = FlightMonitor(timeHelper, source)
    monitor.pads = drone_pads
    monitor.track_abort = onboard
    monitor.start()
    copy_waypoints(files)
    try:
        try:
            allcfs.arm(True)
        except Exception:
            pass    # brushed Crazyflies (cf21) have no arming service
        # A second on the ground, watched and logged: the attitude and
        # velocity at rest are the baseline for reading the rest of the log.
        ok = safe_sleep(timeHelper, monitor, 1.0)

        if ok:
            print('takeoff')
            monitor.t0 = timeHelper.time()
            monitor.set_phase('takeoff', -1, takeoff_targets)
            allcfs.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=TAKEOFF_TIME)
            ok = safe_sleep(timeHelper, monitor, TAKEOFF_TIME + 1.0)

        t_leg, prev = None, takeoff_targets     # leg bookkeeping for the loop below
        if ok and onboard:
            # Unicast, not allcfs.startTrajectory(): a broadcast is never
            # acknowledged, so a drone that misses it sits still while the
            # rest fly, and on hardware the broadcast also ignores
            # relative=False. Unicast is acknowledged and retried, and the
            # few ms between drones are no more than every goTo leg has.
            # relative=False: each trajectory starts at its own drone's
            # takeoff hover, so there is nothing to shift.
            print('start trajectory -- each drone now flies the whole show from its '
                  'own memory; this PC only watches until the landing')
            t_leg = timeHelper.time()
            for cf in cfs:
                cf.startTrajectory(TRAJECTORY_ID, relative=False)
            t_begin = t_leg
            for step in steps:
                monitor.add_leg(t_begin, prev, step.targets, step.duration)
                t_begin, prev = t_begin + step.duration, step.targets

        for k, step in enumerate(steps):
            if not ok:
                break
            if step.label != monitor.label:
                print(f'{step.label}')
            monitor.set_phase(step.label, k, step.targets)
            if onboard:
                # Nothing to send: follow the drones' clock for the phase
                # labels, sleeping to each leg's end time so it never drifts.
                t_leg += step.duration
                ok = safe_sleep(timeHelper, monitor, t_leg - timeHelper.time())
                continue
            # Unicast absolute goTo, as in ../flight_show: absolute targets
            # self-correct a drone that lags, and they are exactly what was
            # checked. yaw=0 is absolute too, so every drone faces +X.
            monitor.add_leg(timeHelper.time(), prev, step.targets, step.duration)
            prev = step.targets
            for cf, target in zip(cfs, step.targets):
                cf.goTo(target, yaw=0.0, duration=step.duration)
            ok = safe_sleep(timeHelper, monitor, step.duration)

        if ok:
            print('landing')
            monitor.set_phase('landing')
            for cf in cfs:              # lightly staggered finale
                cf.land(targetHeight=LAND_HEIGHT, duration=LAND_TIME)
                if not safe_sleep(timeHelper, monitor, LAND_STAGGER):
                    break
            safe_sleep(timeHelper, monitor, LAND_TIME + 1.0)
            try:
                allcfs.arm(False)
            except Exception:
                pass

        if monitor.tripped:
            monitor.set_phase('emergency')
            land_all(allcfs, timeHelper, monitor, EMERGENCY_LAND_TIME)

    except KeyboardInterrupt:
        print()
        monitor.set_phase('interrupted')
        monitor._trip('interrupted (Ctrl-C)')
        land_all(allcfs, timeHelper, monitor, EMERGENCY_LAND_TIME)
    finally:
        monitor.close()
        run_info['outcome'] = (f'aborted: {monitor.reason}' if monitor.tripped
                               else 'complete')
        run_info['log_ticks'] = monitor.rows_written
        run_info['tracking_worst_m'] = dict(zip(names, monitor.worst_track.round(3)))
        write_run_info(run_info)

    i = int(np.argmax(monitor.worst_track))
    print(f'Tracking: worst {names[i]}, {monitor.worst_track[i]:.2f} m from its planned '
          f'path (allowing {TRACKING_LAG:.1f} s of lag; '
          + (f'trip at {TRACKING_ABORT:.2f} m)' if onboard else 'logged only in goTo mode)'))
    if ENABLE_LOGGING:
        print(f'Logs: {_results_dir}')
    if monitor.tripped:
        print(f'Show aborted: {monitor.reason}. Check the flight logs before flying again.')
    else:
        print('Show complete.')


if __name__ == '__main__':
    main()
