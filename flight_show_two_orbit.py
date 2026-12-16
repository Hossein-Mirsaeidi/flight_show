# -*- coding: utf-8 -*-
"""
Crazyswarm2 flight show (simple, two drones): the two drones standing at the
ends of the line y = 0, at x = -0.5 and x = +0.5, take off, rise to 1 m, orbit
the origin for 30 s, and land back on their own pads. Any other drones in the
cage stay on the ground, untouched. No LEDs.

RUNNING IT (real drones)
  1. ros2 launch crazyflie launch.py          (crazyflie_server + Lighthouse/mocap)
  2. source ~/crazyswarm2_ws/install/setup.bash
  3. python3 flight_show_two_orbit.py

RUNNING IT (simulation -- no hardware, no radio)
    [term 1]$ ros2 launch crazyflie launch.py backend:=sim rviz:=True
    [term 2]$ python3 flight_show_two_orbit.py --ros-args -p use_sim_time:=True

  use_sim_time is not optional: crazyflie_sim runs its own /clock, so without
  it the pose timestamps and this script's clock are decades apart and the
  staleness watchdog trips immediately. It is also how the script knows it is
  in simulation -- positions then come from TF instead of /cfX/pose, and the
  checklist prompt is skipped. (--sim forces it on for odd setups.)

WHICH TWO DRONES FLY
  The whole swarm is left on the floor between shows, so this script does not
  assume the cage contains exactly two drones: it picks the two it needs and
  ignores the rest.

  ORBIT_PADS below names the two start points the show flies from
  ((-0.5, 0) and (+0.5, 0)). At startup the script reads where every drone
  actually is and assigns one drone to each pad -- the pairing with the
  smallest worst offset, so it cannot hand both pads to the same drone (see
  choose_flyers). A pad whose nearest drone is further than START_TOLERANCE
  away is reported as a warning and that drone still flies -- the orbit is
  built from where the chosen pair is actually measured to be, not from the
  pads, so the pads only rank the candidates. Read the printed pairing at the
  checklist prompt: it names exactly which two robots are about to arm.

  So nothing is hard-coded about WHICH robot flies: put any two drones on the
  two pads, in any order, and those two fly. The five-drone cross used by
  flight_show_crazyswarm.py already has drones on both of them, so that
  layout can be left exactly as it is.

  The drones that are not chosen are never armed and are never sent a
  command. They are still watched: their positions go into the logs, their
  tracking is checked, and the show is refused before takeoff (and landed
  during it) if a flying drone comes within MIN_SEPARATION of one of them.

THE SHOW
  The orbit is built from the MEASURED positions of the two chosen drones,
  not from ORBIT_PADS: the centre is the midpoint between them and the radius
  is half their separation, so a pad that is a few centimetres out is flown
  as it really is. With the nominal pads that is the origin and 0.5 m.

  Takeoff -> rise to ORBIT_HEIGHT (1.0 m) straight up, still on the line ->
  ORBIT_TIME (30 s) of rigid rotation about the vertical axis through the
  centre -> the spin ends on a whole number of turns, so both drones are back
  over their own pads -> descend and land there.

  The orbit is a rigid rotation of the pair, so the two drones stay exactly
  2 * radius (1.0 m nominal) apart for the whole 30 s -- the separation never
  changes, which is what makes this the simple show. Nothing is ever stacked,
  so there is no downwash pair to watch.

SAFETY (see CRAZYFLIE_LAB_SAFETY_FA.md) -- every show, not just the first:
  - SAFE_BOUNDS is the surveyed cage minus a margin. CONFIRM the
    Lighthouse/mocap world origin and axes line up with those numbers; a
    rotated or shifted origin makes them meaningless. ORBIT_PADS is in those
    same coordinates.
  - Two ceilings: MAX_FLIGHT_HEIGHT (1.20 m) is what the plan is checked
    against -- no waypoint may be above it. z_max (1.50 m) is the cage roof:
    a drone that actually reaches it is landed by the watchdog.
  - The show is refused before takeoff if any waypoint leaves SAFE_BOUNDS, if
    the two flying drones would pass closer than MIN_SEPARATION, or if either
    would pass that close over a drone parked on the floor.
  - Flight positions, for every drone in the cage, can be logged to
    results/results_<timestamp>/flight_show_log_<timestamp>_<cfname>.csv, but
    logging is OFF by default: pass --log to record a run. The safety watchdog
    is unaffected -- it reads the same positions whether or not they are
    written down.
  - Keep a hand on the joystick/kill switch anyway.
"""
import csv
import math
import os
import sys
from collections import namedtuple
from datetime import datetime
from itertools import permutations

import numpy as np
from crazyflie_py import Crazyswarm

# ---------------------------------------------------------------------------
# CONFIG -- verify every value here against the real cage before flying.
# ---------------------------------------------------------------------------

SAFE_BOUNDS = {'x_min': -1.5, 'x_max': 1.5,
               'y_min': -1.5, 'y_max': 1.5,
               'z_min': 0.00, 'z_max': 1.50}

MAX_FLIGHT_HEIGHT = 1.20    # no planned waypoint may go above this

TAKEOFF_HEIGHT = 0.5    # m, absolute hover height right after takeoff
ORBIT_HEIGHT = 1.0      # m, absolute height of the whole orbit
LAND_HEIGHT = 0.04      # m, land() target -- a few cm above the floor
TAKEOFF_TIME = 2.0      # s
RISE_TIME = 2.0         # s, takeoff height -> orbit height
SETTLE_HOLD = 1.5       # s, hold before and after the orbit
LAND_TIME = 2.0         # s
LAND_STAGGER = 0.3      # s, delay between the two landings
EMERGENCY_LAND_TIME = 1.5   # s, faster descent when the watchdog trips

# --- The two start pads ----------------------------------------------------
# The ends of the line y = 0. These pick WHICH two drones fly -- the ones
# nearest them -- and nothing else: the orbit itself is built from where those
# two drones are measured to be. Every other drone in the cage stays parked.
ORBIT_PADS = [(-0.5, 0.0), (0.5, 0.0)]
START_TOLERANCE = 0.35  # m, warn if the drone nearest a pad is further than
                        # this from it. A warning, NOT an abort: the pads only
                        # rank the candidates and the orbit is flown from the
                        # measured positions, so the nearest pair flies
                        # wherever it is standing -- check the printed pairing

# --- The orbit -------------------------------------------------------------
ORBIT_TIME = 30.0           # s, how long the pair circles the centre
ORBIT_REVOLUTIONS = 2.0     # whole turns during ORBIT_TIME. Must be a whole
                            # number, so the drones finish over their own
                            # pads. 2 turns of a 0.5 m radius is about
                            # 0.21 m/s -- gentle.
ORBIT_SEGMENTS = 90         # straight legs approximating the circle (8 deg
                            # each at 2 revolutions)

MIN_SEPARATION = 0.2    # m, refuse to fly if any planned leg brings the
                        # flying drones this close to each other or to a
                        # parked one
SEPARATION_ABORT = 0.20 # m, land the flyers if that actually happens

SIM_WORLD_FRAME = 'world'   # sim only: TF parent frame the simulator broadcasts

ENABLE_LOGGING = False  # write the per-drone CSV flight logs? Off by default, so
                        # a routine run leaves nothing behind. Pass --log on the
                        # command line to turn it on for one run (--no-log forces
                        # it off again if this is ever flipped to True). The
                        # watchdog runs either way: logging only decides whether
                        # the positions it already reads are also written down.

LOG_RATE_HZ = 20.0      # watchdog poll / CSV log rate (the pose topic is 20 Hz)
POSE_TIMEOUT = 1.0      # s, land everyone if a drone's pose stops arriving.
                        # Set to None to disable (not recommended).

# ---------------------------------------------------------------------------
# Show plan
# ---------------------------------------------------------------------------

# One command per flying drone: `targets` is a (2, 3) array of absolute world
# positions, one row per flyer, in the same order as the `flyers` list.
Step = namedtuple('Step', 'label targets duration hold')

_timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

# When logging is on, the CSVs go to results/results_<timestamp>/ beside this
# script rather than loose in the script's own folder. The path is anchored to
# __file__, not the working directory, so the logs land in the same place
# however the script is launched. The directory is created only if logging is
# on AND the monitor actually starts, so neither a run with logging off nor one
# that aborts in the pre-flight checks leaves an empty folder behind.
RESULTS_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
_results_dir = os.path.join(RESULTS_ROOT, f'results_{_timestamp}')


def formation_centre(start_xy):
    """Centre of the orbit: the midpoint of where the two flyers actually are."""
    return np.asarray(start_xy, dtype=float).mean(axis=0)


def rotate_about(points, centre, angle):
    """Rigidly rotate points about the vertical axis through `centre`.

    Preserves every pairwise distance, so the two drones hold their spacing
    exactly for the whole orbit.
    """
    c, s = math.cos(angle), math.sin(angle)
    out = np.array(points, dtype=float)
    dx, dy = out[:, 0] - centre[0], out[:, 1] - centre[1]
    out[:, 0] = centre[0] + dx * c - dy * s
    out[:, 1] = centre[1] + dx * s + dy * c
    return out


def path_clearance(a, b, steps=40):
    """Smallest distance between any two flying drones while moving from a to b.

    goTo flies a smooth polynomial rather than an exact straight line, so this
    is an approximation -- but the legs are short and near-straight, and it
    catches the real failure mode (two drones passing through each other).
    """
    if len(a) < 2:
        return float('inf')
    worst = float('inf')
    for k in range(steps + 1):
        pts = a + (b - a) * (k / steps)
        d = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=-1)
        d[np.triu_indices(len(pts))] = np.inf     # ignore self- and duplicate pairs
        worst = min(worst, d.min())
    return worst


def parked_clearance(a, b, parked, steps=40):
    """Closest a flying drone gets to a drone left on the floor, from a to b.

    The parked drones are obstacles, not participants: pairs of parked drones
    are not scored against each other, since the show cannot move them and
    they were already that close before it started.
    """
    if len(parked) == 0:
        return float('inf')
    parked = np.asarray(parked, dtype=float)
    worst = float('inf')
    for k in range(steps + 1):
        pts = a + (b - a) * (k / steps)
        d = np.linalg.norm(pts[:, None, :] - parked[None, :, :], axis=-1)
        worst = min(worst, d.min())
    return worst


def build_show(start_xy):
    """Build the whole show as a list of Steps of absolute world targets.

    Everything is planned up front so the pre-flight checks run on the exact
    waypoints that will be flown. `start_xy` is the measured position of the
    two chosen drones, in pad order.
    """
    if len(start_xy) != 2:
        raise SystemExit(f'ABORT: the orbit is flown by exactly two drones, '
                         f'{len(start_xy)} were selected (internal error).')
    if abs(ORBIT_REVOLUTIONS - round(ORBIT_REVOLUTIONS)) > 1e-9:
        raise SystemExit(f'ABORT: ORBIT_REVOLUTIONS={ORBIT_REVOLUTIONS} is not a whole '
                         'number, so the orbit would not end over the start pads.')

    centre = formation_centre(start_xy)
    line = np.column_stack([np.asarray(start_xy, dtype=float),
                            np.full(2, ORBIT_HEIGHT)])
    total_angle = 2 * math.pi * ORBIT_REVOLUTIONS
    steps = []

    def add(label, targets, duration, hold=0.0):
        steps.append(Step(label, np.asarray(targets, dtype=float), duration, hold))

    # Straight up from the takeoff hover to orbit height, still on the line.
    add('rise to orbit height', line, RISE_TIME, SETTLE_HOLD)

    # Circle the centre. Each leg is a rigid rotation of the pair, so their
    # separation does not change once during the 30 s.
    segment_time = ORBIT_TIME / ORBIT_SEGMENTS
    for k in range(1, ORBIT_SEGMENTS + 1):
        add(f'orbit {k}/{ORBIT_SEGMENTS}',
            rotate_about(line, centre, total_angle * k / ORBIT_SEGMENTS),
            segment_time)

    # A whole number of turns puts each drone back over its own pad, so the
    # finale is just a hold at orbit height before the descent.
    add('back over the pads', line, SETTLE_HOLD)
    return steps


# ---------------------------------------------------------------------------
# Pre-flight checks -- run on the plan itself, before anything takes off.
# ---------------------------------------------------------------------------

def choose_flyers(measured_xy, pads):
    """Pick which drone flies from each pad. Returns one drone index per pad.

    Same idea as match_start_slots in the other shows, run the other way
    round: there are more drones than pads, so each PAD takes a drone rather
    than each drone taking a pad.

    It is a full assignment rather than a per-pad nearest lookup, because
    those are not the same thing. One drone can be the nearest to both pads
    -- the other pad empty, or a drone set down between them -- and choosing
    each pad's nearest independently would send the same robot to both and
    leave the empty pad, and so the mistake, unnoticed. Every way of dealing
    the pads out is tried and the one with the smallest worst offset wins,
    ties broken on the total, which gives each pad its nearest drone whenever
    the drones can be shared out that way at all.

    The caller still checks the winning offsets against START_TOLERANCE: this
    only decides who is nearest, not whether anybody is near enough.
    """
    measured_xy = np.asarray(measured_xy, dtype=float)
    pads = np.asarray(pads, dtype=float)
    n, m = len(measured_xy), len(pads)
    if n < m:
        raise SystemExit(f'ABORT: the show needs {m} drones, {n} were found. '
                         'Enable more in crazyflies.yaml.')
    cost = np.linalg.norm(measured_xy[:, None, :] - pads[None, :, :], axis=-1)

    if n <= 8:      # at most 8*7 = 56 deals for two pads, microseconds
        best = min(permutations(range(n), m),
                   key=lambda pick: (max(cost[pick[j], j] for j in range(m)),
                                     sum(cost[pick[j], j] for j in range(m))))
        return list(best)

    # Too many drones to enumerate: take the closest drone/pad pair, then the
    # closest of what is left, and so on.
    chosen = [-1] * m
    taken = set()
    for i, j in sorted(np.ndindex(cost.shape), key=lambda ij: cost[ij]):
        if chosen[j] == -1 and i not in taken:
            chosen[j] = i
            taken.add(i)
    return chosen


def check_clearance(steps, takeoff_targets, parked):
    """Sample every leg of the plan and report the tightest squeezes.

    Two separate numbers, because they are two different risks: how close the
    two flying drones come to each other, and how close either of them comes
    to a drone sitting on the floor.
    """
    waypoints = [takeoff_targets] + [s.targets for s in steps]
    labels = ['takeoff'] + [s.label for s in steps]

    worst, worst_where = float('inf'), ''
    pworst, pworst_where = float('inf'), ''
    for i in range(len(waypoints) - 1):
        leg = f'{labels[i]} -> {labels[i + 1]}'
        d = path_clearance(waypoints[i], waypoints[i + 1])
        if d < worst:
            worst, worst_where = d, leg
        p = parked_clearance(waypoints[i], waypoints[i + 1], parked)
        if p < pworst:
            pworst, pworst_where = p, leg

    ok = worst >= MIN_SEPARATION
    print(f'Clearance check: tightest separation between the flyers {worst:.2f} m '
          f'(during {worst_where}), limit {MIN_SEPARATION:.2f} m -- '
          f'{"OK" if ok else "TOO CLOSE"}')
    if len(parked):
        pok = pworst >= MIN_SEPARATION
        print(f'                 closest approach to a parked drone {pworst:.2f} m '
              f'(during {pworst_where}), limit {MIN_SEPARATION:.2f} m -- '
              f'{"OK" if pok else "TOO CLOSE"}')
        ok = ok and pok
    return ok


def check_bounds(steps):
    """Verify every planned waypoint sits inside SAFE_BOUNDS.

    The ceiling it checks against is MAX_FLIGHT_HEIGHT, not the cage roof,
    whenever that is the lower of the two -- so the show can be held well
    below the cage without pretending the cage is smaller than it is (the
    in-flight watchdog still uses the real cage).
    """
    roof = SAFE_BOUNDS['z_max']
    ceiling = min(roof, MAX_FLIGHT_HEIGHT)
    held = '' if ceiling == roof else f' (cage roof {roof:.2f}, held to MAX_FLIGHT_HEIGHT)'
    targets = np.vstack([s.targets for s in steps])
    lo, hi = targets.min(axis=0), targets.max(axis=0)
    print(f'Bounds check: show spans x [{lo[0]:+.2f}, {hi[0]:+.2f}] '
          f'y [{lo[1]:+.2f}, {hi[1]:+.2f}] z [{lo[2]:.2f}, {hi[2]:.2f}]')
    print(f'              limit  x [{SAFE_BOUNDS["x_min"]:+.2f}, {SAFE_BOUNDS["x_max"]:+.2f}] '
          f'y [{SAFE_BOUNDS["y_min"]:+.2f}, {SAFE_BOUNDS["y_max"]:+.2f}] '
          f'z [{SAFE_BOUNDS["z_min"]:.2f}, {ceiling:.2f}]{held}')

    ok = (lo[0] >= SAFE_BOUNDS['x_min'] and hi[0] <= SAFE_BOUNDS['x_max'] and
          lo[1] >= SAFE_BOUNDS['y_min'] and hi[1] <= SAFE_BOUNDS['y_max'] and
          lo[2] >= SAFE_BOUNDS['z_min'] and hi[2] <= ceiling)
    if not ok:
        print('              DOES NOT FIT. The orbit is a circle of radius '
              '(half the measured pad separation) about their midpoint: move '
              'ORBIT_PADS closer together or nearer the middle of the cage. If '
              'it is z that does not fit, lower ORBIT_HEIGHT.')
    else:
        print('              fits.')
    return ok


class PoseSource:
    """Where drone positions come from: the pose topic, or TF in simulation.

    On hardware crazyflie_server publishes /cfX/pose and crazyflie_py keeps
    cf.position and cf.poseStamped up to date. crazyflie_sim publishes neither
    -- it only broadcasts TF -- so in sim the same numbers are read out of the
    TF tree. Everything downstream (pre-flight checks, watchdog, logging) is
    identical either way.

    It covers EVERY drone in the cage, flying or parked: the parked ones are
    obstacles the watchdog has to see.
    """

    def __init__(self, node, cfs, names, sim=False, world_frame=SIM_WORLD_FRAME):
        self.node = node
        self.cfs = cfs
        self.names = names
        self.sim = sim
        self.world_frame = world_frame
        if sim:
            from rclpy.time import Time
            from tf2_ros.buffer import Buffer
            from tf2_ros.transform_listener import TransformListener
            self._zero_time = Time()
            self._buffer = Buffer()
            self._listener = TransformListener(self._buffer, node)

    def reorder(self, order):
        """Permute into row order, so index i is the same drone everywhere."""
        self.cfs = [self.cfs[i] for i in order]
        self.names = [self.names[i] for i in order]

    def _read_one(self, cf, name):
        """Return (position, stamp_seconds), or (None, None) if never seen."""
        if self.sim:
            try:
                tr = self._buffer.lookup_transform(self.world_frame, name, self._zero_time)
            except Exception:
                return None, None       # frame not published (yet)
            t = tr.transform.translation
            return [t.x, t.y, t.z], tr.header.stamp.sec + tr.header.stamp.nanosec / 1e9
        if not cf.poseStamped:
            return None, None
        return list(cf.position), (cf.poseStamped['timestamp_sec'] +
                                   cf.poseStamped['timestamp_nsec'] / 1e9)

    def read(self):
        """Every drone's position and pose age, in row order."""
        return [self._read_one(cf, name) for cf, name in zip(self.cfs, self.names)]

    def ready(self):
        """True once every drone has produced at least one measurement."""
        return all(pos is not None for pos, _ in self.read())

    def describe(self):
        return (f'TF ({self.world_frame} -> cfX), simulation'
                if self.sim else '/cfX/pose')


class FlightMonitor:
    """Polls the pose source: logs it, and trips if anything looks unsafe.

    Watches the whole cage, not just the two drones that fly. `n_fly` says how
    many of the rows -- the first ones -- are flying; the rest are parked, and
    the separation check skips parked-against-parked pairs, which the show
    cannot influence and which were already that close before it started.
    """

    def __init__(self, timeHelper, source, n_fly):
        self.timeHelper = timeHelper
        self.source = source
        self.names = source.names
        self.n_fly = n_fly
        self.label = 'idle'
        self.tripped = False
        self.reason = ''
        self._files = []
        self._writers = []

    def start(self):
        """Open the CSVs, if logging is on. The watchdog does not depend on it.

        With logging off no file and no directory is created, and poll() finds
        an empty writer list and simply skips the write -- it still reads every
        pose and still trips on everything it would otherwise trip on.
        """
        if not ENABLE_LOGGING:
            print('Flight logging is OFF (pass --log to record CSVs).')
            return
        os.makedirs(_results_dir, exist_ok=True)
        for name in self.names:
            path = os.path.join(_results_dir, f'flight_show_log_{_timestamp}_{name}.csv')
            f = open(path, 'w', newline='')
            w = csv.writer(f)
            w.writerow(['time', 'x', 'y', 'z', 'step'])
            self._files.append(f)
            self._writers.append(w)
        print(f'Logging to {_results_dir}/flight_show_log_{_timestamp}_<name>.csv')

    def _trip(self, reason):
        if not self.tripped:
            self.tripped = True
            self.reason = reason
            print(f'!! {reason} -- EMERGENCY LANDING')

    def poll(self):
        """Read every drone's pose once. Returns False if the show must stop."""
        now = self.timeHelper.time()
        readings = self.source.read()

        lost = [n for n, (pos, _) in zip(self.names, readings) if pos is None]
        if lost:
            self._trip(f'no position for {", ".join(lost)}')
            return False
        positions = np.array([pos for pos, _ in readings], dtype=float)

        for w, (x, y, z) in zip(self._writers, positions):
            w.writerow([f'{now:.3f}', f'{x:.3f}', f'{y:.3f}', f'{z:.3f}', self.label])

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
            d[self.n_fly:, self.n_fly:] = np.inf    # parked vs parked: not ours
            i, j = np.unravel_index(np.argmin(d), d.shape)
            if d[i, j] < SEPARATION_ABORT:
                self._trip(f'{self.names[i]} and {self.names[j]} are '
                           f'{d[i, j]:.2f} m apart (limit {SEPARATION_ABORT:.2f} m)')

        if POSE_TIMEOUT is not None:
            for name, (_, stamp) in zip(self.names, readings):
                age = now - stamp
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

    The final nap is clipped to the deadline. Sleeping a whole poll period
    regardless would overshoot every step by up to 50 ms, which across the
    ~90 legs of the orbit adds several seconds -- it would visibly outlast
    ORBIT_TIME.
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


def land_flyers(flyers, timeHelper, duration):
    """Land and disarm only the drones this show put in the air.

    Deliberately NOT allcfs.land()/allcfs.arm(False): those are broadcasts,
    and they would reach the drones sitting on the floor as well. Disarming a
    parked drone is harmless, but commanding one is not something this script
    is entitled to do -- another run may be using them.
    """
    for cf in flyers:
        cf.land(targetHeight=LAND_HEIGHT, duration=duration)
    timeHelper.sleep(duration + 1.0)
    for cf in flyers:
        try:
            cf.arm(False)
        except Exception:
            pass        # brushed Crazyflies (cf21) have no arming service


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    allcfs = swarm.allcfs

    if not allcfs.crazyflies:
        raise SystemExit('ABORT: no Crazyflies found. Is crazyflie_server running '
                         'and are the robots enabled in crazyflies.yaml?')

    # crazyflie_sim publishes TF but no pose topic, so the position source has
    # to differ in simulation. use_sim_time is the signal for it: every
    # documented way of launching a script against the simulator sets it, and
    # nothing sets it on hardware.
    # --log / --no-log override ENABLE_LOGGING for this run only. ROS eats
    # nothing here: unknown args before --ros-args are left in sys.argv.
    global ENABLE_LOGGING
    if '--log' in sys.argv:
        ENABLE_LOGGING = True
    if '--no-log' in sys.argv:
        ENABLE_LOGGING = False

    sim = '--sim' in sys.argv or bool(allcfs.get_parameter('use_sim_time').value)
    if sim:
        print('Simulation detected (use_sim_time is set).')

    cfs = list(allcfs.crazyflies)
    source = PoseSource(allcfs, cfs, [cf.prefix[1:] for cf in cfs], sim=sim)

    # Wait for the first position from every drone -- absolute goTo and the
    # watchdog are both worthless without tracking, and the parked drones have
    # to be located before the flyers can be checked against them.
    print(f'Waiting for positions from all Crazyflies via {source.describe()}...')
    deadline = timeHelper.time() + 10.0
    while timeHelper.time() < deadline and not source.ready():
        timeHelper.sleepForRate(20.0)
    missing = sorted(n for n, (pos, _) in zip(source.names, source.read()) if pos is None)
    if missing and sim:
        raise SystemExit(f'ABORT: no TF for {{{",".join(missing)}}} under '
                         f'\'{SIM_WORLD_FRAME}\'. Is the sim running '
                         '(ros2 launch crazyflie launch.py backend:=sim), and does '
                         'SIM_WORLD_FRAME match world_tf_name in server.yaml?')
    if missing:
        raise SystemExit(f'ABORT: no pose on /{{{",".join(missing)}}}/pose. Check the '
                         'Lighthouse/mocap system and firmware_logging in crazyflies.yaml.')

    # Pick the two drones nearest ORBIT_PADS. Everything else in the cage is
    # left alone. The pads only rank the candidates: the orbit itself is built
    # from the measured positions of whichever pair wins, so the assignment is
    # automatic and a pad nobody is standing on only costs a warning.
    measured = np.array([pos for pos, _ in source.read()], dtype=float)
    pads = np.array(ORBIT_PADS, dtype=float)
    picked = choose_flyers(measured[:, :2], pads)

    print(f'{len(cfs)} Crazyflies in the cage: {source.names}')
    bad = []
    for j, i in enumerate(picked):
        error = np.linalg.norm(measured[i, :2] - pads[j])
        print(f'  pad ({pads[j, 0]:+.2f}, {pads[j, 1]:+.2f}) -> {source.names[i]} '
              f'at ({measured[i, 0]:+.2f}, {measured[i, 1]:+.2f}, {measured[i, 2]:.2f}), '
              f'offset {error:.2f} m')
        if error > START_TOLERANCE:
            bad.append(f'({pads[j, 0]:+.2f}, {pads[j, 1]:+.2f}): nearest is '
                       f'{source.names[i]} at {error:.2f} m')
    if bad:
        print(f'  NOTE: no drone within START_TOLERANCE={START_TOLERANCE} m of '
              f'pad {"; ".join(bad)} -- orbiting from the measured positions '
              'anyway. Check the pairing above names the two robots you meant; '
              'if not, move them or change ORBIT_PADS to where they actually '
              'are.')

    # Reorder so the two flyers are rows 0 and 1, in pad order: the rest of
    # the script -- the plan, the watchdog's parked/flying split, the landing
    # stagger -- indexes on that.
    parked_idx = [i for i in range(len(cfs)) if i not in picked]
    order = list(picked) + parked_idx
    cfs = [cfs[i] for i in order]
    source.reorder(order)
    measured = measured[order]
    names = source.names
    n_fly = len(pads)

    flyers = cfs[:n_fly]
    start_xy = measured[:n_fly, :2]
    parked_xyz = measured[n_fly:]
    centre = formation_centre(start_xy)
    radius = np.linalg.norm(start_xy - centre, axis=1)

    print(f'Flying: {names[:n_fly]}  |  parked and untouched: '
          f'{names[n_fly:] or "none"}')
    print(f'Orbit centre ({centre[0]:+.2f}, {centre[1]:+.2f}), '
          f'radii {radius[0]:.2f} / {radius[1]:.2f} m, height {ORBIT_HEIGHT:.2f} m')

    # Build the show from the measured pad positions, then check it.
    steps = build_show(start_xy)
    takeoff_targets = np.column_stack([start_xy, np.full(n_fly, TAKEOFF_HEIGHT)])
    # Arming, takeoff, every step, the staggered landing and its settle.
    total = (1.0 + TAKEOFF_TIME + 1.0 + sum(s.duration + s.hold for s in steps)
             + (n_fly - 1) * LAND_STAGGER + LAND_TIME + 1.0)
    print(f'Show plan: {len(steps)} steps, {total:.1f} s from arming to motors off '
          f'({ORBIT_TIME:.0f} s of it orbiting)')
    bounds_ok = check_bounds(steps)
    clearance_ok = check_clearance(steps, takeoff_targets, parked_xyz)
    if not (bounds_ok and clearance_ok):
        raise SystemExit('ABORT: the show does not fit the cage, or the drones come '
                         'too close to each other or to a parked drone. Adjust the '
                         'config above and re-run.')

    if sim:
        print('Simulation: skipping the pre-flight checklist prompt.')
    else:
        input('Press Enter once the pre-flight checklist '
              '(CRAZYFLIE_LAB_SAFETY_FA.md) is complete...')

    monitor = FlightMonitor(timeHelper, source, n_fly)
    monitor.start()
    try:
        # Arm and take off only the two flyers. Both are unicast, for the same
        # reason land_flyers is: the broadcast versions would lift the whole
        # cage off the floor.
        for cf in flyers:
            try:
                cf.arm(True)
            except Exception:
                pass    # brushed Crazyflies (cf21) have no arming service
        timeHelper.sleep(1.0)

        print(f'takeoff ({", ".join(names[:n_fly])})')
        monitor.label = 'takeoff'
        for cf in flyers:
            cf.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=TAKEOFF_TIME)
        ok = safe_sleep(timeHelper, monitor, TAKEOFF_TIME + 1.0)

        for step in steps:
            if not ok:
                break
            monitor.label = step.label
            if not step.label.startswith('orbit'):
                print(step.label)       # the orbit legs are too chatty
            # Unicast absolute goTo rather than the broadcast allcfs.goTo():
            # the broadcast is relative-only, so a drone that lags carries the
            # error forward, and the pre-flight bounds check would no longer
            # describe where the drones actually go. Absolute targets
            # self-correct and are exactly what was checked. yaw=0 is absolute
            # too, so both drones face +X for the whole show.
            for cf, target in zip(flyers, step.targets):
                cf.goTo(target, yaw=0.0, duration=step.duration)
            ok = safe_sleep(timeHelper, monitor, step.duration + step.hold)

        if ok:
            # The orbit ended on a whole number of turns, so each drone is
            # already over the pad it took off from: land straight down.
            print('landing on the start pads')
            monitor.label = 'landing'
            for cf in flyers:           # lightly staggered finale
                cf.land(targetHeight=LAND_HEIGHT, duration=LAND_TIME)
                if not safe_sleep(timeHelper, monitor, LAND_STAGGER):
                    break
            safe_sleep(timeHelper, monitor, LAND_TIME + 1.0)
            for cf in flyers:
                try:
                    cf.arm(False)
                except Exception:
                    pass

        if monitor.tripped:
            monitor.label = 'emergency'
            land_flyers(flyers, timeHelper, EMERGENCY_LAND_TIME)

    except KeyboardInterrupt:
        print('\nInterrupted -- landing the flyers')
        monitor.label = 'interrupted'
        land_flyers(flyers, timeHelper, EMERGENCY_LAND_TIME)
    finally:
        monitor.close()

    if monitor.tripped:
        print(f'Show aborted: {monitor.reason}. Check the flight logs before flying again.')
    else:
        print('Show complete.')


if __name__ == '__main__':
    main()
