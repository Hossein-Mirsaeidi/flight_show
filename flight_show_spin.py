# -*- coding: utf-8 -*-
"""
Crazyswarm2 flight show: take off from wherever the drones are standing, spin
that formation rigidly about its own centre for 30 s, land. No LEDs, no logs.

The simplest show in this folder. There is no target shape: the formation IS
the drones' measured ground positions, so nothing has to be laid out and no
drone is assigned to anything. Every drone rises straight up over its own pad,
the whole pattern turns about the vertical axis through the mean of those
positions, and each drone lands where the spin leaves it.

Because a rigid rotation preserves every pairwise distance, the drones are
exactly as far apart during the spin as they were on the floor. That is the
whole safety argument here, and it is why this script skips the pre-flight
bounds and clearance checks the other shows run -- but the in-flight
separation watchdog still runs, because a drone that drifts or loses tracking
does not care about the geometry.

  Put the drones down at least MIN_START_SEPARATION apart and inside the cage.
  Nothing checks that for you.

RUNNING IT (real drones)
  1. ~/crazyflie-lab-config/launch.sh         (crazyflie_server + Lighthouse/mocap)
  2. source ~/crazyswarm2_ws/install/setup.bash
  3. python3 flight_show_spin.py

RUNNING IT (simulation -- no hardware, no radio)
    [term 1]$ ~/crazyflie-lab-config/launch.sh backend:=sim rviz:=True
    [term 2]$ python3 flight_show_spin.py --ros-args -p use_sim_time:=True

  use_sim_time is not optional: it is how the script knows to read positions
  from TF (crazyflie_sim publishes no pose topic) and how its clock is kept in
  step with the simulator's. See SIMULATION.md.
"""

import math
import sys

import numpy as np
from crazyflie_py import Crazyswarm

# ---------------------------------------------------------------------------
# CONFIG
# ---------------------------------------------------------------------------

N_DRONES = 5            # the show wants exactly this many, and says so if the
                        # cage holds a different number. Set to None for any.

TAKEOFF_HEIGHT = 0.5    # m, hover height straight after takeoff
SHOW_HEIGHT = 0.75      # m, height the spin is flown at
LAND_HEIGHT = 0.04      # m, land() target -- a few cm above the floor
TAKEOFF_TIME = 2.0      # s
RISE_TIME = 1.5         # s, takeoff height -> show height
LAND_TIME = 2.0         # s
LAND_STAGGER = 0.3      # s, delay between each drone's landing
EMERGENCY_LAND_TIME = 1.5   # s, faster descent when the watchdog trips
SETTLE_HOLD = 1.5       # s, hold before and after the spin

ROTATE_TIME = 30.0      # s, how long the formation spins
ROTATE_REVOLUTIONS = 2.0    # whole turns during ROTATE_TIME. A whole number
                            # brings every drone back over its own pad; a
                            # fraction lands them somewhere else, which is
                            # allowed -- they land wherever the spin ends.
ROTATE_SEGMENTS = 90    # straight legs approximating the turn (8 deg each at
                        # 2 revolutions)

SEPARATION_ABORT = 0.20 # m, land everyone if two drones actually get this
                        # close. The only in-flight check, and the only one
                        # this show needs: the plan cannot bring them closer
                        # than they already are, so anything tripping this is
                        # drift or bad tracking.
POSE_TIMEOUT = 1.0      # s, land everyone if a drone's pose stops arriving.
                        # Set to None to disable (not recommended).
POLL_RATE_HZ = 20.0     # watchdog poll rate (the pose topic is 20 Hz)

SIM_WORLD_FRAME = 'world'   # sim only: TF parent frame the simulator broadcasts


# ---------------------------------------------------------------------------
# The plan
# ---------------------------------------------------------------------------

def rotate_about(points_xy, centre, angle):
    """Rigidly turn (n, 2) points about `centre`. Preserves all distances."""
    c, s = math.cos(angle), math.sin(angle)
    d = np.asarray(points_xy, dtype=float) - centre
    return centre + np.column_stack([d[:, 0] * c - d[:, 1] * s,
                                     d[:, 0] * s + d[:, 1] * c])


def build_show(start_xy, centre):
    """The whole show as (label, (n, 3) absolute targets, duration, hold).

    Planned up front and flown as absolute goTo commands, so a drone that lags
    on one leg is corrected by the next instead of carrying the error forward.
    """
    n = len(start_xy)
    at = lambda xy: np.column_stack([xy, np.full(n, SHOW_HEIGHT)])

    steps = [('rise to show height', at(start_xy), RISE_TIME, SETTLE_HOLD)]
    total_angle = 2 * math.pi * ROTATE_REVOLUTIONS
    for k in range(1, ROTATE_SEGMENTS + 1):
        angle = total_angle * k / ROTATE_SEGMENTS
        steps.append((f'spin {k}/{ROTATE_SEGMENTS}',
                      at(rotate_about(start_xy, centre, angle)),
                      ROTATE_TIME / ROTATE_SEGMENTS, 0.0))
    steps.append(('hold', steps[-1][1], SETTLE_HOLD, 0.0))
    return steps


# ---------------------------------------------------------------------------
# Positions and the in-flight watchdog
# ---------------------------------------------------------------------------

class PoseSource:
    """Where drone positions come from: /cfX/pose, or TF in simulation.

    crazyflie_sim publishes no pose topic at all, so cf.position would sit at
    (0, 0, 0) forever; in sim the same numbers are read out of the TF tree
    instead. Everything downstream is identical either way.
    """

    def __init__(self, node, cfs, names, sim=False):
        self.cfs, self.names, self.sim = cfs, names, sim
        if sim:
            from rclpy.time import Time
            from tf2_ros.buffer import Buffer
            from tf2_ros.transform_listener import TransformListener
            self._zero_time = Time()
            self._buffer = Buffer()
            self._listener = TransformListener(self._buffer, node)

    def _read_one(self, cf, name):
        """Return (position, stamp_seconds), or (None, None) if never seen."""
        if self.sim:
            try:
                tr = self._buffer.lookup_transform(SIM_WORLD_FRAME, name, self._zero_time)
            except Exception:
                return None, None       # frame not published (yet)
            t = tr.transform.translation
            return [t.x, t.y, t.z], tr.header.stamp.sec + tr.header.stamp.nanosec / 1e9
        if not cf.poseStamped:
            return None, None
        return list(cf.position), (cf.poseStamped['timestamp_sec'] +
                                   cf.poseStamped['timestamp_nsec'] / 1e9)

    def read(self):
        return [self._read_one(cf, name) for cf, name in zip(self.cfs, self.names)]

    def ready(self):
        return all(pos is not None for pos, _ in self.read())

    def describe(self):
        return f'TF ({SIM_WORLD_FRAME} -> cfX), simulation' if self.sim else '/cfX/pose'


class FlightMonitor:
    """Polls every drone's pose and trips if two get too close or one is lost."""

    def __init__(self, timeHelper, source):
        self.timeHelper = timeHelper
        self.source = source
        self.names = source.names
        self.tripped = False
        self.reason = ''

    def _trip(self, reason):
        if not self.tripped:
            self.tripped = True
            self.reason = reason
            print(f'\n*** ABORT: {reason} -- landing immediately ***')

    def poll(self):
        """Check once. Returns False if the show must stop."""
        readings = self.source.read()

        lost = [n for n, (pos, _) in zip(self.names, readings) if pos is None]
        if lost:
            self._trip(f'no position for {", ".join(lost)}')
            return False
        positions = np.array([pos for pos, _ in readings], dtype=float)

        if len(positions) > 1:
            d = np.linalg.norm(positions[:, None, :] - positions[None, :, :], axis=-1)
            d[np.triu_indices(len(positions))] = np.inf     # ignore self-pairs
            i, j = np.unravel_index(np.argmin(d), d.shape)
            if d[i, j] < SEPARATION_ABORT:
                self._trip(f'{self.names[i]} and {self.names[j]} are '
                           f'{d[i, j]:.2f} m apart (limit {SEPARATION_ABORT:.2f} m)')

        if POSE_TIMEOUT is not None:
            now = self.timeHelper.time()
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


def safe_sleep(timeHelper, monitor, duration):
    """Sleep while polling the watchdog. Returns False if the show must stop.

    The final nap is clipped to the deadline: sleeping a whole poll period
    regardless would overshoot every one of the ~90 spin steps and the turn
    would visibly outlast ROTATE_TIME.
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
        timeHelper.sleep(min(1.0 / POLL_RATE_HZ, remaining))


def land_all(allcfs, timeHelper, duration):
    allcfs.land(targetHeight=LAND_HEIGHT, duration=duration)
    timeHelper.sleep(duration + 1.0)
    try:
        allcfs.arm(False)
    except Exception:
        pass        # brushed Crazyflies (cf21) have no arming service


# ---------------------------------------------------------------------------

def main():
    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    allcfs = swarm.allcfs

    if not allcfs.crazyflies:
        raise SystemExit('ABORT: no Crazyflies found. Is crazyflie_server running '
                         'and are the robots enabled in crazyflies.yaml?')

    sim = '--sim' in sys.argv or bool(allcfs.get_parameter('use_sim_time').value)
    if sim:
        print('Simulation detected (use_sim_time is set).')

    cfs = list(allcfs.crazyflies)
    if N_DRONES is not None and len(cfs) != N_DRONES:
        raise SystemExit(f'ABORT: this show wants exactly {N_DRONES} drones -- '
                         f'{len(cfs)} were found. Enable or disable robots in '
                         'crazyflies.yaml, or set N_DRONES to None.')

    source = PoseSource(allcfs, cfs, [cf.prefix[1:] for cf in cfs], sim=sim)

    # Wait for the first position from every drone: absolute goTo and the
    # watchdog are both worthless without tracking, and the spin is built out
    # of these measurements.
    print(f'Waiting for positions from all Crazyflies via {source.describe()}...')
    deadline = timeHelper.time() + 10.0
    while timeHelper.time() < deadline and not source.ready():
        timeHelper.sleepForRate(20.0)
    missing = sorted(n for n, (pos, _) in zip(source.names, source.read()) if pos is None)
    if missing and sim:
        raise SystemExit(f'ABORT: no TF for {{{",".join(missing)}}} under '
                         f'\'{SIM_WORLD_FRAME}\'. Is the sim running, and does '
                         'SIM_WORLD_FRAME match world_tf_name in server.yaml?')
    if missing:
        raise SystemExit(f'ABORT: no pose on /{{{",".join(missing)}}}/pose. Check the '
                         'Lighthouse/mocap system and firmware_logging in crazyflies.yaml.')

    # The formation is wherever the drones actually are, and the axis it turns
    # about is the mean of those positions. Nothing is read from
    # crazyflies.yaml and no drone is assigned a role: put them down anywhere.
    measured = np.array([pos for pos, _ in source.read()], dtype=float)
    start_xy = measured[:, :2]
    centre = start_xy.mean(axis=0)
    gaps = np.linalg.norm(start_xy[:, None, :] - start_xy[None, :, :], axis=-1)
    gaps[np.triu_indices(len(start_xy))] = np.inf

    print(f'Using {len(cfs)} Crazyflies: {source.names}')
    for name, (x, y, z) in zip(source.names, measured):
        print(f'  {name}: ({x:+.2f}, {y:+.2f}, {z:.2f})')
    print(f'Spin centre ({centre[0]:+.2f}, {centre[1]:+.2f}), '
          f'radii {", ".join(f"{r:.2f}" for r in np.linalg.norm(start_xy - centre, axis=1))} m')
    # A rigid turn changes no pairwise distance, so this one number describes
    # the whole show. It is printed, not enforced -- check it before arming.
    print(f'Closest pair on the ground: {gaps.min():.2f} m '
          f'(watchdog trips below {SEPARATION_ABORT:.2f} m; a rigid spin keeps it)')

    steps = build_show(start_xy, centre)
    total = (1.0 + TAKEOFF_TIME + 1.0 + sum(d + h for _, _, d, h in steps)
             + (len(cfs) - 1) * LAND_STAGGER + LAND_TIME + 1.0)
    print(f'Show plan: {ROTATE_REVOLUTIONS:g} turns in {ROTATE_TIME:.0f} s, '
          f'{total:.1f} s from arming to motors off')

    if sim:
        print('Simulation: skipping the pre-flight prompt.')
    else:
        input('Press Enter to arm and fly, Ctrl-C to abort... ')

    monitor = FlightMonitor(timeHelper, source)
    try:
        try:
            allcfs.arm(True)
            timeHelper.sleep(1.0)
        except Exception:
            pass    # brushed Crazyflies (cf21) have no arming service

        print('takeoff')
        allcfs.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=TAKEOFF_TIME)
        ok = safe_sleep(timeHelper, monitor, TAKEOFF_TIME + 1.0)

        for label, targets, duration, hold in steps:
            if not ok:
                break
            if not label.startswith('spin'):
                print(label)            # the spin segments are too chatty
            # Unicast absolute goTo rather than the broadcast allcfs.goTo(),
            # which is relative-only: absolute targets self-correct. yaw=0 is
            # absolute too, so every drone faces +X while the pattern turns.
            for cf, target in zip(cfs, targets):
                cf.goTo(target, yaw=0.0, duration=duration)
            ok = safe_sleep(timeHelper, monitor, duration + hold)

        if ok:
            # Land where the spin left them -- straight down, no return leg.
            print('landing')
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
            land_all(allcfs, timeHelper, EMERGENCY_LAND_TIME)

    except KeyboardInterrupt:
        print('\nInterrupted -- landing all')
        land_all(allcfs, timeHelper, EMERGENCY_LAND_TIME)

    if monitor.tripped:
        print(f'Show aborted: {monitor.reason}.')
    else:
        print('Show complete.')


if __name__ == '__main__':
    main()
