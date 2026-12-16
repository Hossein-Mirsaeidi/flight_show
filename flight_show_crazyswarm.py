# -*- coding: utf-8 -*-
"""
Crazyswarm2 flight show: take off as a cross, open into a ring with one drone
above it and one orbiting below it, turn for 30 s, return to the cross, land.
No LEDs.

RUNNING IT (real drones)
  1. ros2 launch crazyflie launch.py          (crazyflie_server + Lighthouse/mocap)
  2. source ~/crazyswarm2_ws/install/setup.bash
  3. python3 flight_show_crazyswarm.py

RUNNING IT (simulation -- no hardware, no radio)
  Two terminals, the form the crazyswarm2 docs use for a script that is not
  installed in a package (imrclab.github.io/crazyswarm2/usage.html):

    [term 1]$ ros2 launch crazyflie launch.py backend:=sim rviz:=True
    [term 2]$ python3 flight_show_crazyswarm.py --ros-args -p use_sim_time:=True

  use_sim_time is what the docs pass to `ros2 run`, and it is not optional:
  crazyflie_sim runs its own /clock, so without it this script's clock and the
  pose timestamps are decades apart and the staleness watchdog trips at once
  (it says so, rather than leaving you guessing). It is also how the script
  knows it is in simulation -- see SIMULATION MODE below.

  To get the documented one-liner instead, install this file as a
  crazyflie_examples script (cp it to
  crazyflie_examples/crazyflie_examples/flight_show.py, add
  `flight_show = crazyflie_examples.flight_show:main` to that package's
  setup.cfg console_scripts, colcon build --symlink-install), then:

    ros2 launch crazyflie_examples launch.py script:=flight_show backend:=sim

SIMULATION MODE
  Simulation is detected from the use_sim_time parameter, which both commands
  above set -- there is no flag to remember, and the one-liner has no way to
  pass one. (--sim forces it on anyway, for odd setups.) It changes two things:
    - Positions come from TF (<world frame> -> cfX) instead of /cfX/pose.
      crazyflie_sim publishes no pose topic at all, so cf.position would
      otherwise sit at (0, 0, 0) forever and the show would refuse to start.
    - The pre-flight checklist prompt is skipped.
  Everything else -- the plan, the bounds and clearance checks, the watchdog,
  the CSV logs -- is the same code in sim as on hardware, which is the point
  of rehearsing in it.

THE SHOW
  The cross is wherever the drones actually are: their measured start
  positions, read at startup, are the cross. Nothing is hard-coded, so the
  layout in crazyflies.yaml is the layout that flies.

  Nor does it matter which drone is on which pad. Each drone is matched to the
  initial_position it is nearest to (match_start_slots), so the yaml describes
  the SET of start points, not which robot sits on each one -- put them out in
  any order and the script reports the pairing it found.

  The shape starts from an equal-edged bipyramid and then breaks it on
  purpose. With five drones the bipyramid would be a three-drone ring of
  radius EDGE/sqrt(3) at SHOW_HEIGHT with one drone EDGE*sqrt(2/3) above the
  centre and one the same distance below -- and those two would be STACKED on
  the spin axis, 0.82 m apart, the lower one sitting in the upper one's
  downwash for the whole 30 s. That is the one hazard the geometry could not
  fix: raising EDGE raises both drones together.

  So the lower drone is taken off the axis. It keeps its height
  (SHOW_HEIGHT - EDGE*sqrt(2/3), 0.34 m here) but flies out to ORBIT_RADIUS
  (0.6 m) and orbits the formation centre CLOCKWISE while the ring and the
  upper apex turn anticlockwise. Nothing is stacked, the lower drone is never
  under the upper one, and counter-rotating means it passes beneath each ring
  drone briefly rather than trailing under one.

  The cost is that the shape is no longer rigid: the ring, the upper apex and
  all their mutual distances still are, but the distances from the lower
  drone to everyone else change through the spin. check_clearance walks every
  one of the 90 spin steps and refuses the show if any pair ever comes within
  MIN_SEPARATION, so this is checked rather than assumed. With the values
  above the tightest moment is the lower drone passing under a ring drone:
  0.31 m of horizontal gap and 0.41 m of height, about 0.51 m apart.

  Two consequences worth knowing before flying it:

  - ORBIT_RADIUS, not EDGE, now sets the widest point: the show spans 1.2 m
    across (the lower drone's orbit) rather than 0.58 m. It is still the
    height that binds, but check the cage in x and y too if you raise it.
  - The upper apex sits at SHOW_HEIGHT + 0.41 m and the lower drone at
    SHOW_HEIGHT - 0.41 m. With SHOW_HEIGHT = 0.75 that is 1.16 m and 0.34 m,
    inside MAX_FLIGHT_HEIGHT (1.20 m) with about 4 cm to spare. That 4 cm is
    the whole margin: raise SHOW_HEIGHT or EDGE and the show is refused
    before takeoff. The cage roof (SAFE_BOUNDS z_max, 1.50 m) sits higher
    again, and is what the in-flight watchdog lands everyone for.

SAFETY (see CRAZYFLIE_LAB_SAFETY_FA.md) -- every show, not just the first:
  - SAFE_BOUNDS below is the surveyed cage from cage_size.m minus a 0.15 m
    margin. CONFIRM the Lighthouse/mocap world origin and axes line up with
    those numbers; a rotated or shifted origin makes them meaningless.
  - Two ceilings, and they do different jobs. MAX_FLIGHT_HEIGHT (1.20 m) is
    what the show is planned against: no waypoint may be above it. z_max
    (1.50 m) is the cage roof: a drone that actually reaches it is landed.
    Measure the real ceiling clearance and set both from it -- and if
    MAX_FLIGHT_HEIGHT changes, SHOW_HEIGHT has to follow, since the upper
    apex sits SHOW_HEIGHT + EDGE*sqrt(2/3) up.
  - The show is refused before takeoff if any waypoint leaves SAFE_BOUNDS or
    if any two drones would pass closer than MIN_SEPARATION. If it is refused
    for bounds, the printout gives the largest scale factor that would fit.
  - Flight positions can be logged to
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

# Surveyed cage (cage_size.m inner rectangle: x in [-1.63, 2.12],
# y in [-0.69, 1.12]) minus a 0.15 m margin. This is the cage itself: a drone
# that leaves it in flight is emergency-landed by the watchdog.
SAFE_BOUNDS = {'x_min': -1.5, 'x_max': 1.5,
               'y_min': -1.5, 'y_max': 1.5,
               'z_min': 0.00, 'z_max': 1.50}

# The drones are held below this, well under the cage ceiling above: no
# planned waypoint may be higher, and the show is refused before takeoff if
# one is. Raise it to SAFE_BOUNDS['z_max'] to fly the full height of the cage.
MAX_FLIGHT_HEIGHT = 1.20

TAKEOFF_HEIGHT = 0.5    # m, absolute hover height right after takeoff
SHOW_HEIGHT = 0.75      # m, absolute cruising height for the show -- the
                        # ring flies here, the upper apex and the orbiting
                        # lower drone sit SHOW_HEIGHT +/- EDGE*sqrt(2/3)
                        # (+/- 0.41 m for EDGE = 0.5), so the top drone
                        # reaches 1.16 m and stays under MAX_FLIGHT_HEIGHT.
                        # Raising either this or EDGE raises the upper apex;
                        # check_bounds refuses the show if it pokes through,
                        # so the limit cannot be missed.
LAND_HEIGHT = 0.04      # m, land() target -- a few cm above the floor
TAKEOFF_TIME = 2.0      # s
RISE_TIME = 1.5         # s, takeoff height -> show height
LAND_TIME = 2.0         # s
LAND_STAGGER = 0.3      # s, delay between each drone's landing
EMERGENCY_LAND_TIME = 1.5   # s, faster descent when the watchdog trips

# --- The cross -------------------------------------------------------------
# Not a setting: the cross is measured at startup. CROSS_ARM only sizes the
# layout the script suggests, and START_TOLERANCE only sizes a printed warning.
CROSS_ARM = 0.5         # m, suggested arm length of the start cross
HUB_RADIUS = 0.2        # m, a drone starting this close to the formation
                        # centre is the hub and never moves horizontally
START_TOLERANCE = 0.35  # m, warn if a drone is further than this from the
                        # initial_position it is matched to in crazyflies.yaml.
                        # A warning, NOT an abort: the show is built from the
                        # measured cross, so a stale yaml is cosmetic. Which
                        # drone stands on which pad does not matter either --
                        # see match_start_slots.

# --- The shape and its spin -----------------------------------------------
EDGE = 0.5              # m, the ring edge, and the ring-to-upper-apex edge.
                        # With 5 drones the ring has 3 sides; 6 drones give a
                        # square ring, 7 a pentagonal one. It also fixes the
                        # heights: the upper apex and the lower drone sit
                        # sqrt(EDGE^2 - R^2) above and below SHOW_HEIGHT.
                        # The lower drone's edges are NOT EDGE -- it is off
                        # the axis at ORBIT_RADIUS. See the docstring.
BASE_PHASE = math.pi / 2    # rad, angle of the first base vertex (90 deg, to
                            # match the A/B/C at 90/210/330 in the sketch)
MORPH_TIME = 3.0        # s, time to open into the shape / close back
MORPH_SEGMENTS = 6      # sub-steps per morph, so the arms sweep round the
                        # centre instead of cutting across it -- see morph_path
MORPH_HOLD = 1.5        # s, hold each shape so the audience can read it
ROTATE_TIME = 30.0      # s, how long the shape turns
ROTATE_REVOLUTIONS = 2.0    # full turns during ROTATE_TIME (2 turns of a
                            # 0.5 m radius is about 0.21 m/s -- gentle)
ROTATE_SEGMENTS = 90    # straight segments approximating the spin (8 deg each)

# --- The lower drone's orbit ----------------------------------------------
# The two apexes of a true bipyramid are stacked on the spin axis, which puts
# the lower one in the upper one's downwash for the whole 30 s. So the lower
# one does not sit on the axis at all: it is flown out to ORBIT_RADIUS and
# orbits the formation centre the OTHER way round while everyone else spins.
# That is why this is no longer a bipyramid -- the shape has one vertex off
# the axis, and the ring-to-lower-drone distances change through the spin
# (check_clearance scores every one of them, step by step, before takeoff).
ORBIT_RADIUS = 0.5      # m, radius of the lower drone's orbit about the centre
ORBIT_PHASE = BASE_PHASE + math.pi      # rad, where it starts -- opposite the
                                        # first ring vertex, so it is as far
                                        # from the ring as it can begin
ORBIT_CLOCKWISE = True  # orbit CW while the ring spins CCW. Counter-rotating
                        # means the lower drone passes under each ring drone
                        # sooner, but never lingers beneath one.
FINALE_HOLD = 1.0       # s, hold before landing

MIN_SEPARATION = 0.2   # m, refuse to fly if any planned path gets closer
SEPARATION_ABORT = 0.20 # m, land everyone if two drones actually get this close

SIM_WORLD_FRAME = 'world'   # sim only: TF parent frame the simulator broadcasts
                            # (world_tf_name / reference_frame in the yamls)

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

# One command for the whole swarm: `targets` is an (n, 3) array of absolute
# world positions, one row per drone, in the same order as the `cfs` list.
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
    """Centre of the cross: the mean of where the drones actually are."""
    return np.asarray(start_xy, dtype=float).mean(axis=0)


def hub_mask(start_xy, centre):
    """Which drones sit at the middle of the cross and so never move sideways."""
    return np.linalg.norm(np.asarray(start_xy, dtype=float) - centre, axis=1) < HUB_RADIUS


def formation_vertices(n, centre):
    """The n vertices of the show shape, plus each one's spin direction.

    A ring of n - 2 drones at SHOW_HEIGHT with every ring edge and every
    ring-to-apex edge equal to EDGE:

        ring radius R = EDGE / (2 sin(pi / k))      for a k-sided ring
        apex height   h = sqrt(EDGE^2 - R^2)

    h is only real while R < EDGE, i.e. for a 3, 4 or 5 sided ring, so this
    sizing exists for 5, 6 or 7 drones. Five gives R = EDGE / sqrt(3) and
    h = EDGE * sqrt(2/3) ~ 0.41 m for EDGE = 0.5.

    The upper apex sits on the spin axis above the centre, as in a bipyramid.
    The LOWER one does not: stacking the two of them on one vertical line is
    what put the lower drone in the upper one's downwash, so instead it is
    placed at ORBIT_RADIUS from the centre, at the same height it would have
    had (SHOW_HEIGHT - h), and it orbits the other way round. The shape is
    therefore not a bipyramid and its lower edges are not EDGE -- the ring
    edges and the upper apex's edges still are.

    Returns (vertices, spin), where spin[i] is +1 for a vertex that turns with
    the formation and -1 for one that turns against it.
    """
    k = n - 2
    if not 3 <= k <= 5:
        raise SystemExit(f'ABORT: the ring needs 3, 4 or 5 sides with every edge '
                         f'equal, so 5, 6 or 7 drones -- {n} were found.')
    radius = EDGE / (2 * math.sin(math.pi / k))
    height = math.sqrt(EDGE ** 2 - radius ** 2)
    ring = [[centre[0] + radius * math.cos(BASE_PHASE + 2 * math.pi * i / k),
             centre[1] + radius * math.sin(BASE_PHASE + 2 * math.pi * i / k),
             SHOW_HEIGHT] for i in range(k)]
    apex = [centre[0], centre[1], SHOW_HEIGHT + height]
    lower = [centre[0] + ORBIT_RADIUS * math.cos(ORBIT_PHASE),
             centre[1] + ORBIT_RADIUS * math.sin(ORBIT_PHASE),
             SHOW_HEIGHT - height]
    spin = np.ones(n)
    spin[-1] = -1.0 if ORBIT_CLOCKWISE else 1.0
    return np.array(ring + [apex, lower]), spin


def rotate_about(points, centre, angle, spin=None):
    """Turn points about the vertical axis through `centre` by `angle`.

    `spin` gives each point its own multiple of `angle`: +1 turns with the
    formation, -1 against it. With spin all +1 this is a rigid rotation and no
    pairwise distance changes; with the lower drone at -1 the ring, the upper
    apex and their mutual distances are still rigid, and only the distances
    between the lower drone and the rest vary -- which is what the pre-flight
    clearance check is measuring when it walks the spin steps.

    The upper apex is on the axis, so it holds station whatever its spin is.
    """
    out = np.array(points, dtype=float)
    a = np.full(len(out), angle, dtype=float)
    if spin is not None:
        a = a * np.asarray(spin, dtype=float)
    c, s_ = np.cos(a), np.sin(a)
    dx, dy = out[:, 0] - centre[0], out[:, 1] - centre[1]
    out[:, 0] = centre[0] + dx * c - dy * s_
    out[:, 1] = centre[1] + dx * s_ + dy * c
    return out


def _polar(points, centre):
    """Radius and angle of each drone about the formation centre."""
    d = np.asarray(points, dtype=float) - centre
    return np.linalg.norm(d, axis=1), np.arctan2(d[:, 1], d[:, 0])


def morph_path(a, b, centre, segments, z_first):
    """Intermediate shapes sweeping from shape a to shape b, height first or last.

    Two things make a straight-line morph dangerous here, and both are fixed
    by how this path is built.

    Horizontally, it interpolates in polar coordinates, so a drone swings
    round the centre at its own radius instead of cutting the chord across
    the middle where another drone may be sitting.

    Vertically, the two apex drones end up on the SAME vertical line, so the
    order of the vertical and horizontal halves of the move decides whether
    they ever meet. Opening the cross, the heights are taken first
    (z_first=True): the apex pair is already EDGE * sqrt(8/3) apart in z before
    either of them is over the centre. Closing back, the order is reversed
    (z_first=False): they separate horizontally first and only then return to
    show height. Doing it the other way round in either case aims the two of
    them at the same point.
    """
    ra, ta = _polar(a[:, :2], centre)
    rb, tb = _polar(b[:, :2], centre)
    dtheta = (tb - ta + math.pi) % (2 * math.pi) - math.pi    # shortest way round
    za, zb = a[:, 2], b[:, 2]

    shapes = []
    for k in range(1, segments + 1):
        t = k / segments
        early = min(1.0, t / 0.5)               # finishes at the halfway point
        late = max(0.0, (t - 0.5) / 0.5)        # starts at the halfway point
        fz, fxy = (early, late) if z_first else (late, early)
        r, th, z = ra + (rb - ra) * fxy, ta + dtheta * fxy, za + (zb - za) * fz
        shapes.append(np.column_stack([centre[0] + r * np.cos(th),
                                       centre[1] + r * np.sin(th), z]))
    return shapes


def path_clearance(a, b, steps=40):
    """Smallest distance between any two drones while moving from a to b.

    Works on (n, 2) or (n, 3) arrays. goTo flies a smooth polynomial rather
    than an exact straight line, so this is an approximation -- but the legs
    are short and near-straight, and it catches the real failure mode (two
    drones crossing the formation and passing through each other).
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


def _morph_clearance(a, b, centre, z_first, steps):
    """Tightest separation along a staged morph from a to b."""
    legs = [a] + morph_path(a, b, centre, MORPH_SEGMENTS, z_first)
    return min(path_clearance(x, y, steps=steps) for x, y in zip(legs, legs[1:]))


def assign_vertices(cross, vertices, spin, centre, spin_angle, steps=10):
    """Decide which drone flies to which vertex, and so which one orbits.

    Which drone takes the upper apex, which takes the orbiting lower vertex
    and which take the ring is not cosmetic: the obvious "nearest vertex"
    choice can send a drone clean across the formation. Every assignment is
    tried (120 for five drones) and the one whose morphs keep the drones
    furthest apart wins. Both morphs are scored, since opening and closing
    stage their vertical and horizontal halves in opposite orders and so are
    not each other's reverse.

    Returns the reordered (vertices, spin) -- the spin direction belongs to
    the vertex, so it has to follow the same permutation.
    """
    n = len(cross)
    if n > 6:       # 7! = 5040 assignments x two sampled morphs is too slow
        print(f'Warning: {n} drones -- using the naive vertex order.')
        return vertices, spin

    def score(perm):
        idx = list(perm)
        cand, cand_spin = vertices[idx], spin[idx]
        return min(_morph_clearance(cross, cand, centre, True, steps),
                   _morph_clearance(rotate_about(cand, centre, spin_angle, cand_spin),
                                    cross, centre, False, steps))

    best = list(max(permutations(range(n)), key=score))
    return vertices[best], spin[best]


def build_show(start_xy):
    """Build the whole show as a list of Steps of absolute world targets.

    Everything is planned up front so the pre-flight checks can run on the
    exact waypoints that will be flown.
    """
    n = len(start_xy)
    centre = formation_centre(start_xy)
    cross = np.column_stack([np.asarray(start_xy, dtype=float),
                             np.full(n, SHOW_HEIGHT)])
    total_angle = 2 * math.pi * ROTATE_REVOLUTIONS
    vertices, spin = formation_vertices(n, centre)
    shape, spin = assign_vertices(cross, vertices, spin, centre, total_angle)
    steps = []

    def add(label, targets, duration, hold=0.0):
        steps.append(Step(label, np.asarray(targets, dtype=float), duration, hold))

    # Rise from the takeoff hover to show height, still in the cross.
    add('rise to show height', cross, RISE_TIME)

    # Open the cross into the show shape: heights first, then the horizontal
    # sweep, so the upper apex and the lower drone are never at the same
    # height while one is over the other (see morph_path).
    for k, mid in enumerate(morph_path(cross, shape, centre, MORPH_SEGMENTS, True), 1):
        last = k == MORPH_SEGMENTS
        add('form the shape' if last else f'opening {k}/{MORPH_SEGMENTS}',
            mid, MORPH_TIME / MORPH_SEGMENTS, MORPH_HOLD if last else 0.0)

    # Spin it about the vertical axis through the formation centre. The ring
    # and the upper apex turn together, so their distances are fixed for the
    # whole 30 s; the lower drone orbits the other way at ORBIT_RADIUS, well
    # clear of the axis and so out of the upper apex's downwash.
    segment_time = ROTATE_TIME / ROTATE_SEGMENTS
    for k in range(1, ROTATE_SEGMENTS + 1):
        add(f'spin {k}/{ROTATE_SEGMENTS}',
            rotate_about(shape, centre, total_angle * k / ROTATE_SEGMENTS, spin),
            segment_time)

    # Close back into the cross, so every drone lands near its own pad. This
    # time the horizontal move comes first and the heights last -- the reverse
    # staging, for the same reason.
    spun = rotate_about(shape, centre, total_angle, spin)
    for k, mid in enumerate(morph_path(spun, cross, centre, MORPH_SEGMENTS, False), 1):
        last = k == MORPH_SEGMENTS
        add('back to the cross' if last else f'closing {k}/{MORPH_SEGMENTS}',
            mid, MORPH_TIME / MORPH_SEGMENTS, MORPH_HOLD if last else 0.0)
    add('hold', cross, FINALE_HOLD)
    return steps


# ---------------------------------------------------------------------------
# Pre-flight checks -- run on the plan itself, before anything takes off.
# ---------------------------------------------------------------------------

def match_start_slots(measured_xy, declared_xy):
    """Work out which initial_position each drone is actually standing on.

    The drones do not have to be laid out in yaml order: any drone may be put
    on any pad, and this pairs each one with the pad it is nearest. Returns
    slots, where slots[i] is the index of the declared position matched to
    drone i.

    It is a full assignment rather than a per-drone nearest lookup, because
    those are not the same thing. Two drones can both be closest to the same
    pad -- one drone left out of the cage, or two set down beside each other
    -- and picking each drone's nearest independently would hand that pad to
    both of them and leave the empty pad, and so the mistake, unnoticed. Every
    pairing is tried and the one with the smallest worst offset wins, ties
    broken on the total, which gives each drone its nearest pad whenever the
    pads can be shared out that way at all.

    Note for mocap rigs that identify drones by initial position: swapping two
    drones is invisible to this script (it flies the measured positions) but
    not to crazyflie_server, which pairs marker clouds to drones by these same
    yaml numbers. On Lighthouse, where each drone estimates its own pose, the
    order truly does not matter.
    """
    cost = np.linalg.norm(np.asarray(measured_xy, dtype=float)[:, None, :]
                          - np.asarray(declared_xy, dtype=float)[None, :, :], axis=-1)
    n = len(cost)
    if n <= 8:      # 8! = 40320 pairings, a few ms
        return list(min(permutations(range(n)),
                        key=lambda p: (max(cost[i, p[i]] for i in range(n)),
                                       sum(cost[i, p[i]] for i in range(n)))))

    # Too many drones to enumerate (the show itself refuses more than seven,
    # but the check runs first): take the closest drone/pad pair, then the
    # closest of what is left, and so on.
    slots = [-1] * n
    taken = set()
    for i, j in sorted(np.ndindex(cost.shape), key=lambda ij: cost[ij]):
        if slots[i] == -1 and j not in taken:
            slots[i] = j
            taken.add(j)
    return slots


def suggest_layout(n):
    """Print a cross the cage is happy with, as crazyflies.yaml lines."""
    cx = (SAFE_BOUNDS['x_min'] + SAFE_BOUNDS['x_max']) / 2
    cy = (SAFE_BOUNDS['y_min'] + SAFE_BOUNDS['y_max']) / 2
    print(f'Suggested start cross (arms {CROSS_ARM} m, centred in the cage) -- '
          'initial_position in crazyflies.yaml:')
    arms = [(cx + CROSS_ARM, cy), (cx, cy + CROSS_ARM),
            (cx - CROSS_ARM, cy), (cx, cy - CROSS_ARM)]
    layout = ([(cx, cy)] + arms) if n == 5 else arms[:n] if n <= 4 else [(cx, cy)] + arms
    for x, y in layout[:n]:
        print(f'    [{x:.2f}, {y:.2f}, 0.0]')


def check_clearance(steps, takeoff_targets):
    """Sample every leg of the plan and report the tightest squeeze."""
    if len(takeoff_targets) < 2:
        print('Clearance check: single drone, nothing to collide with')
        return True

    waypoints = [takeoff_targets] + [s.targets for s in steps]
    labels = ['takeoff'] + [s.label for s in steps]

    worst, worst_where = float('inf'), ''
    for i in range(len(waypoints) - 1):
        d = path_clearance(waypoints[i], waypoints[i + 1])
        if d < worst:
            worst, worst_where = d, f'{labels[i]} -> {labels[i + 1]}'

    ok = worst >= MIN_SEPARATION
    print(f'Clearance check: tightest separation {worst:.2f} m '
          f'(during {worst_where}), limit {MIN_SEPARATION:.2f} m -- '
          f'{"OK" if ok else "TOO CLOSE"}')
    return ok


def _max_scale(targets_xy, centre):
    """Largest factor the show could be scaled by and still fit SAFE_BOUNDS."""
    scale = float('inf')
    for (x, y) in targets_xy:
        for value, c, lo, hi in ((x, centre[0], SAFE_BOUNDS['x_min'], SAFE_BOUNDS['x_max']),
                                 (y, centre[1], SAFE_BOUNDS['y_min'], SAFE_BOUNDS['y_max'])):
            d = value - c
            if abs(d) < 1e-9:
                continue
            limit = (hi - c) / d if d > 0 else (lo - c) / d
            scale = min(scale, limit)
    return scale


def check_bounds(steps, centre):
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
        scale = _max_scale(targets[:, :2], centre)
        print(f'              DOES NOT FIT. Horizontally the shape would have to '
              f'shrink by about {scale:.2f}x (EDGE {EDGE * scale:.2f} m), or the '
              f'cross has to move toward the middle of the cage. If it is z that '
              f'does not fit, change SHOW_HEIGHT or EDGE: the upper apex and '
              f'the lower drone sit SHOW_HEIGHT +/- sqrt(EDGE^2 - R^2). '
              f'Horizontally it is ORBIT_RADIUS ({ORBIT_RADIUS:.2f} m), not EDGE, '
              f'that sets the widest point.')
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
    """Polls /cfX/pose: logs it, and trips if anything looks unsafe.

    Replaces the cflib version's background log thread. Because one script sees
    every drone's position, it can also check how close the drones really are
    to each other, not just where they are in the cage.
    """

    def __init__(self, timeHelper, source):
        self.timeHelper = timeHelper
        self.source = source
        self.names = source.names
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
            print(f'!! {reason} -- EMERGENCY LANDING ALL')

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
    ~100 steps of a show adds several seconds -- the spin would visibly
    outlast ROTATE_TIME.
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


def land_all(allcfs, timeHelper, duration):
    allcfs.land(targetHeight=LAND_HEIGHT, duration=duration)
    timeHelper.sleep(duration + 1.0)
    try:
        allcfs.arm(False)
    except Exception:
        pass        # brushed Crazyflies (cf21) have no arming service


# ---------------------------------------------------------------------------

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
    # watchdog are both worthless without tracking.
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

    # Order the drones around the cross -- arms anticlockwise from +X, hub
    # last. The landing stagger follows this order, and it is the order the
    # formation vertices are indexed in.
    start_xy = np.array([pos[:2] for pos, _ in source.read()], dtype=float)
    centre = formation_centre(start_xy)
    hubs = hub_mask(start_xy, centre)
    angles = np.arctan2(start_xy[:, 1] - centre[1], start_xy[:, 0] - centre[0])
    order = np.lexsort((angles, hubs))      # hubs sort last, arms by angle
    cfs = [cfs[i] for i in order]
    source.reorder(order)
    start_xy = start_xy[order]
    hubs = hubs[order]
    names = source.names
    n = len(cfs)

    print(f'Using {n} Crazyflies, in cross order: {names}')
    print(f'Cross centre ({centre[0]:+.2f}, {centre[1]:+.2f}), '
          f'hub: {[n_ for n_, h in zip(names, hubs) if h] or "none"}')
    suggest_layout(n)

    # Report the measured positions against crazyflies.yaml. This is
    # information, not a gate: the cross, the shape and every check that
    # matters are built from the measured positions, so the drones are
    # assigned automatically wherever they happen to be standing and a stale
    # yaml only costs a printed warning. What it does NOT check is which drone
    # is where -- each drone is matched to the initial_position nearest to it,
    # so the pads can be filled in any order.
    measured = np.array([pos for pos, _ in source.read()], dtype=float)
    declared = np.array([cf.initialPosition for cf in cfs], dtype=float)
    slots = match_start_slots(measured[:, :2], declared[:, :2])

    bad = []
    swapped = []
    for i, (name, j) in enumerate(zip(names, slots)):
        error = np.linalg.norm(measured[i, :2] - declared[j, :2])
        whose = '' if j == i else f" = {names[j]}'s"
        print(f'  {name}: measured ({measured[i, 0]:+.2f}, {measured[i, 1]:+.2f}, '
              f'{measured[i, 2]:.2f})  yaml ({declared[j, 0]:+.2f}, '
              f'{declared[j, 1]:+.2f}){whose}  offset {error:.2f} m')
        if error > START_TOLERANCE:
            bad.append(f'{name} ({error:.2f} m)')
        if j != i:
            swapped.append(f"{name} on {names[j]}'s pad")
    if swapped:
        print(f'  Not in yaml order ({", ".join(swapped)}) -- fine, the show '
              'flies the measured positions.')
    if bad:
        print(f'  NOTE: {", ".join(bad)} further than START_TOLERANCE='
              f'{START_TOLERANCE} m from the nearest free initial_position in '
              'crazyflies.yaml -- flying the measured positions anyway. Update '
              'the yaml if these offsets are permanent; if they are a surprise, '
              'stop and check the tracking before the checklist prompt.')

    # Build the whole show, then check it.
    steps = build_show(start_xy)
    takeoff_targets = np.column_stack([start_xy, np.full(n, TAKEOFF_HEIGHT)])
    # Arming, takeoff, every step, the staggered landing and its settle.
    total = (1.0 + TAKEOFF_TIME + 1.0 + sum(s.duration + s.hold for s in steps)
             + (n - 1) * LAND_STAGGER + LAND_TIME + 1.0)
    print(f'Show plan: {len(steps)} steps, {total:.1f} s from arming to motors off '
          f'({ROTATE_TIME:.0f} s of it spinning)')
    bounds_ok = check_bounds(steps, centre)
    clearance_ok = check_clearance(steps, takeoff_targets)
    if not (bounds_ok and clearance_ok):
        raise SystemExit('ABORT: the show does not fit the cage or the drones come '
                         'too close. Adjust the config above and re-run.')

    if sim:
        print('Simulation: skipping the pre-flight checklist prompt.')
    else:
        input('Press Enter once the pre-flight checklist '
              '(CRAZYFLIE_LAB_SAFETY_FA.md) is complete...')

    monitor = FlightMonitor(timeHelper, source)
    monitor.start()
    try:
        try:
            allcfs.arm(True)
            timeHelper.sleep(1.0)
        except Exception:
            pass    # brushed Crazyflies (cf21) have no arming service

        print('takeoff')
        monitor.label = 'takeoff'
        allcfs.takeoff(targetHeight=TAKEOFF_HEIGHT, duration=TAKEOFF_TIME)
        ok = safe_sleep(timeHelper, monitor, TAKEOFF_TIME + 1.0)

        for step in steps:
            if not ok:
                break
            monitor.label = step.label
            if not step.label.startswith(('spin', 'opening', 'closing')):
                print(step.label)       # the spin segments are too chatty
            # Unicast absolute goTo rather than the broadcast allcfs.goTo():
            # the broadcast is relative-only, so a drone that lags carries the
            # error forward, and the pre-flight bounds check would no longer
            # describe where the drones actually go. Absolute targets
            # self-correct and are exactly what was checked. yaw=0 is absolute
            # too, so every drone faces +X for the whole show.
            for cf, target in zip(cfs, step.targets):
                cf.goTo(target, yaw=0.0, duration=step.duration)
            ok = safe_sleep(timeHelper, monitor, step.duration + step.hold)

        if ok:
            print('landing')
            monitor.label = 'landing'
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
            monitor.label = 'emergency'
            land_all(allcfs, timeHelper, EMERGENCY_LAND_TIME)

    except KeyboardInterrupt:
        print('\nInterrupted -- landing all')
        monitor.label = 'interrupted'
        land_all(allcfs, timeHelper, EMERGENCY_LAND_TIME)
    finally:
        monitor.close()

    if monitor.tripped:
        print(f'Show aborted: {monitor.reason}. Check the flight logs before flying again.')
    else:
        print('Show complete.')


if __name__ == '__main__':
    main()
