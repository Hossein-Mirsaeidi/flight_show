# Crazyflie flight show — spinning bipyramid

A [Crazyswarm2](https://imrclab.github.io/crazyswarm2/) flight show for a small
Crazyflie swarm. The drones take off in the cross they are already standing in,
open into a bipyramid whose every edge is the same length, spin that shape about
its vertical axis for 30 seconds, close back into the cross, and land.

Everything is one file: [`flight_show_crazyswarm.py`](flight_show_crazyswarm.py).

## The show

| Phase | What happens |
| --- | --- |
| Takeoff | Straight up to `TAKEOFF_HEIGHT` (0.5 m), holding the cross |
| Rise | Up to `SHOW_HEIGHT` (0.75 m), still a cross |
| Open | 6 sub-steps into the bipyramid, then a 1.5 s hold |
| Spin | 2 full turns over 30 s, in 90 straight segments |
| Close | 6 sub-steps back to the cross, then a 1.5 s hold |
| Land | One drone at a time, 0.3 s apart |

About 55 seconds from arming to motors off.

**The cross is not hard-coded.** The drones' measured start positions *are* the
cross, read at startup, so whatever layout is in `crazyflies.yaml` is the layout
that flies. The script prints a suggested cross if you want one.

**The bipyramid needs 5, 6 or 7 drones.** The base ring takes `n - 2` of them
and only a 3, 4 or 5 sided ring can keep every edge equal. Five drones give the
triangular bipyramid, six the regular octahedron, seven a pentagonal bipyramid.
Any other count aborts before takeoff.

The spin is a rigid rotation about the vertical axis through the formation
centre, so no pairwise distance changes at all during those 30 seconds, and the
two apex drones — sitting on the axis — simply hold station.

## Requirements

- ROS 2 with a Crazyswarm2 workspace (`crazyflie_py`, `crazyflie_server`)
- `numpy`
- For hardware: Lighthouse or motion capture, and a Crazyradio
- For simulation: nothing beyond Crazyswarm2 — no radio, no drones

## Running it

### Simulation

Two terminals. Rehearse here first; it runs the same plan, checks, watchdog and
logging as the real thing.

```bash
# terminal 1
~/crazyflie-lab-config/launch.sh backend:=sim rviz:=True

# terminal 2
source ~/crazyswarm2_ws/install/setup.bash
python3 flight_show_crazyswarm.py --ros-args -p use_sim_time:=True
```

The launch wrapper passes this lab's `crazyflies.yaml`, which lives outside the
Crazyswarm2 workspace so that upstream pulls never conflict with it. A bare
`ros2 launch crazyflie launch.py backend:=sim` loads upstream's default config
instead — one drone called `cf231` — and the show refuses to start. See
[`SIMULATION.md`](SIMULATION.md), which also covers why this workspace
simulates at real time rather than the stock ~0.07x.

`use_sim_time` is **not optional**. `crazyflie_sim` runs its own `/clock`, so
without it the script's clock and the pose timestamps are decades apart and the
staleness watchdog trips immediately. It is also how the script knows it is in
simulation: there is no flag to remember. (`--sim` forces it on for unusual
setups.)

In simulation two things change — positions come from TF (`world -> cfX`)
because `crazyflie_sim` publishes no pose topic, and the pre-flight checklist
prompt is skipped. Nothing else differs.

### Real drones

```bash
ros2 launch crazyflie launch.py        # crazyflie_server + Lighthouse/mocap
source ~/crazyswarm2_ws/install/setup.bash
python3 flight_show_crazyswarm.py
```

The script waits for the checklist prompt before it arms anything.

### As an installed example

To get the documented Crazyswarm2 one-liner, copy the file into
`crazyflie_examples/crazyflie_examples/flight_show.py`, add
`flight_show = crazyflie_examples.flight_show:main` to that package's
`setup.cfg` console_scripts, `colcon build --symlink-install`, then:

```bash
ros2 launch crazyflie_examples launch.py script:=flight_show backend:=sim
```

## Configuration

All of it is at the top of the file. The values that matter most:

| Name | Default | What it is |
| --- | --- | --- |
| `SAFE_BOUNDS` | see file | The cage: surveyed rectangle minus a 0.15 m margin, roof at 1.50 m |
| `MAX_FLIGHT_HEIGHT` | 1.20 m | Ceiling the *show* is planned against, below the cage roof |
| `EDGE` | 0.5 m | Every edge of the bipyramid |
| `SHOW_HEIGHT` | 0.75 m | Cruising height; the ring flies at this, the top apex 0.41 m above it |
| `TAKEOFF_HEIGHT` | 0.5 m | Hover height straight after takeoff |
| `ROTATE_TIME` | 30 s | Length of the spin |
| `ROTATE_REVOLUTIONS` | 2.0 | Turns during that time (~0.21 m/s at the ring) |
| `MIN_SEPARATION` | 0.45 m | Planned paths closer than this refuse to fly |
| `SEPARATION_ABORT` | 0.30 m | Drones actually this close trigger a landing |
| `START_TOLERANCE` | 0.35 m | Warn if a drone is this far from the nearest yaml position |
| `POSE_TIMEOUT` | 1.0 s | Land everyone if a pose stops arriving |

## Safety

> **Read `CRAZYFLIE_LAB_SAFETY_FA.md` before flying.** That checklist and
> `cage_size.m` live in the parent project directory, not in this repository.

The script refuses to take off if the plan is unsafe. Before anything arms, it:

- checks every planned waypoint against `SAFE_BOUNDS`, and if the show does not
  fit, prints the largest scale factor that would
- samples every leg of the plan for the tightest pass between any two drones,
  against `MIN_SEPARATION`
- matches each drone to the `initial_position` in `crazyflies.yaml` it is
  nearest to and reports that offset against `START_TOLERANCE`. This is a
  printed warning, **not** an abort: the show is built from the measured
  positions, so the drones are assigned automatically wherever they are
  standing and a large offset only means a moved drone or a stale yaml. The
  drones do **not** have to be laid out in yaml order either: put any drone on
  any pad and the script works out which pad it is on, printing the pairing.
  (If your mocap identifies drones by their initial position, the *server*
  still cares about the order even though this script does not.) Read that
  pairing at the checklist prompt — it is where you catch bad tracking.

In flight, a 20 Hz watchdog lands everyone if a drone leaves the cage, if two
drones come within `SEPARATION_ABORT`, or if a pose goes stale. Ctrl-C lands
them too.

Three things to verify against your own lab before the first flight:

1. **Two ceilings, doing different jobs.** `MAX_FLIGHT_HEIGHT` (1.20 m) is
   what the show is planned against — no waypoint may be above it, and the
   show is refused before takeoff if one is. `z_max` (1.50 m) is the cage roof
   — a drone that actually reaches it is emergency-landed in flight. With
   `SHOW_HEIGHT` 0.75 m the top apex sits at 1.16 m, about 4 cm under the
   planning limit, so raising `SHOW_HEIGHT` or `EDGE` will get the show
   refused. Measure the real ceiling clearance and set both from it; if
   `MAX_FLIGHT_HEIGHT` moves, `SHOW_HEIGHT` has to move with it.
2. **Confirm the world origin and axes** line up with `SAFE_BOUNDS`. A rotated
   or shifted origin makes those numbers meaningless.
3. **The two apex drones are stacked** — the only pair on the same vertical
   line, `SHOW_HEIGHT ± EDGE·√(2/3)`, so 0.82 m apart for `EDGE = 0.5`. The
   lower one sits in the upper one's downwash for the whole spin. 0.82 m is a
   usual working figure for Crazyflies, but it is the one thing the geometry
   cannot make safer: raising `EDGE` raises both drones together. Watch that
   pair on the first flight.

Note that the shape is much taller than it is wide, so here it is `z`, not the
walls, that limits how big the show can be.

Keep a hand on the kill switch regardless.

## Logs

Each flight writes one CSV per drone:

```
flight_show_log_<timestamp>_<cfname>.csv     # time, x, y, z, step
```

The `step` column is the show phase, so you can line a trace up against what the
swarm was being asked to do. These are gitignored.
