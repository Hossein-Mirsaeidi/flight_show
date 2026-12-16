# Crazyflie flight shows

[Crazyswarm2](https://imrclab.github.io/crazyswarm2/) flight shows for a small
Crazyflie swarm in the lab cage. Each show is one self-contained script. Most
share the same safety approach: the whole plan is built and checked before
anything arms, a 20 Hz watchdog lands everyone if something goes wrong in
flight, and Ctrl-C lands them too.

## The shows

| Script | Drones | What it does |
| --- | --- | --- |
| [`flight_show_crazyswarm.py`](flight_show_crazyswarm.py) | 5, 6 or 7 | Cross → ring with one drone above and one orbiting below → 30 s spin → cross → land |
| [`flight_show_rectangle.py`](flight_show_rectangle.py) | exactly 5 | Cross → four-drone rectangle with the fifth 0.3 m above its centre → 30 s spin → cross → land |
| [`flight_show_two_orbit.py`](flight_show_two_orbit.py) | 2 (the rest stay on the floor) | The two drones on the pads at (±0.5, 0) rise to 1 m, orbit the origin for 30 s, land on their own pads |
| [`flight_show_spin.py`](flight_show_spin.py) | 5 by default (`N_DRONES`, or `None` for any) | Rise over the pads, spin the formation as it stands for 30 s, land |
| [`SUT_waypoints/sut_waypoints_crazyswarm.py`](SUT_waypoints/sut_waypoints_crazyswarm.py) | exactly 8 | Fly per-pad waypoint files that spell **S**, then **U**, then **T** — see [SUT waypoints show](#sut-waypoints-show) |

Every script's docstring is its full manual; this README is the overview.

**Nothing about the start layout is hard-coded.** The shows read where the
drones actually stand at startup and build the plan from those measured
positions. Which drone stands on which pad does not matter either: each drone is
matched to the nearest start point, and the pairing is printed before the
checklist prompt.

## Requirements

- ROS 2 with a Crazyswarm2 workspace (`crazyflie_py`, `crazyflie_server`)
- `numpy` (plus `matplotlib`, and `pandas` for `plot_positions.py`, for the SUT
  preview and analysis scripts)
- For hardware: Lighthouse or motion capture, and a Crazyradio
- For simulation: nothing beyond Crazyswarm2 — no radio, no drones

## Drone config (`config/`)

Crazyswarm2 reads the swarm (each drone's name, radio address and start
position) from a `crazyflies.yaml`. This repository carries its own, so that
the shows do not depend on whatever copy is inside your Crazyswarm2 workspace:

| File | Drones | For |
| --- | --- | --- |
| [`config/crazyflies.yaml`](config/crazyflies.yaml) | 5 | The cross, rectangle, two-orbit and spin shows |
| [`config/crazyflies_sut.yaml`](config/crazyflies_sut.yaml) | 8 | The SUT waypoints show; also turns on the `odom` topic its log uses |
| [`config/launch.sh`](config/launch.sh) | | Starts the Crazyswarm2 server with one of those files |

They are separate because the shows count drones: the SUT show refuses anything
but eight, and the five-drone shows check their own counts.

**Before flying hardware, edit the YAML for your drones:** set each `uri` to
your drones' radio addresses, and set `motion_capture` under `robot_types` if
you track with mocap rather than Lighthouse. The `initial_position` values are
the start pads. On hardware their order does not matter, and in simulation
each drone starts at its own one.

`config/launch.sh` sources ROS 2 and your Crazyswarm2 workspace, then runs
`ros2 launch crazyflie launch.py` with the right YAML. An optional first word
picks the config: nothing for the five-drone one, `sut` for the eight-drone one.
Every other argument is passed straight through. It assumes ROS 2 Humble and a
workspace at `~/crazyswarm2_ws`. If yours differ, set these environment
variables:

```bash
ROS_DISTRO=jazzy config/launch.sh backend:=sim                  # another ROS 2 install
CRAZYSWARM2_WS=~/ros2_ws config/launch.sh backend:=sim           # another workspace
CRAZYFLIES_YAML=~/my_swarm.yaml config/launch.sh backend:=sim    # your own drone config
```

Without the wrapper, the same thing is:

```bash
source /opt/ros/humble/setup.bash
source ~/crazyswarm2_ws/install/setup.bash
ros2 launch crazyflie launch.py crazyflies_yaml_file:=$PWD/config/crazyflies.yaml backend:=sim
```

Whichever you use, `crazyflies_yaml_file` is what matters. Without it, Crazyswarm2
loads its own default config (one drone called `cf231`) and every show refuses
to start.

## Running a show

### Simulation

Two terminals, both in the repository root. Rehearse here first: it runs the
same plan, checks, watchdog and logging as the real thing.

```bash
# terminal 1
config/launch.sh backend:=sim rviz:=True

# terminal 2
source ~/crazyswarm2_ws/install/setup.bash
python3 flight_show_crazyswarm.py --ros-args -p use_sim_time:=True
```

Swap in any of the other scripts in terminal 2. For the SUT show, start the
server with `config/launch.sh sut ...` instead (see below).

Stock `crazyflie_sim` runs these shows at roughly 0.07x real time. See
[`SIMULATION.md`](SIMULATION.md) for the patched workspace that runs them at
1.0x.

`use_sim_time` is **not optional**. `crazyflie_sim` runs its own `/clock`, so
without it the script's clock and the pose timestamps are decades apart and the
staleness watchdog trips immediately. It is also how the script knows it is in
simulation: there is no flag to remember. (`--sim` forces it on for unusual
setups.)

In simulation two things change: positions come from TF (`world -> cfX`)
because `crazyflie_sim` publishes no pose topic, and the pre-flight checklist
prompt is skipped. Nothing else differs.

### Real drones

```bash
config/launch.sh                       # terminal 1: crazyflie_server + Lighthouse/mocap
source ~/crazyswarm2_ws/install/setup.bash   # terminal 2
python3 flight_show_crazyswarm.py
```

The script waits for the checklist prompt before it arms anything.

### Command-line options

Put these before `--ros-args`.

| Option | Shows | Effect |
| --- | --- | --- |
| `--log` | crazyswarm, rectangle, two_orbit | Write the per-drone flight logs (off by default) |
| `--no-log` | all but spin | Do not write the logs (the SUT show logs by default) |
| `--sim` | all | Force simulation mode |
| `--waypoints DIR` | SUT | Fly the CSVs in `DIR` instead of `waypoints/` |
| `--onboard` | SUT | Upload each drone's path before takeoff and let it fly from its own memory |

### As an installed example

To get the documented Crazyswarm2 one-liner, copy a script into
`crazyflie_examples/crazyflie_examples/flight_show.py`, add
`flight_show = crazyflie_examples.flight_show:main` to that package's
`setup.cfg` console_scripts, `colcon build --symlink-install`, then:

```bash
ros2 launch crazyflie_examples launch.py script:=flight_show backend:=sim
```

## The ring show (`flight_show_crazyswarm.py`)

| Phase | What happens |
| --- | --- |
| Takeoff | Straight up to `TAKEOFF_HEIGHT` (0.5 m), holding the cross |
| Rise | Up to `SHOW_HEIGHT` (0.75 m), still a cross |
| Open | 6 sub-steps into the shape, then a 1.5 s hold |
| Spin | 2 full turns over 30 s, in 90 straight segments |
| Close | 6 sub-steps back to the cross, then a 1.5 s hold |
| Land | One drone at a time, 0.3 s apart |

About 55 seconds from arming to motors off.

**The shape starts from an equal-edged bipyramid and then breaks it on
purpose.** A ring of `n - 2` drones flies at `SHOW_HEIGHT`, with every ring edge
and every ring-to-top edge equal to `EDGE`, and one drone above the centre. Only
a 3, 4 or 5 sided ring can keep those edges equal, so the show needs 5, 6 or 7
drones. Any other count aborts before takeoff.

In a true bipyramid the last drone would sit on the axis directly below the top
one, in its downwash for the whole spin. Instead it keeps the bottom apex's
height but flies out to `ORBIT_RADIUS` (0.5 m) and orbits the centre
**clockwise** while the ring and the top drone turn anticlockwise. Nothing is
stacked, and counter-rotating means the lower drone passes under each ring
drone briefly instead of trailing under one.

The ring and the top drone still turn rigidly, so none of their distances
change. The lower drone's distances to everyone else do, so `check_clearance`
walks every one of the 90 spin steps and refuses the show if any pair ever
comes within `MIN_SEPARATION`.

With five drones and the default values, the top drone sits at 1.16 m and the
lower one at 0.34 m, and the lower drone's orbit makes the show 1.0 m across.

### Configuration

All of it is at the top of the file. The values that matter most:

| Name | Default | What it is |
| --- | --- | --- |
| `SAFE_BOUNDS` | ±1.5 m in x and y, 0–1.5 m in z | The cage. A drone that leaves it in flight is emergency-landed |
| `MAX_FLIGHT_HEIGHT` | 1.20 m | Ceiling the *show* is planned against, below the cage roof |
| `EDGE` | 0.5 m | Ring edge, and ring-to-top-drone edge |
| `ORBIT_RADIUS` | 0.5 m | Radius of the lower drone's orbit |
| `SHOW_HEIGHT` | 0.75 m | Cruising height; the ring flies at this, the top drone 0.41 m above it |
| `TAKEOFF_HEIGHT` | 0.5 m | Hover height straight after takeoff |
| `ROTATE_TIME` | 30 s | Length of the spin |
| `ROTATE_REVOLUTIONS` | 2.0 | Turns during that time |
| `MIN_SEPARATION` | 0.20 m | Planned paths closer than this refuse to fly |
| `SEPARATION_ABORT` | 0.20 m | Drones actually this close trigger a landing |
| `START_TOLERANCE` | 0.35 m | Warn if a drone is this far from the nearest yaml position |
| `POSE_TIMEOUT` | 1.0 s | Land everyone if a pose stops arriving |
| `ENABLE_LOGGING` | `False` | Write flight logs; `--log` turns it on for one run |

The rectangle and two-orbit shows use the same names for the same things, with
their own shape parameters (`RECT_LENGTH`, `RECT_WIDTH`, `CENTRE_RISE`;
`ORBIT_PADS`, `ORBIT_HEIGHT`, `ORBIT_TIME`). Check the top of each file.

## SUT waypoints show

[`SUT_waypoints/`](SUT_waypoints/) holds an eight-drone show. The drones rise
over their pads, form a capital **S**, then a **U**, then a **T**, return over
their own pads and land.

Unlike the other shows, the paths are not computed by the flight script. They
are written ahead of time into one CSV per pad, and the flight script flies
whatever is in those files, after checking them.

| File | What it is |
| --- | --- |
| `generate_sut_waypoints.py` | Writes the per-pad CSVs. Pure numpy, no ROS |
| `sut_waypoints_crazyswarm.py` | Checks and flies them in Crazyswarm2 |
| `waypoints/` | The default show: letters tilted 25° toward a camera |
| `waypoints_upright/` | Letters standing upright in the xz plane, readable from the side |
| `flight_distance.py` | Distance each drone actually flew in logged runs, against the plan |
| `plot_positions.py` | Measured vs target x/y/z plots for logged runs |

### 1. Generate the waypoints (optional)

The CSVs are already in the repository. Regenerate them only if you change the
letters, timing or pads:

```bash
cd SUT_waypoints
python3 generate_sut_waypoints.py               # -> waypoints/
python3 generate_sut_waypoints.py --upright     # -> waypoints_upright/
```

It prints the plan and, if `matplotlib` is installed, saves a `preview.png` in
the output folder showing the letters from above, from the camera and from the
side.

Every move between letters is one straight, synchronised leg for all eight
drones. Which drone takes which point of the next letter decides whether any
two collide, so the generator scores all 8! = 40,320 assignments by the tightest
pass between any two drones and picks the chain pads → S → U → T → own pad that
keeps the worst of the four moves as wide as possible. Clearances are measured
on an ellipsoid stretched in z (`DOWNWASH_Z_SCALE`), so a drone passing above
another needs twice the gap.

The letters are tilted rather than upright by default because upright letters
stack drones on top of each other (the bars of the S, the stem of the T).
`--upright` makes up for that by widening the letters and staggering drones in
front of and behind the letter plane.

### 2. Fly them

The pads are two columns of four, at x = ±0.25 m and y = ±0.25, ±0.75 m. The
same points are the `initial_position` lines in `config/crazyflies_sut.yaml`.
Any drone can go on any pad: each one is paired with the file whose first
waypoint is nearest to it.

```bash
# simulation
config/launch.sh sut backend:=sim rviz:=True     # terminal 1, repository root
cd SUT_waypoints                                 # terminal 2
python3 sut_waypoints_crazyswarm.py --ros-args -p use_sim_time:=True

# real drones
config/launch.sh sut                             # terminal 1, repository root
source ~/crazyswarm2_ws/install/setup.bash       # terminal 2
cd SUT_waypoints
python3 sut_waypoints_crazyswarm.py              # or --waypoints waypoints_upright
```

`sut` makes `config/launch.sh` load `config/crazyflies_sut.yaml`: the eight
drones on their pads, with the odom topic on. Without it you get the five-drone
config and the show refuses to start.

**Onboard mode (`--onboard`).** By default the PC sends every drone a `goTo` at
the start of every leg, so the show needs the PC and the radio the whole time.
With `--onboard`, each drone's whole path is uploaded as a trajectory before
takeoff and, after one start command, it flies the show on its own clock. That
limits the files to 31 rows. It adds one in-flight check: a drone more than
`TRACKING_ABORT` (0.3 m) off its planned path lands everyone. If the radio is
lost, a drone finishes the show and then **holds its last waypoint until told to
land**. The script's docstring has the `ros2 service call` that lands them.

### The CSV format

`waypoints/pad<k>.csv` belongs to a **pad**, not a drone:

```
time,x,y,z,phase
2.00,-0.250,0.750,0.750,rise
5.00,-0.071,0.856,1.149,to_S
11.00,-0.071,0.856,1.149,S
...
```

- `time`: seconds after takeoff has finished at which the drone must *arrive*
  at this row
- `x, y, z`: absolute world position, in metres
- `phase`: the name of the leg ending at this row; the log records it

A hold is a row at the same position as the one before. Every file must have
the same rows with the same `time` and `phase` columns. You can hand-edit the
CSVs: the flight script re-checks everything before anything arms.

### Checks specific to this show

On top of the bounds and clearance checks the other shows run, the show is
refused before takeoff if the number of pad files is not the number of drones,
if the files disagree on `time` or `phase`, if any waypoint is below
`MIN_WAYPOINT_HEIGHT` (0.30 m, out of ground effect), or if any leg would need a
top speed above `MAX_PEAK_SPEED` (1.0 m/s). `MIN_SEPARATION` is 0.18 m, measured
on the same z-stretched ellipsoid as the generator, and `SEPARATION_ABORT` is
0.16 m.

Eight drones is a lot of radio traffic. If poses arrive late, spread the drones
over more radios or channels rather than raising `POSE_TIMEOUT`.

### Analysing runs

```bash
cd SUT_waypoints
python3 flight_distance.py                          # every real, complete run in results/
python3 flight_distance.py --sim                    # include simulation runs too
python3 plot_positions.py results_YYYYMMDD_HHMMSS   # saves positions_<run>.png in that run
```

`flight_distance.py` reports the measured path length from the first letter to
the last, against the straight-line plan, and also writes
`results/flight_distance.csv`.

## Safety

> **Read `CRAZYFLIE_LAB_SAFETY_FA.md` before flying.** That checklist and
> `cage_size.m` live in the parent project directory, not in this repository.

Except for the spin show, every script refuses to take off if the plan is
unsafe. Before anything arms, it:

- checks every planned waypoint against `SAFE_BOUNDS` (and `MAX_FLIGHT_HEIGHT`,
  in the scripts that have one); if a cross-based show does not fit, it prints
  the largest scale factor that would
- samples every leg of the plan for the tightest pass between any two drones,
  against `MIN_SEPARATION`
- matches each drone to the start point nearest to it and reports that offset
  against `START_TOLERANCE`. This is a printed warning, **not** an abort: the
  show is built from the measured positions, so a large offset only means a
  moved drone or a stale yaml. (If your mocap identifies drones by their
  initial position, the *server* still cares about the order even though these
  scripts do not.) Read that pairing at the checklist prompt: it is where you
  catch bad tracking.

In flight, a 20 Hz watchdog lands everyone if a drone leaves the cage, if two
drones come within `SEPARATION_ABORT`, or if a pose goes stale. Ctrl-C lands
them too.

**`flight_show_spin.py` skips the pre-flight checks.** A rigid rotation keeps
every pairwise distance the same, so the drones are exactly as far apart in the
air as on the floor. Its only in-flight checks are `SEPARATION_ABORT` and the
pose timeout: there is no cage check. Put the drones down well apart and well
inside the cage. Nothing checks that for you.

Things to verify against your own lab before the first flight:

1. **Two ceilings, doing different jobs.** In the ring, two-orbit and SUT
   shows, `MAX_FLIGHT_HEIGHT` (1.20 m) is what the plan is checked against: no
   waypoint may be above it. `z_max` (1.50 m) is the cage roof: a drone that
   actually reaches it is emergency-landed. The rectangle show has only one
   ceiling, `z_max` = 1.20 m, used for both. In the ring show the top drone
   sits at 1.16 m, about 4 cm under the planning limit, so raising
   `SHOW_HEIGHT` or `EDGE` there will get the show refused. Measure the real
   ceiling clearance and set these from it.
2. **Confirm the world origin and axes** line up with `SAFE_BOUNDS` and with the
   SUT waypoint files. A rotated or shifted origin makes those numbers
   meaningless.
3. **Watch the closest pairs.** In the ring show it is the lower drone passing
   under a ring drone. In the rectangle show it is the raised centre drone and
   the nearest corner; most of that margin is horizontal, so a centre drone
   that drifts sideways loses it fast.

Keep a hand on the kill switch regardless.

## Logs

Logs go into a timestamped folder under `results/`, next to the script that
wrote them:

```
results/results_<timestamp>/flight_show_log_<timestamp>_<cfname>.csv   # time, x, y, z, step
SUT_waypoints/results/results_<timestamp>/
    sut_log_<timestamp>_<cfname>.csv    # pose, velocity, attitude, target, tracking error, battery
    run_info.json                       # config, mode, drone -> pad pairing, plan, outcome
    waypoints/pad<k>.csv                # the exact files that were flown
```

The cross, rectangle and two-orbit shows log only with `--log`. The SUT show
logs unless you pass `--no-log`. The spin show does not log. The `step` and
`phase` columns let you line a trace up against what the swarm was being asked
to do. `results/` is gitignored.
