# Simulation setup — running crazyflie_sim at real time

Stock `crazyflie_sim` simulates this lab's five-drone shows at roughly **0.07x
real time**: a 50 second show takes about 12 minutes of waiting. The workspace
at `~/crazyswarm2_ws` is patched to run the same shows at **1.0x**, so a
rehearsal takes as long as the flight will.

This file records what was changed, how to launch it, and the two things that
will surprise you. It applies to both shows in this folder — the change is in
the workspace, not in the scripts.

## Running it

```bash
# terminal 1
config/launch.sh #backend:=sim       # from the repository root

# terminal 2
source ~/crazyswarm2_ws/install/setup.bash
python flight_show_two_orbit.py
python flight_show_rectangle.py
python flight_show_spin.py  # can be run using any number of drones, check N_DRONES in the script
python flight_show_crazyswarm.py # risky

#  --ros-args -p use_sim_time:=True
```

`config/launch.sh` sources ROS and the workspace itself, then forwards every
argument to `ros2 launch crazyflie launch.py` along with the drone config in
`config/`. Use it for hardware too — just leave off `backend:=sim`. See the
README's *Drone config* section for setting it up on another machine.

The long form, if you would rather not use the wrapper:

```bash
source /opt/ros/humble/setup.bash
source ~/crazyswarm2_ws/install/setup.bash
ros2 launch crazyflie launch.py backend:=sim rviz:=True \
    crazyflies_yaml_file:=$PWD/config/crazyflies.yaml
```

> **`crazyflies_yaml_file` is not optional.** The drone config lives in this
> repository's `config/`, not in the workspace. Without that argument you get
> upstream's default `crazyflies.yaml`, which enables a single drone called
> `cf231`, and the show aborts with `needs exactly 5 drones -- 1 were found`.
> That is a clean refusal before anything arms, not a crash — but it will waste
> your time if you do not recognise it.

## Where things live

| What | Where | Note |
| --- | --- | --- |
| Drone config | `config/crazyflies.yaml`, `config/crazyflies_sut.yaml` | In this repository, outside the Crazyswarm2 workspace, so upstream pulls never conflict with it |
| Launch wrapper | `config/launch.sh` | Passes the config, fails loudly if it or ROS/the workspace is missing |
| Patched workspace | `~/crazyswarm2_ws` | Branch `lab`, local only — no upstream set, so `git push` refuses it |
| Backup of old local changes | `~/crazyswarm2_local_backup_20260921_003034/` | Includes the abandoned `cmd_attitude` work, removed 2026-09-21 |
| Clean clone for upstream PRs | `~/crazyswarm2-pr` | Disposable once the PRs are resolved |

The workspace's `origin` now points at the fork
`Hossein-Mirsaeidi/crazyswarm2`; `upstream` is `IMRCLab/crazyswarm2`.

## What was changed

All of it is inside `crazyflie_sim`, which the `cflib` and `cpp` hardware
backends never import. **None of it can affect a real flight.**

The simulator integrates at `dt = 0.0005 s`, so one second of real-time
simulation needs 2000 steps per drone. Profiling showed almost none of that time
went on arithmetic — it went on per-call dispatch in `rowan` and `numpy`, called
on 3- and 4-element vectors where the overhead dwarfs the work.

| File | Change |
| --- | --- |
| `backend/np.py` | `Quadrotor.step` written out in scalar arithmetic. Was 66% of the loop. Same formulas |
| `crazyflie_sil.py`, `crazyflie_server.py` | Skip building the desired `State` when nothing reads it. Another 20% |
| `crazyflie_sil.py` | `math.degrees` instead of `np.degrees` on scalars, and one scalar `np.polyval` written out |
| `visualization/rviz.py` | TF broadcast throttled to 100 Hz instead of every 0.5 ms step |
| `backend/np.py` | `/clock` published at 200 Hz instead of every step |
| `crazyflie_server.py` | `steps_per_iteration` physics steps per ROS timer callback |
| `crazyflie/config/server.yaml` | `max_dt: 0.004` with `steps_per_iteration: 8` — locks this laptop to 1.0x |

Measured on the core loop, five drones, six seconds of flight:

| Drones | Before | After |
| --- | --- | --- |
| 1 | 0.70x | 7.99x |
| 5 | 0.15x | 1.77x |
| 16 | 0.05x | 0.60x |

Through the full launch with the gui, five drones, `steps_per_iteration: 8`:
**0.993x**, measured from `/clock`. Set `max_dt: 0` in `server.yaml` for about
2.2x instead, which is useful when iterating on a plan rather than watching it.

The physics is unchanged. The rewritten integrator is checked against a
transcription of the original in
`~/crazyswarm2-pr/crazyflie_sim/test/test_backend_np.py`; they agree to better
than 1e-12, and the shows fly the same trajectories they did before.

## Two things that will surprise you

**Raising `dt` does not work.** It is the obvious fix and it fails: at
`dt = 0.001` a drone falls out of the sky during `go_to`, and at 0.002 it stops
tracking altogether. `executeController` runs once per physics step and the
firmware controller assumes a fixed rate, so `dt` is load-bearing. The steps had
to get cheaper, not fewer.

**The simulated Mellinger hovers about 5 cm low.** A show planned for
z ∈ [0.75, 1.05] logs 0.697 and 0.996. This is pre-existing steady-state droop
in `crazyflie_sim`, not a result of these changes, and it is worth remembering
when reading simulated altitudes against a cage ceiling.

## Rebuilding

`colcon build` regenerates `install/` from `src/`. The changes are committed on
the `lab` branch in `src/`, so they survive a rebuild. Pristine copies of each
patched file are kept alongside the originals in `install/` as `*.orig` if you
ever need to revert without git.

## Upstream

Submitted to IMRCLab/crazyswarm2 on 2026-09-21:

- [Issue #890](https://github.com/IMRCLab/crazyswarm2/issues/890) — the
  profiling evidence
- [PR #891](https://github.com/IMRCLab/crazyswarm2/pull/891) — the optimization
- [PR #892](https://github.com/IMRCLab/crazyswarm2/pull/892) — the rate knobs
  (draft; stacked on #891)

If these land, the local patches become unnecessary and the `lab` branch shrinks
to just `server.yaml` tuning and the drone ids in `swap.py`.

Do not point colleagues at a plain clone of the fork: its `main` is identical to
upstream and contains none of this. The work is on the `sim-perf` and
`sim-rate-knobs` branches, and those will be force-pushed if the review asks for
changes.
