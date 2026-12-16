# -*- coding: utf-8 -*-
"""
Write the per-pad waypoint CSVs for the S -> U -> T show.

Pure numpy, no ROS: run it on any machine, look at what it prints (and at
waypoints/preview.png if matplotlib is installed), then fly the result with
sut_waypoints_crazyswarm.py.

    python3 generate_sut_waypoints.py               # -> waypoints/
    python3 generate_sut_waypoints.py --upright     # -> waypoints_upright/

  --upright stands the letters up in the xz plane, facing a person outside
  the cage at about (0, -5) -- see UPRIGHT in the config for what it changes
  and why. Fly it with
    python3 sut_waypoints_crazyswarm.py --waypoints waypoints_upright

THE SHOW
  Eight drones rise straight up over their pads, form a capital S, then a U,
  then a T, return over their own pads and land. The letters are meant to be
  read from VIEWPOINT, a camera above and to one side. Each letter is turned
  so its top points away from the camera -- from (-2, 0, 2) the top is toward
  +x and its right-hand side toward -y, so seen from above, with +x to the
  right, the letters lie on their side, turned 90 deg clockwise -- and then
  tipped up toward the camera by LETTER_TILT about a horizontal axis through
  its centre, so the camera sees it closer to face-on. waypoints/preview.png
  shows the letters from above, from the camera, and from the side.

  Tilted, not upright, on purpose: a letter standing in a vertical plane
  stacks drones on top of each other (the three bars of an S, the stem of a
  T), and a stacked drone sits in the downwash of the one above it for as long
  as the letter is held. A 25 deg tilt lifts the camera's view of the letters
  from about half their height to over 80% of it, while every drone stays far
  more beside its neighbours than above them. To keep that true, every
  clearance is measured on an ellipsoid stretched in z (DOWNWASH_Z_SCALE),
  in the moves as well as in the letters, so a drone passing above another
  needs twice the gap.

  Fully upright letters (--upright) are allowed when they have to be read
  from the side, at a price. The flight ceiling caps them at 0.9 m, and to
  keep stacked drones out of each other's downwash they are widened
  (LETTER_WIDTH_SCALE) and the drones staggered in front of and behind the
  letter plane (DEPTH_STAGGER), which the viewer barely sees.

  Every move between formations is ONE straight, synchronised leg: each drone
  is sent an absolute goTo with the same duration, and goTo flies every drone
  along its straight line with the same time profile, so the whole swarm is
  at the same fraction of its move at every instant. Which drone takes which
  point of the next letter is therefore the whole collision question, and it
  is answered by search: every one of the 8! = 40320 assignments is scored by
  the tightest pass between any two drones during the move (computed exactly,
  not sampled), and the chain pads -> S -> U -> T -> back to the drone's OWN
  pad is chosen to keep the worst of all four moves as wide as possible.

THE CSV FORMAT (waypoints/pad<k>.csv, one file per pad)
  A file belongs to a PAD, not to a drone: pad3.csv is the path for whichever
  drone is standing on pad 3. Its first row is straight above that pad and its
  last row returns there. The flight script pairs every drone with the pad it
  is actually standing on, so the drones can be set down in any order.

      time,x,y,z,phase
  - time  : seconds after takeoff has finished at which the drone must ARRIVE
            at this row. The leg into a row lasts time[k] - time[k-1] (the
            first leg starts from the takeoff hover at t = 0).
  - x,y,z : absolute world position, metres.
  - phase : name of the leg that ends at this row. It is what the flight log
            records as the flight phase.
  A hold is just a row at the same position as the one before it. Every file
  must have the same number of rows with the same time and phase columns --
  the flight script refuses the show otherwise. Hand-edit the CSVs freely; the
  flight script re-checks bounds, speed and clearance before anything arms.
"""
import csv
import math
import os
import sys
import time
from itertools import permutations

import numpy as np

# ---------------------------------------------------------------------------
# CONFIG
# ---------------------------------------------------------------------------

# Pads: a 2 x 4 grid with 0.5 m spacing, two columns along y -- pad1..pad4 in
# the column nearer the camera, pad5..pad8 behind them, each from +y to -y.
# Running the grid along y, like the letters' long axis once they are turned
# to face the camera, keeps the moves short. Each pad gets its own waypoint
# file (pad<k>.csv) and whichever drone starts on a pad lands back on it.
# Any drone may stand on any pad. The same points are the initial_position
# lines in crazyflies_sut.yaml (printed below), whose order only matters to
# the simulator, which starts each drone there.
PADS = np.array([[-0.25, 0.75], [-0.25, 0.25], [-0.25, -0.25], [-0.25, -0.75],
                 [0.25, 0.75], [0.25, 0.25], [0.25, -0.25], [0.25, -0.75]])
PAD_NAMES = [f'pad{k + 1}' for k in range(len(PADS))]

LETTER_CENTRE = (0.0, 0.0)  # m, world xy the letters are centred on
VIEWPOINT = (0.0, -2.0, 1.7)    # m, camera position the letters are read from.
                                # The letters are turned so that their top
                                # points straight away from it: seen from
                                # (-2, 0, 2), looking along +x and down, the
                                # top of each letter is toward +x and its
                                # right-hand side toward -y. That is the letters
                                # of the plain +y-up layout turned 90 deg
                                # clockwise seen from above.
LETTER_HEIGHT = 1.9         # m, height of each letter along +y. Every distance
                            # in the letters scales with it, and so do the
                            # clearances: 1.6 m leaves the U -> T move only
                            # ~0.33 m between the closest pair, 1.9 m ~0.39 m.
SHOW_HEIGHT = 0.75          # m, absolute height of the letters' centre
LETTER_TILT = 25          # deg, how far each letter is tipped up toward the
                            # camera: the top (far) end rises and the bottom
                            # (near) end drops, about a horizontal axis through
                            # the letter's centre. 0 lies flat; tilting the
                            # plane square to the camera's line of sight
                            # (90 deg minus its look-down angle, ~59 deg from
                            # (-2, 0, 2)) would read best of all. The limit is
                            # height: the letter spans LETTER_HEIGHT*sin(tilt)
                            # in z, which must fit between MIN_HEIGHT and
                            # MAX_HEIGHT -- 25 deg at 1.9 m gives 0.35-1.15 m.
MIN_HEIGHT = 0.30           # m, these two mirror MIN_WAYPOINT_HEIGHT and
MAX_HEIGHT = 1.20           # MAX_FLIGHT_HEIGHT in the flight script
DOWNWASH_Z_SCALE = 2.0      # tilted letters put some drones partly above
                            # others, so every clearance below is measured on
                            # an ellipsoid: a vertical gap counts for 1/2 of
                            # the same horizontal gap. 0.40 m straight above
                            # another drone scores as 0.20 m. Must match the
                            # flight script.
LETTER_WIDTH_SCALE = 1.0    # stretch the letters sideways by this factor. The
                            # letter shapes are about half as wide as they are
                            # tall; when the height is capped, widening them is
                            # what spreads the drones out.
DEPTH_STAGGER = 0.0         # m, push each drone this far in front of or behind
                            # the letter plane, the pattern chosen per letter to
                            # keep the closest pair widest (stagger_depth). For
                            # upright letters it moves drones that would be
                            # stacked out of each other's downwash; seen from
                            # VIEWPOINT the letter hardly changes. 0 = off.

RISE_TIME = 2.0             # s, takeoff hover -> show height over the pad
LETTER_HOLD = 6.0           # s, hold each letter
FINALE_HOLD = 1.0           # s, hold over the pads before landing
MIN_MOVE_TIME = 3.0         # s, shortest move between formations
PEAK_SPEED = 0.6            # m/s, target top speed of the longest move. goTo
                            # peaks at 35/16 of the leg's average speed, and
                            # move times are rounded up to 0.5 s.
GOTO_PEAK_FACTOR = 35.0 / 16.0

SEARCH_WIDTH = 6            # best S and U assignments carried forward in the
                            # chain search (6 x 6 x 40320 candidates)

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'waypoints')

# --- Upright show (--upright) ----------------------------------------------
# The same show with the letters standing in the xz plane, facing -y, for a
# person outside the cage at about (0, -5). It replaces the settings above for
# that run only and writes its own folder, so the show above is left as it is.
#   - Height is what limits it: standing up, a letter spans LETTER_HEIGHT in z,
#     and MIN_HEIGHT..MAX_HEIGHT around SHOW_HEIGHT 0.75 leaves 0.9 m.
#   - At 0.9 m the plain letters put drones 0.12-0.15 m apart on the downwash
#     ellipsoid -- the T's stem hangs straight under its bar -- which the
#     flight script's MIN_SEPARATION refuses. Widening them 1.5x and
#     staggering the drones 0.2 m in depth gives 0.24 m or more, in every
#     letter and every move (2026-12-07). From 5 m away the stagger moves a
#     drone's apparent position by about 5 cm.
UPRIGHT = {
    'VIEWPOINT': (0.0, -5.0, 1.6),  # a standing person's eyes, 5 m in front
    'LETTER_TILT': 90.0,            # upright, in the xz plane
    'LETTER_HEIGHT': 0.9,
    'SHOW_HEIGHT': 0.75,
    'LETTER_WIDTH_SCALE': 1.5,
    'DEPTH_STAGGER': 0.20,
    'OUT_DIR': os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'waypoints_upright'),
}

# ---------------------------------------------------------------------------
# Letters -- 8 points each, in letter units (height 1, centred on 0)
# ---------------------------------------------------------------------------


def _arc(cx, cy, r, a0, a1, k=400):
    a = np.radians(np.linspace(a0, a1, k))
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def _sample(polyline, n):
    """n points evenly spaced along a polyline, both ends included."""
    p = np.asarray(polyline, dtype=float)
    cum = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.linspace(0.0, cum[-1], n)
    return np.column_stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])])


def letter_s(n):
    # Two stacked circles of radius 1/4: the upper one run anticlockwise from
    # 30 deg over the top to its bottom, the lower one clockwise from its top
    # round the right-hand side to 210 deg.
    r = 0.25
    return _sample(np.vstack([_arc(0, r, r, 30, 270), _arc(0, -r, r, 90, -150)]), n)


def letter_u(n):
    r = 0.25
    return _sample(np.vstack([[[-r, 0.5]], _arc(0, -0.5 + r, r, 180, 360), [[r, 0.5]]]), n)


def letter_t(n):
    # A five-drone bar and a three-drone stem, every gap about 0.26 letter
    # units (0.5 m at LETTER_HEIGHT = 1.9).
    if n != 8:
        raise SystemExit('letter_t is laid out for exactly 8 drones')
    bar = [[x, 0.5] for x in (-0.525, -0.2625, 0.0, 0.2625, 0.525)]
    stem = [[0.0, y] for y in (0.2125, -0.075, -0.3625)]
    return np.array(bar + stem)


def letter_rotation():
    """Angle (rad, anticlockwise from above) that turns a +y-up letter so its
    top points horizontally away from VIEWPOINT."""
    c = np.asarray(LETTER_CENTRE, dtype=float)
    away = c - np.asarray(VIEWPOINT[:2], dtype=float)
    if np.linalg.norm(away) < 1e-9:
        raise SystemExit('VIEWPOINT is straight above LETTER_CENTRE -- there is no '
                         'reading direction to turn the letters to')
    return math.atan2(away[1], away[0]) - math.pi / 2


def letter_axes():
    """World unit vectors of the letter's right-hand side and its top.

    The right-hand side is horizontal. The top points away from VIEWPOINT,
    tipped up out of the horizontal by LETTER_TILT.
    """
    a = letter_rotation()
    tilt = math.radians(LETTER_TILT)
    right = np.array([math.cos(a), math.sin(a), 0.0])
    away = np.array([-math.sin(a), math.cos(a), 0.0])
    up = away * math.cos(tilt) + np.array([0.0, 0.0, math.sin(tilt)])
    return right, up


def letters():
    """The three letters as (name, (n, 3) world positions)."""
    n = len(PAD_NAMES)
    c = np.array([*LETTER_CENTRE, SHOW_HEIGHT], dtype=float)
    right, up = letter_axes()
    basis = np.vstack([right, up])          # letter (u, v) -> world xyz
    out = []
    for name, shape in (('S', letter_s), ('U', letter_u), ('T', letter_t)):
        uv = shape(n) * np.array([LETTER_WIDTH_SCALE, 1.0])
        out.append((name, stagger_depth(c + LETTER_HEIGHT * uv @ basis,
                                        np.cross(right, up))))
    return out


def closest_pair(xyz):
    """Closest two drones of a formation, on the downwash ellipsoid."""
    q = _squash(xyz)
    d = np.linalg.norm(q[:, None] - q[None], axis=-1)
    return d[np.triu_indices(len(q), 1)].min()


def stagger_depth(xyz, normal):
    """Push every drone DEPTH_STAGGER in front of or behind the letter plane.

    Which way each one goes is searched, not fixed: all 2^n patterns (256 for
    eight drones) are tried and the one whose closest pair is widest wins, so
    drones that would sit one above the other end up on opposite sides.
    """
    if not DEPTH_STAGGER:
        return xyz
    step = DEPTH_STAGGER * normal / np.linalg.norm(normal)
    best = None
    for k in range(2 ** len(xyz)):
        signs = np.array([1.0 if k >> i & 1 else -1.0 for i in range(len(xyz))])
        cand = xyz + np.outer(signs, step)
        score = closest_pair(cand)
        if best is None or score > best[0]:
            best = (score, cand)
    return best[1]


def apparent_height():
    """How tall a letter looks from VIEWPOINT, as a fraction of how tall it
    would look standing square to the line of sight (1.0 = no foreshortening)."""
    _, up = letter_axes()
    sight = np.array([*LETTER_CENTRE, SHOW_HEIGHT]) - np.asarray(VIEWPOINT, dtype=float)
    sight /= np.linalg.norm(sight)
    return math.sqrt(max(0.0, 1.0 - float(up @ sight) ** 2))


# ---------------------------------------------------------------------------
# Assignment search
# ---------------------------------------------------------------------------


def _squash(p):
    """Scale z by 1/DOWNWASH_Z_SCALE, so plain distances become the ellipsoid
    clearance. Scaling is linear, so straight moves stay straight and the
    closest approach computed on squashed points is exact."""
    return np.asarray(p, dtype=float) / np.array([1.0, 1.0, DOWNWASH_Z_SCALE])


def _pair_clearance(d0, d1):
    """Closest approach of a pair whose offset moves linearly from d0 to d1.

    Works on any leading shape; the last axis is xyz. Exact for synchronised
    straight-line moves, which is what a same-duration absolute goTo flies.
    """
    dd = d1 - d0
    t = -(d0 * dd).sum(-1) / np.maximum((dd * dd).sum(-1), 1e-12)
    t = np.clip(t, 0.0, 1.0)
    return np.linalg.norm(d0 + t[..., None] * dd, axis=-1)


class Assigner:
    def __init__(self, n):
        self.perms = np.array(list(permutations(range(n))))
        self.i, self.j = np.triu_indices(n, 1)

    def to_free(self, a, b):
        """Clearance of a -> b[perm] for every perm (drone k goes to b[perm[k]])."""
        p, i, j = self.perms, self.i, self.j
        return _pair_clearance((a[i] - a[j])[None], b[p[:, i]] - b[p[:, j]]).min(axis=1)

    def from_free(self, a, b):
        """Clearance of a[perm] -> b for every perm (drone k comes from a[perm[k]])."""
        p, i, j = self.perms, self.i, self.j
        return _pair_clearance(a[p[:, i]] - a[p[:, j]], (b[i] - b[j])[None]).min(axis=1)


def plan_assignment(pads, shapes):
    """Pick which letter point every drone takes, for all three letters.

    Returns (positions, clearances): positions[k] is an (n, 3) array, row d
    being where drone d stands in letter k; clearances are the tightest
    passes (ellipsoid, see DOWNWASH_Z_SCALE) of the four moves pads->S,
    S->U, U->T, T->pads.
    """
    (_, s), (_, u), (_, t) = shapes
    s_world, u_world, t_world = s, u, t
    pads, s, u, t = _squash(pads), _squash(s), _squash(u), _squash(t)
    a = Assigner(len(pads))
    back = a.from_free(t, pads)            # depends only on the T assignment
    c_s = a.to_free(pads, s)
    best = None
    for ks in np.argsort(-c_s)[:SEARCH_WIDTH]:
        s_k = s[a.perms[ks]]
        c_u = a.to_free(s_k, u)
        for ku in np.argsort(-c_u)[:SEARCH_WIDTH]:
            u_k = u[a.perms[ku]]
            c_t = a.to_free(u_k, t)
            score_t = np.minimum(c_t, back)
            kt = int(np.argmax(score_t))
            worst = min(c_s[ks], c_u[ku], score_t[kt])
            if best is None or worst > best[0]:
                best = (worst, (s_world[a.perms[ks]], u_world[a.perms[ku]],
                                t_world[a.perms[kt]]),
                        (c_s[ks], c_u[ku], c_t[kt], back[kt]))
    return best[1], best[2]


# ---------------------------------------------------------------------------


def move_time(a, b):
    dist = np.linalg.norm(np.asarray(b) - np.asarray(a), axis=1).max()
    t = max(MIN_MOVE_TIME, GOTO_PEAK_FACTOR * dist / PEAK_SPEED)
    return math.ceil(t * 2.0) / 2.0


def build_rows(pads, letter_xy, letter_names):
    """The shared timeline: a list of (time, phase, (n, 3) xyz) rows."""
    rows = []
    t = RISE_TIME
    rows.append((t, 'rise', pads))
    prev = pads
    for name, xy in zip(letter_names, letter_xy):
        t += move_time(prev, xy)
        rows.append((t, f'to_{name}', xy))
        t += LETTER_HOLD
        rows.append((t, name, xy))
        prev = xy
    t += move_time(prev, pads)
    rows.append((t, 'to_pads', pads))
    t += FINALE_HOLD
    rows.append((t, 'hold', pads))
    return rows


def write_csvs(rows):
    os.makedirs(OUT_DIR, exist_ok=True)
    for d, name in enumerate(PAD_NAMES):
        path = os.path.join(OUT_DIR, f'{name}.csv')
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time', 'x', 'y', 'z', 'phase'])
            for t, phase, xyz in rows:
                w.writerow([f'{t:.2f}', f'{xyz[d, 0]:.3f}', f'{xyz[d, 1]:.3f}',
                            f'{xyz[d, 2]:.3f}', phase])
    print(f'Wrote {len(PAD_NAMES)} files to {OUT_DIR}/pad<k>.csv')


def save_preview(pads, letter_xy, letter_names):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('(matplotlib not installed -- no preview.png)')
        return
    fig, axes = plt.subplots(3, 4, figsize=(16, 12.4))
    frames = [('pads', pads)] + list(zip(letter_names, letter_xy))
    lim = np.abs(np.vstack([pads] + list(letter_xy))[:, :2]).max() + 0.2
    away = np.asarray(LETTER_CENTRE) - np.asarray(VIEWPOINT[:2])
    away = 0.4 * away / np.linalg.norm(away)
    for ax, (title, xy), (_, nxt) in zip(axes[0], frames, frames[1:] + [('pads', pads)]):
        for d, name in enumerate(PAD_NAMES):
            ax.annotate('', xy=nxt[d, :2], xytext=xy[d, :2],
                        arrowprops=dict(arrowstyle='->', color='0.75', lw=0.8))
            ax.plot(*xy[d, :2], 'o', ms=9, color=f'C{d}')
            ax.annotate(name, xy[d, :2], textcoords='offset points', xytext=(6, 6),
                        fontsize=8)
        ax.annotate('camera', xy=np.asarray(LETTER_CENTRE) - 1.6 * away,
                    xytext=np.asarray(LETTER_CENTRE) - 2.6 * away, color='C3', fontsize=8,
                    arrowprops=dict(arrowstyle='->', color='C3'))
        ax.set_title(f'{title} from above  (grey: next move)')
        ax.set_xlim(-lim + LETTER_CENTRE[0], lim + LETTER_CENTRE[0])
        ax.set_ylim(-lim + LETTER_CENTRE[1], lim + LETTER_CENTRE[1])
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.set_xlabel('x [m]')
    axes[0, 0].set_ylabel('y [m]')

    # What the camera sees: a pinhole camera at VIEWPOINT aimed at the
    # letters' centre, with the world z axis kept upright in the image.
    eye = np.asarray(VIEWPOINT, dtype=float)
    look = np.array([*LETTER_CENTRE, SHOW_HEIGHT]) - eye
    fwd = look / np.linalg.norm(look)
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)

    def project(xy):
        rel = xy - eye
        depth = rel @ fwd
        return (rel @ right) / depth, (rel @ up) / depth

    # Same scale in every panel, sized to whatever the camera sees, so a far
    # camera does not shrink the letters to dots.
    reach = max(np.abs(np.concatenate(project(xy))).max() for _, xy in frames)
    for ax, (title, xy) in zip(axes[1], frames):
        u, v = project(xy)
        for d, name in enumerate(PAD_NAMES):
            ax.plot(u[d], v[d], 'o', ms=9, color=f'C{d}')
            ax.annotate(name, (u[d], v[d]), textcoords='offset points',
                        xytext=(6, 6), fontsize=8)
        ax.set_title(f'{title} from the camera {tuple(VIEWPOINT)}')
        ax.set_xlim(-1.3 * reach, 1.3 * reach)
        ax.set_ylim(-1.1 * reach, 1.1 * reach)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])

    # Side view along the letters' right-hand axis: shows the tilt, with the
    # camera off to the left and the height limits.
    right, _ = letter_axes()
    side = np.cross([0.0, 0.0, 1.0], right)       # horizontal, away from camera
    for ax, (title, xy) in zip(axes[2], frames):
        h = (xy - np.array([*LETTER_CENTRE, 0.0])) @ side
        for d in range(len(PAD_NAMES)):
            ax.plot(h[d], xy[d, 2], 'o', ms=9, color=f'C{d}')
        cam = (eye - np.array([*LETTER_CENTRE, 0.0])) @ side
        ax.plot(cam, eye[2], 'v', ms=10, color='C3')
        ax.annotate('camera', (cam, eye[2]), textcoords='offset points',
                    xytext=(8, -4), color='C3', fontsize=8)
        for z in (MIN_HEIGHT, MAX_HEIGHT):
            ax.axhline(z, color='C3', lw=0.8, ls='--')
        ax.axhline(0.0, color='0.3', lw=1.0)
        ax.set_title(f'{title} side view (tilt {LETTER_TILT:.0f} deg)')
        ax.set_xlim(cam - 0.3, lim + 0.2)
        ax.set_ylim(-0.1, max(eye[2], MAX_HEIGHT) + 0.3)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.set_xlabel('distance away from the camera [m]')
    axes[2, 0].set_ylabel('z [m]')
    fig.tight_layout()
    path = os.path.join(OUT_DIR, 'preview.png')
    fig.savefig(path, dpi=110)
    print(f'Preview: {path}')


def main():
    if '--upright' in sys.argv:
        globals().update(UPRIGHT)
        print(f'Upright show: letters standing in the xz plane, written to {OUT_DIR}')
    n = len(PAD_NAMES)
    pads = np.asarray(PADS, dtype=float)
    if pads.shape != (n, 2):
        raise SystemExit(f'PADS needs {n} rows of (x, y), one per drone')
    pads = np.column_stack([pads, np.full(n, SHOW_HEIGHT)])  # over the pads, at show height
    shapes = letters()
    names = [name for name, _ in shapes]
    tightest = closest_pair

    print(f'{n} drones, letters {LETTER_HEIGHT:.2f} m tall centred at z = '
          f'{SHOW_HEIGHT:.2f} m, turned {math.degrees(letter_rotation()):+.0f} deg '
          f'(negative = clockwise from above) and tilted {LETTER_TILT:.0f} deg up '
          f'toward the camera at {tuple(VIEWPOINT)}')
    flat = LETTER_TILT
    globals()['LETTER_TILT'] = 0.0
    seen_flat = apparent_height()
    globals()['LETTER_TILT'] = flat
    print(f'  from the camera the letters look {apparent_height():.0%} of their full '
          f'height ({seen_flat:.0%} if they lay flat)')
    print(f'  pads: closest pair {tightest(pads):.2f} m')
    for name, xyz in shapes:
        lo, hi = xyz.min(axis=0), xyz.max(axis=0)
        print(f'  {name}: closest pair {tightest(xyz):.2f} m, spans '
              f'x [{lo[0]:+.2f}, {hi[0]:+.2f}] y [{lo[1]:+.2f}, {hi[1]:+.2f}] '
              f'z [{lo[2]:.2f}, {hi[2]:.2f}]')
    z = np.vstack([xyz for _, xyz in shapes])[:, 2]
    if z.min() < MIN_HEIGHT - 1e-9 or z.max() > MAX_HEIGHT + 1e-9:
        room = min(SHOW_HEIGHT - MIN_HEIGHT, MAX_HEIGHT - SHOW_HEIGHT)
        reach = np.abs(np.vstack([shape(n) for shape in (letter_s, letter_u, letter_t)])[:, 1]).max()
        best = math.degrees(math.asin(min(1.0, room / (reach * LETTER_HEIGHT))))
        raise SystemExit(f'ABORT: tilted {LETTER_TILT:.0f} deg the letters reach z '
                         f'[{z.min():.2f}, {z.max():.2f}], outside [{MIN_HEIGHT:.2f}, '
                         f'{MAX_HEIGHT:.2f}]. At SHOW_HEIGHT {SHOW_HEIGHT:.2f} and '
                         f'LETTER_HEIGHT {LETTER_HEIGHT:.2f} the most that fits is '
                         f'about {best:.0f} deg -- or shrink LETTER_HEIGHT.')

    print('Searching drone-to-letter assignments...')
    letter_xy, clear = plan_assignment(pads, shapes)
    for move, c in zip(('pads -> S', 'S -> U', 'U -> T', 'T -> own pads'), clear):
        print(f'  {move:14s} tightest pass {c:.2f} m (vertical gaps counted '
              f'1/{DOWNWASH_Z_SCALE:g})')

    rows = build_rows(pads, letter_xy, names)
    prev_t = 0.0
    print('Timeline (s after takeoff):')
    for t, phase, _ in rows:
        print(f'  {phase:8s} arrive {t:6.2f}  (leg {t - prev_t:.1f} s)')
        prev_t = t
    write_csvs(rows)
    save_preview(pads, letter_xy, names)

    print('\ncrazyflies_sut.yaml -- one initial_position per drone, in any order:')
    for name, (x, y, _) in zip(PAD_NAMES, pads):
        print(f'  {name}: [{x:.2f}, {y:.2f}, 0.0]')


if __name__ == '__main__':
    start = time.time()
    main()
    print(f'\nTotal execution time: {time.time() - start:.2f} s')
