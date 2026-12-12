#!/usr/bin/env python3
"""Generate sim/worlds/<name>.sdf and <name>.json: a small field built for close encounters
with moving objects, the benchmark's weak spot (sim/bench/close_suite.txt).

usage: make_close_encounters.py [--seed N] [--name NAME]
       defaults: 1, close_encounters

In the dynamic worlds most moving objects that came within reach of the drone did so from
beside or behind it, close under it: a 1.8 m walker is out of the lidar's view (2.3 m up,
15 deg down) within about 1.9 m, and out of the front camera's beside and behind. Here every
goal and every leg has such encounters, on a short tour, so a run takes a minute or two and
several fly at once:
- the tour: (C, C), (-C, C), (-C, -C), (C, -C), (0, 0) at 2 m (ENU, the drone spawns at the
  origin), C = 5: about 45 m;
- at each goal but the last (the spawn point, kept clear for the takeoff), where the drone
  slows down, stops and turns: a walker crossing right through
  the goal point, and one walking a circle around it (1.5 to 2.2 m), which comes up beside
  and behind the drone while it waits there;
- on each leg (on the legs from and to the spawn point, on their far half): a walker coming
  along it, head-on or from behind (which one depends on when
  the drone comes), one crossing it, and a ball crossing it at about the drone's height;
- no static obstacles: what is close is moving.
Moving objects are visual only (as in make_dynamic_field.py): the lidar and the camera see
them, the physics does not, so a contact is measured, not crashed into. A line mover's speed
is amplitude * w * |sin(w t)|: the speeds below are at its fastest.
"""
import argparse
import json
import math
import random
from pathlib import Path

from sdf_parts import BALL, FLYER, MOVER, PERSON, World

parser = argparse.ArgumentParser()
parser.add_argument('--seed', type=int, default=1)
parser.add_argument('--name', default='close_encounters')
args = parser.parse_args()
random.seed(args.seed)
HERE = Path(__file__).resolve().parent
w = World()

C = 5.0
HALF = C + 3.0
ALT = 2.0
TOUR = [(C, C), (-C, C), (-C, -C), (C, -C), (0.0, 0.0)]
LEGS = [((0.0, 0.0), TOUR[0])] + [(TOUR[i], TOUR[i + 1]) for i in range(len(TOUR) - 1)]


def heading(leg):
    (x0, y0), (x1, y1) = leg
    return math.degrees(math.atan2(y1 - y0, x1 - x0))


def leg_point(leg, f, offset=0.0):
    """Point at fraction f along leg, offset metres to its left."""
    (x0, y0), (x1, y1) = leg
    h = math.radians(heading(leg))
    return (x0 + f * (x1 - x0) - offset * math.sin(h), y0 + f * (y1 - y0) + offset * math.cos(h))


def line(name, x, y, yaw_deg, amplitude, speed, shape, rgb, z=0.0):
    """A line mover whose fastest speed (amplitude * w) is speed."""
    w.line_mover(name, x, y, yaw_deg, amplitude, speed / amplitude, shape, rgb, z=z,
                 keep_free=False)


# Nothing comes within SPAWN_CLEAR of the spawn point (the origin): the drone takes off there,
# climbing through people's height, as in the dynamic worlds (their keepout).
SPAWN_CLEAR = 3.0
# At each goal: one through it, one around it (not at the last, the spawn point).
for k, ((gx, gy), leg_in) in enumerate(zip(TOUR[:-1], LEGS)):
    line(f'goal_cross_{k}', gx, gy, heading(leg_in) + 90 + random.uniform(-40, 40),
         random.uniform(2.0, 3.0), random.uniform(0.8, 1.3), PERSON, MOVER)
    r = random.uniform(1.5, 2.2)
    w.circle_mover(f'goal_circle_{k}', gx, gy, r, random.choice([-1, 1]) * random.uniform(0.7, 1.1) / r,
                   PERSON, MOVER, start_deg=random.uniform(0, 360))
# On each leg: along it, across it, and a ball across it. On the two legs from and to the
# spawn point, on their half away from it.
for k, leg in enumerate(LEGS):
    lo, hi = (0.6, 0.8) if k == 0 else (0.2, 0.4) if k == len(LEGS) - 1 else (0.3, 0.7)
    mid = (lo + hi) / 2
    amp = random.uniform(1.5, 2.0) if k in (0, len(LEGS) - 1) else random.uniform(2.5, 3.5)
    x, y = leg_point(leg, mid, offset=random.uniform(-0.4, 0.4))
    line(f'along_{k}', x, y, heading(leg), amp, random.uniform(0.9, 1.3), PERSON, MOVER)
    x, y = leg_point(leg, random.uniform(lo, hi))
    # Across: no farther than 2 m to either side (the square's sides are 5 m from the spawn).
    line(f'cross_{k}', x, y, heading(leg) + 90 + random.uniform(-30, 30), random.uniform(1.6, 2.0),
         random.uniform(0.8, 1.4), PERSON, MOVER)
    x, y = leg_point(leg, random.uniform(lo, hi))
    line(f'ball_{k}', x, y, heading(leg) + 90 + random.uniform(-30, 30), random.uniform(1.6, 2.0),
         random.uniform(0.8, 1.6), BALL, FLYER, z=random.uniform(1.7, 2.3))


def closest_to_spawn(m):
    cx, cy = m['center']
    if m['kind'] == 'circle':
        return abs(math.hypot(cx, cy) - m['radius'])
    ux, uy = math.cos(m['yaw']), math.sin(m['yaw'])
    s = max(-m['amplitude'], min(m['amplitude'], -(cx * ux + cy * uy)))
    return math.hypot(cx + s * ux, cy + s * uy)


near = [m['name'] for m in w.movers if closest_to_spawn(m) < SPAWN_CLEAR]
assert not near, f'within {SPAWN_CLEAR} m of the spawn point: {near}'

n_movers = len(w.movers)
n_flying = sum(m['shape']['type'] == 'sphere' for m in w.movers)
summary = f'seed {args.seed}: {n_movers} moving objects ({n_flying} flying), no static obstacles'
comment = f"""
    <!--
      {args.name} (ENU, the drone spawns at the origin), generated by ../make_close_encounters.py:
      {2 * HALF:g} m x {2 * HALF:g} m, {summary}.
      Moving objects are visual only: the lidar sees them, the physics does not.
      Test tour (ENU, 2 m): {', '.join(f'({x:g}, {y:g})' for x, y in TOUR)}.
    -->
"""
(HERE / 'worlds' / f'{args.name}.sdf').write_text(w.sdf(args.name, comment, ground_size=round(2 * HALF + 24)))
(HERE / 'worlds' / f'{args.name}.json').write_text(json.dumps(
    {'seed': args.seed, 'tour_enu': [[x, y, ALT] for x, y in TOUR], 'statics': w.statics,
     'movers': w.movers}, indent=1))
print(summary)
