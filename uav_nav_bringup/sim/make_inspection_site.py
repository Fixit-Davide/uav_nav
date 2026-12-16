#!/usr/bin/env python3
"""Generate sim/worlds/<name>.sdf and <name>.json: a road bridge to inspect, for the inspection
benchmark (sim/bench/inspection_suite.txt).

usage: make_inspection_site.py [--seed N] [--name NAME] [--standoff S]
       defaults: 1, inspection_bridge, 2.0

The bridge (ENU, the drone spawns at the origin) runs along x, beside the spawn point:
- a deck 3.6-4.4 m wide and 0.5 m thick, its underside 4.6-5.0 m up, over 20-24 m;
- two girders under it, 0.4 m wide and 0.5 m deep, along its whole length;
- 3 or 4 piers, each two square columns (0.6-0.9 m) under a cap beam across the deck: the
  space between the columns is 1.4 m or more, wide enough to fly through;
- beside it, a parked truck and a few crates (none within 1.2 m of a viewpoint): they hide
  parts of the piers from some sides, and are in the way.
What the drone inspects is the bridge (its parts' names start with "bridge_"): every face
of it but the deck's top (above the planner's ceiling) and what touches the ground or another
part. The test tour flies a ring of viewpoints at `standoff` from each pier's columns, a line
under the deck (between the girders, `standoff` under them) and a line along each side of the
deck at its height, then back to the spawn point. All static: no moving objects.

The JSON has the tour, every static obstacle (bench.py measures clearances against them),
the names of the inspected ones ("inspect") and the standoff: bench.py scores the coverage.
"""
import argparse
import json
import random
from pathlib import Path

from sdf_parts import BUILDING, CRATE, GREY, World

parser = argparse.ArgumentParser()
parser.add_argument('--seed', type=int, default=1)
parser.add_argument('--name', default='inspection_bridge')
parser.add_argument('--standoff', type=float, default=2.0)
args = parser.parse_args()
random.seed(args.seed)
HERE = Path(__file__).resolve().parent
w = World()
S = args.standoff
CONCRETE = (0.72, 0.71, 0.68)

# --- the bridge ------------------------------------------------------------------------------
Y0 = random.uniform(5.5, 6.5)              # the deck's centre line, beside the spawn point
LENGTH = random.uniform(20.0, 24.0)
WIDTH = random.uniform(3.6, 4.4)
DECK_T = 0.5
DECK_BOTTOM = random.uniform(4.6, 5.0)
GIRDER_W, GIRDER_D = 0.4, 0.5
CAP_H = 0.6
N_PIERS = random.choice([3, 4])
COL = random.uniform(0.6, 0.9)
GIRDER_Y = (Y0 - WIDTH / 4, Y0 + WIDTH / 4)
COL_Y = (Y0 - WIDTH / 2 + 0.2 + COL / 2, Y0 + WIDTH / 2 - 0.2 - COL / 2)
PIER_X = [-LENGTH / 2 + LENGTH * (i + 0.5) / N_PIERS for i in range(N_PIERS)]

GIRDER_BOTTOM = DECK_BOTTOM - GIRDER_D
CAP_BOTTOM = GIRDER_BOTTOM - CAP_H
w.static_box('bridge_deck', 0.0, Y0, LENGTH, WIDTH, DECK_T, CONCRETE, z=DECK_BOTTOM + DECK_T / 2)
for k, gy in enumerate(GIRDER_Y):
    w.static_box(f'bridge_girder_{k}', 0.0, gy, LENGTH, GIRDER_W, GIRDER_D, GREY,
                 z=GIRDER_BOTTOM + GIRDER_D / 2)
for i, px in enumerate(PIER_X):
    w.static_box(f'bridge_pier_{i}_cap', px, Y0, COL + 0.2, WIDTH - 0.2, CAP_H, CONCRETE,
                 z=CAP_BOTTOM + CAP_H / 2)
    for k, cy in enumerate(COL_Y):
        w.static_box(f'bridge_pier_{i}_col_{k}', px, cy, COL, COL, CAP_BOTTOM, CONCRETE)
    w.placed.append((px, Y0, WIDTH / 2))

# --- the inspection tour ----------------------------------------------------------------------
PIER_Z = CAP_BOTTOM / 2 + 0.3          # mid-height of the columns, a little higher
UNDER_Z = GIRDER_BOTTOM - S            # under the girders
SIDE_Z = DECK_BOTTOM + DECK_T / 2 - 0.25  # beside the deck, a little below its middle
tour = []
for i, px in enumerate(PIER_X):
    half = COL / 2 + S
    ring = [(px - half, COL_Y[0] - half), (px - half, Y0), (px - half, COL_Y[1] + half),
            (px + half, COL_Y[1] + half), (px + half, Y0), (px + half, COL_Y[0] - half)]
    if i % 2:
        ring.reverse()
    tour += [(x, y, PIER_Z) for x, y in ring]
xs = [PIER_X[0] - 2.0] + [(a + b) / 2 for a, b in zip(PIER_X, PIER_X[1:])] + [PIER_X[-1] + 2.0]
tour += [(x, Y0, UNDER_Z) for x in reversed(xs)]
side = Y0 - WIDTH / 2 - S
tour += [(x, side, SIDE_Z) for x in xs]
side = Y0 + WIDTH / 2 + S
tour += [(x, side, SIDE_Z) for x in reversed(xs)]
tour.append((0.0, 0.0, 2.0))
tour = [[round(v, 2) for v in p] for p in tour]

# --- what else is there ---------------------------------------------------------------------
# Nothing within 1.2 m (horizontally) of a viewpoint, nor within 3 m of the spawn point.
for x, y, _ in tour:
    w.keepout.append((x, y, 1.2))
w.keepout.append((0.0, 0.0, 3.0))
# A truck parked beside the bridge: it hides the near columns' bottoms from that side.
for _ in range(500):
    tx = random.uniform(-LENGTH / 2, LENGTH / 2)
    ty = Y0 + random.choice([-1, 1]) * random.uniform(WIDTH / 2 + 2.0, WIDTH / 2 + 5.0)
    if w.free(tx, ty, 2.75, 0.5):
        w.static_box('truck', tx, ty, 5.0, 2.2, 2.6, BUILDING)
        w.placed.append((tx, ty, 2.75))
        break
# Crates beside the piers and along the bridge.
crates = 0
for _ in range(500):
    if crates == 5:
        break
    x = random.uniform(-LENGTH / 2 - 2, LENGTH / 2 + 2)
    y = Y0 + random.choice([-1, 1]) * random.uniform(WIDTH / 2 + 0.8, WIDTH / 2 + 5.0)
    sx, sy = random.uniform(0.8, 1.6), random.uniform(0.8, 1.6)
    r = max(sx, sy) / 2 * 1.42
    if not w.free(x, y, r, 1.2):
        continue
    w.static_box(f'crate_{crates}', x, y, sx, sy, random.uniform(0.8, 1.8), CRATE,
                 yaw=random.uniform(0, 3.14))
    w.placed.append((x, y, r))
    crates += 1

inspect = [s['name'] for s in w.statics if s['name'].startswith('bridge_')]
summary = (f'seed {args.seed}: {N_PIERS} piers, deck {LENGTH:.1f} x {WIDTH:.1f} m at '
           f'{DECK_BOTTOM:.2f} m, {len(tour)} viewpoints at {S:g} m')
comment = f"""
    <!--
      {args.name} (ENU, the drone spawns at the origin), generated by ../make_inspection_site.py:
      a road bridge to inspect, {summary}.
    -->
"""
(HERE / 'worlds' / f'{args.name}.sdf').write_text(w.sdf(args.name, comment, textured_ground=True))
(HERE / 'worlds' / f'{args.name}.json').write_text(json.dumps(
    {'seed': args.seed, 'tour_enu': tour, 'statics': w.statics, 'movers': [],
     'inspect': inspect, 'standoff': S,
     # faces of the inspected parts at or above this height are not to be inspected (the
     # deck's top: above the planner's ceiling)
     'inspect_below': round(DECK_BOTTOM + DECK_T - 0.01, 3)}, indent=1))
print(summary)
