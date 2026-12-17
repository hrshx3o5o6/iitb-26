"""Procedural disaster block (simulator ground truth). Seeded: a seed and a spec always give the same world.

The spec follows the public SparkX vocabulary (docs/RULES.md section 1):

  size        small 78 x 78 m, 15 min, 5 survivors
              medium 117 x 82 m, 20 min, 7 survivors
              large 117 x 117 m, 25 min, 9 survivors
  difficulty  easy   -1 survivor, 1 mannequin, 1 fire, no blockage, no aftershock
              normal  0 survivors, 2 mannequins, 3 fires, 1 blockage, 1 aftershock
              hard  +1 survivor, 3 mannequins, 5 fires, 2 blockages, 2 aftershocks, +5 min
  lighting    day, afternoon, dusk (no heat sources), smoky (heat sources: 6 / 10 / 14 by size)

Layout (metres, world frame; the robot starts at (0, 0) facing +x, so the team's map frame equals this frame):
  * solid boundary at +-half_x, +-half_y
  * three streets along x (at -sx, 0, sx) and three along y (at -sy, 0, sy), 6 m wide
  * inner blocks between the streets, each with 1-3 solid buildings
  * numbered markers at every street junction and at the midpoints between junctions
  * survivors (some hidden inside blocks, as clue targets), mannequins, fires, heat sources
  * blockages at start, and aftershock rubble that appears during the run (world.tick(t))

Team code never imports this module. The team receives sensor data and the public mission info only.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from .geometry import point_rect_distance

BASE_ZONE_M = 3.0
ROBOT_RADIUS_M = 0.4
STREET_HALF = 3.0
GRID_RES = 0.25

# Body size (width, height) in metres per posture, as seen from the side.
POSTURES = {"standing": (0.5, 1.7), "sitting": (0.6, 1.2), "lying": (1.6, 0.5)}
SHIRTS = [(200, 40, 40), (40, 90, 200), (40, 160, 60), (230, 160, 30), (120, 40, 160), (20, 170, 170)]
HEAT_DECOY_KINDS = {"drum": (0.6, 0.9, (120, 120, 125)), "locker": (0.5, 1.8, (150, 150, 160))}
COMPASS = ["north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"]
CARDINALS = {"north": 0.0, "east": 90.0, "south": 180.0, "west": 270.0}

SIZES = {
    "small": dict(half_x=39.0, half_y=39.0, sx=26.0, sy=26.0, survivors=5, time_s=900.0, heat=6),
    "medium": dict(half_x=58.5, half_y=41.0, sx=39.0, sy=27.0, survivors=7, time_s=1200.0, heat=10),
    "large": dict(half_x=58.5, half_y=58.5, sx=39.0, sy=39.0, survivors=9, time_s=1500.0, heat=14),
}
DIFFICULTY = {
    "easy": dict(survivor_delta=-1, mannequins=1, fires=1, blockages=0, aftershocks=0, time_delta=0.0),
    "normal": dict(survivor_delta=0, mannequins=2, fires=3, blockages=1, aftershocks=1, time_delta=0.0),
    "hard": dict(survivor_delta=1, mannequins=3, fires=5, blockages=2, aftershocks=2, time_delta=300.0),
}
LIGHTING = ("day", "afternoon", "dusk", "smoky")


@dataclass
class Spec:
    size: str
    difficulty: str
    lighting: str
    half_x: float
    half_y: float
    sx: float
    sy: float
    time_limit_s: float
    survivors: int
    mannequins: int
    fires: int
    heat_sources: int
    blockages: int
    aftershocks: int

    @property
    def smoky(self):
        return self.lighting == "smoky"

    @property
    def half(self):
        return max(self.half_x, self.half_y)


def make_spec(size="small", difficulty="normal", lighting="day"):
    if size not in SIZES:
        raise ValueError(f"size must be one of {list(SIZES)}")
    if difficulty not in DIFFICULTY:
        raise ValueError(f"difficulty must be one of {list(DIFFICULTY)}")
    if lighting not in LIGHTING:
        raise ValueError(f"lighting must be one of {list(LIGHTING)}")
    s, d = SIZES[size], DIFFICULTY[difficulty]
    return Spec(size=size, difficulty=difficulty, lighting=lighting,
                half_x=s["half_x"], half_y=s["half_y"], sx=s["sx"], sy=s["sy"],
                time_limit_s=s["time_s"] + d["time_delta"],
                survivors=s["survivors"] + d["survivor_delta"],
                mannequins=d["mannequins"], fires=d["fires"],
                heat_sources=s["heat"] if lighting == "smoky" else 0,
                blockages=d["blockages"], aftershocks=d["aftershocks"])


@dataclass
class Person:
    id: str
    x: float
    y: float
    posture: str
    shirt: tuple
    kind: str = "survivor"       # "survivor" (warm, alive) or "mannequin" (cold decoy)
    temp_k: float = 305.0

    @property
    def size(self):
        return POSTURES[self.posture]


@dataclass
class HeatDecoy:
    x: float
    y: float
    kind: str                    # "drum" or "locker": warm, person-sized, not a person
    temp_k: float


@dataclass
class Fire:
    x: float
    y: float
    radius: float = 2.5


@dataclass
class Marker:
    id: int
    x: float
    y: float


@dataclass
class Clue:
    hint_id: str
    survivor_id: str             # the person the clue points to (the target)
    marker_id: int
    bearing_deg: float           # compass bearing marker -> person, 0 = north, 90 = east
    distance_m: float
    text: str
    relation: str = "NEAR"       # BESIDE | NEAR | NORTH_OF | SOUTH_OF | EAST_OF | WEST_OF
    released_by: str = ""        # the rescued person whose rescue releases this clue


@dataclass
class World:
    seed: int
    spec: Spec
    rects: np.ndarray            # (M, 4) solid rectangles: boundary, buildings, blockages, active aftershocks
    buildings: list
    blockages: list = field(default_factory=list)
    aftershocks: list = field(default_factory=list)      # [(t_seconds, rect)] not yet applied
    people: list = field(default_factory=list)
    decoys: list = field(default_factory=list)
    fires: list = field(default_factory=list)
    markers: list = field(default_factory=list)
    clues: list = field(default_factory=list)

    @property
    def smoky(self):
        return self.spec.smoky

    def tick(self, t, robot_xy=None):
        """Apply aftershock rubble whose time has come. Rubble never drops on the rover: it waits 10 s instead."""
        applied, keep = [], []
        for when, rect in self.aftershocks:
            if when > t:
                keep.append((when, rect))
            elif robot_xy is not None and point_rect_distance(robot_xy[0], robot_xy[1], rect) < 3.0:
                keep.append((when + 10.0, rect))
            else:
                applied.append((when, rect))
                self.rects = np.vstack([self.rects, np.asarray(rect, dtype=float)[None, :]])
        self.aftershocks = keep
        return applied

    def survivors(self):
        return [p for p in self.people if p.kind == "survivor"]

    def solid_circles(self):
        """(K, 3) circles that block lidar: people, heat sources, marker posts."""
        rows = [(p.x, p.y, 0.3) for p in self.people]
        rows += [(d.x, d.y, 0.3) for d in self.decoys]
        rows += [(m.x, m.y, 0.15) for m in self.markers]
        return np.array(rows, dtype=float).reshape(-1, 3)

    def clue_released_by(self, survivor_id):
        """The clue that a rescue of this person releases (their clue points to someone else), or None."""
        for c in self.clues:
            if c.released_by == survivor_id:
                return c
        return None

    def public_info(self):
        """What the competition publishes about the world (public.yaml). Nothing about where people are."""
        sp = self.spec
        return {"name": f"{sp.size}_{sp.lighting}_{sp.difficulty}_{self.seed}", "size": sp.size,
                "difficulty": sp.difficulty, "lighting": sp.lighting, "time_limit_s": sp.time_limit_s,
                "arena_m": [2 * sp.half_x, 2 * sp.half_y], "markers_total": len(self.markers),
                "marker_dictionary": "DICT_4X4_100", "marker_tag_size_m": 0.825,
                "blockages_at_start": len(self.blockages), "aftershocks_planned": len(self.aftershocks)}

    def private_scenario(self):
        """Ground truth (private/scenario.yaml). Used by the referee and the viewer, never by the team."""
        return {
            "survivors": [{"id": p.id, "x": round(p.x, 2), "y": round(p.y, 2), "posture": p.posture,
                           "temp_k": round(p.temp_k, 1)} for p in self.survivors()],
            "mannequins": [{"id": p.id, "x": round(p.x, 2), "y": round(p.y, 2)}
                           for p in self.people if p.kind == "mannequin"],
            "heat_sources": [{"kind": d.kind, "x": round(d.x, 2), "y": round(d.y, 2)} for d in self.decoys],
            "fires": [{"x": f.x, "y": f.y, "radius": f.radius} for f in self.fires],
            "markers": [{"id": m.id, "x": m.x, "y": m.y} for m in self.markers],
            "clues": [{"hint": c.hint_id, "target": c.survivor_id, "released_by": c.released_by,
                       "relation": c.relation, "text": c.text} for c in self.clues],
            "aftershocks": [{"t": t, "rect": list(map(float, r))} for t, r in self.aftershocks],
        }


# ---------------------------------------------------------------- geometry helpers
def _cell(x, y, res, half_x, half_y):
    n_x = int(round(2 * half_x / res))
    n_y = int(round(2 * half_y / res))
    i = int(np.clip((x + half_x) / res, 0, n_x - 1))
    j = int(np.clip((y + half_y) / res, 0, n_y - 1))
    return i, j


FIRE_KEEPOUT_M = 3.4      # rules: the rover's centre stays >= 3.4 m from every fire centre


def reachable_mask(rects, half_x, half_y, res=0.5, clearance=ROBOT_RADIUS_M + 0.1, fires=()):
    """Cells a robot centre can occupy and that are connected to the base. Fire keepout discs block too."""
    n_x, n_y = int(round(2 * half_x / res)), int(round(2 * half_y / res))
    xs = -half_x + (np.arange(n_x) + 0.5) * res
    ys = -half_y + (np.arange(n_y) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    blocked = np.zeros((n_x, n_y), dtype=bool)
    for x0, y0, x1, y1 in rects:
        blocked |= (gx >= x0 - clearance) & (gx <= x1 + clearance) & (gy >= y0 - clearance) & (gy <= y1 + clearance)
    for f in fires:
        blocked |= (gx - f.x) ** 2 + (gy - f.y) ** 2 <= FIRE_KEEPOUT_M ** 2
    free = (~blocked).astype(np.uint8)
    _, labels = cv2.connectedComponents(free, connectivity=4)
    base = labels[_cell(0.0, 0.0, res, half_x, half_y)]
    if base == 0:
        return np.zeros_like(blocked)
    return labels == base


def _on_street(spec, x, y):
    return any(abs(x - s) < STREET_HALF for s in (-spec.sx, 0.0, spec.sx)) or \
        any(abs(y - s) < STREET_HALF for s in (-spec.sy, 0.0, spec.sy))


def _free_point(rng, spec, rects, street_bias):
    for _ in range(4000):
        if rng.random() < street_bias:
            if rng.random() < 0.5:
                s = (-spec.sx, 0.0, spec.sx)[rng.integers(3)]
                x, y = s + rng.uniform(-STREET_HALF + 1, STREET_HALF - 1), rng.uniform(-spec.half_y + 3, spec.half_y - 3)
            else:
                s = (-spec.sy, 0.0, spec.sy)[rng.integers(3)]
                x, y = rng.uniform(-spec.half_x + 3, spec.half_x - 3), s + rng.uniform(-STREET_HALF + 1, STREET_HALF - 1)
        else:
            x, y = rng.uniform(-spec.half_x + 3, spec.half_x - 3), rng.uniform(-spec.half_y + 3, spec.half_y - 3)
        if min(point_rect_distance(x, y, r) for r in rects) > 1.5:
            return float(x), float(y)
    raise RuntimeError("could not place a point")


def _compass(bearing):
    return COMPASS[int(((bearing + 22.5) % 360) // 45)]


def _cardinal_of(bearing):
    """Cardinal name if the bearing is within 30 degrees of one, else None."""
    for name, b in CARDINALS.items():
        if abs((bearing - b + 180) % 360 - 180) <= 30:
            return name
    return None


# ---------------------------------------------------------------- generation
def generate(seed, size="small", difficulty="normal", lighting="day", smoky=None):
    """Build a world. `smoky=True/False` is kept for older callers and overrides `lighting`."""
    if smoky is not None:
        lighting = "smoky" if smoky else ("day" if lighting == "smoky" else lighting)
    spec = make_spec(size, difficulty, lighting)
    rng = np.random.default_rng(seed)
    for _ in range(60):
        world = _build(rng, seed, spec)
        if world is not None:
            return world
    raise RuntimeError(f"no valid world for seed {seed} ({size}, {difficulty}, {lighting})")


def _street_rubble(rng, spec):
    """A rubble barrier across one street: 8 m wide, 1.5 m thick, clear of the junctions."""
    if rng.random() < 0.5:
        s = (-spec.sx, 0.0, spec.sx)[rng.integers(3)]
        y0 = rng.uniform(-spec.half_y + 10, spec.half_y - 10)
        return (s - 4.0, y0, s + 4.0, y0 + 1.5)
    s = (-spec.sy, 0.0, spec.sy)[rng.integers(3)]
    x0 = rng.uniform(-spec.half_x + 10, spec.half_x - 10)
    return (x0, s - 1.0, x0 + 1.5, s + 1.0)


def _build(rng, seed, spec):
    hx, hy, sx, sy = spec.half_x, spec.half_y, spec.sx, spec.sy
    boundary = [(-hx - 1, -hy - 1, hx + 1, -hy), (-hx - 1, hy, hx + 1, hy + 1),
                (-hx - 1, -hy, -hx, hy), (hx, -hy, hx + 1, hy)]

    # inner blocks between the streets
    blocks = [(a, b, c, d) for a, b in ((-sx + STREET_HALF, -STREET_HALF), (STREET_HALF, sx - STREET_HALF))
              for c, d in ((-sy + STREET_HALF, -STREET_HALF), (STREET_HALF, sy - STREET_HALF))]
    per_block = 2 if spec.size == "small" else 3
    buildings = []
    for bx0, bx1, by0, by1 in blocks:
        for _ in range(int(rng.integers(1, per_block + 1))):
            for _try in range(20):
                w, h = rng.uniform(5, 8), rng.uniform(5, 8)
                x0 = rng.uniform(bx0 + 1, bx1 - 1 - w)
                y0 = rng.uniform(by0 + 1, by1 - 1 - h)
                cand = (x0, y0, x0 + w, y0 + h)
                if all(cand[2] + 1 < b[0] or cand[0] > b[2] + 1 or cand[3] + 1 < b[1] or cand[1] > b[3] + 1
                       for b in buildings):
                    buildings.append(cand)
                    break
    rects = np.array(boundary + buildings, dtype=float)
    world = World(seed=seed, spec=spec, rects=rects, buildings=buildings)

    # blockages at start: rubble across a street. Kept only if the base can still reach at least 95% of
    # the open ground it could reach before.
    base_reach = int(reachable_mask(world.rects, hx, hy).sum())
    for _ in range(spec.blockages):
        for _try in range(40):
            rect = _street_rubble(rng, spec)
            cand = np.vstack([world.rects, np.array([rect], dtype=float)])
            if int(reachable_mask(cand, hx, hy).sum()) >= 0.95 * base_reach:
                world.rects = cand
                world.blockages.append(rect)
                break
    rects = world.rects

    reach = reachable_mask(rects, hx, hy)

    def reachable(x, y):
        return bool(reach[_cell(x, y, 0.5, hx, hy)])

    # markers: junctions and midpoints between junctions
    xs, ys = (-sx, 0.0, sx), (-sy, 0.0, sy)
    spots = [(x, y) for x in xs for y in ys]
    spots += [((xs[i] + xs[i + 1]) / 2, y) for y in ys for i in range(2)]
    spots += [(x, (ys[i] + ys[i + 1]) / 2) for x in xs for i in range(2)]
    ids = rng.choice(np.arange(10, 100), size=len(spots), replace=False)
    for k, (x, y) in enumerate(spots):
        world.markers.append(Marker(id=int(ids[k]), x=x + 2.0, y=y + 2.0))

    # fires on streets, away from the base. A fire may not cut the streets: the base must still reach
    # at least 90% of the ground it could reach without it.
    open_before = int(reach.sum())
    for _ in range(spec.fires):
        for _try in range(300):
            x, y = _free_point(rng, spec, rects, street_bias=1.0)
            if not (np.hypot(x, y) > 8 and all(np.hypot(x - f.x, y - f.y) > 8 for f in world.fires)):
                continue
            trial = world.fires + [Fire(x, y)]
            if int(reachable_mask(rects, hx, hy, fires=trial).sum()) >= 0.9 * open_before:
                world.fires = trial
                break
    reach = reachable_mask(rects, hx, hy, fires=world.fires)

    def fire_clear(x, y, margin):
        return all(np.hypot(x - f.x, y - f.y) > f.radius + margin for f in world.fires)

    # survivors: half hidden inside blocks (clue targets), the rest on streets or open ground
    n_hidden = (spec.survivors + 1) // 2
    survivors, hidden_ids = [], set()
    postures = list(POSTURES)
    blocks_centres = [((a + b) / 2, (c + d) / 2) for a, b, c, d in blocks]

    def off_street(x, y):
        return all(abs(x - s_) >= STREET_HALF + 1.5 for s_ in (-sx, 0.0, sx)) and \
            all(abs(y - s_) >= STREET_HALF + 1.5 for s_ in (-sy, 0.0, sy))

    for _ in range(12000):
        if len(survivors) == spec.survivors:
            break
        want_hidden = len(hidden_ids) < n_hidden
        if want_hidden:
            bx, by = blocks_centres[rng.integers(len(blocks_centres))]
            x, y = bx + rng.uniform(-8, 8), by + rng.uniform(-8, 8)
            if not off_street(x, y) or min(point_rect_distance(x, y, r) for r in rects) < 1.5:
                continue
        else:
            x, y = _free_point(rng, spec, rects, street_bias=0.7)
        if np.hypot(x, y) < 8 or not reachable(x, y) or not fire_clear(x, y, 3.4):
            continue
        if any(np.hypot(x - s_.x, y - s_.y) < 7 for s_ in survivors):
            continue
        sid = f"S-{len(survivors) + 1:02d}"
        if want_hidden:
            hidden_ids.add(sid)
        survivors.append(Person(id=sid, x=x, y=y, posture=postures[rng.integers(len(postures))],
                                shirt=SHIRTS[rng.integers(len(SHIRTS))], kind="survivor",
                                temp_k=float(rng.uniform(303.0, 312.0))))
    if len(survivors) < spec.survivors or len(hidden_ids) < n_hidden:
        return None
    world.people.extend(survivors)

    # mannequins: person-shaped, ambient temperature
    mannequins = 0
    for _ in range(6000):
        if mannequins == spec.mannequins:
            break
        x, y = _free_point(rng, spec, rects, street_bias=0.7)
        if np.hypot(x, y) < 8 or not reachable(x, y) or not fire_clear(x, y, 3.4):
            continue
        if any(np.hypot(x - s_.x, y - s_.y) < 5 for s_ in world.people):
            continue
        world.people.append(Person(id=f"M-{mannequins + 1:02d}", x=x, y=y, posture="standing",
                                   shirt=(235, 235, 235), kind="mannequin", temp_k=298.0))
        mannequins += 1

    # heat sources (smoky only): warm, person-sized, not people
    placed = 0
    for _ in range(12000):
        if placed == spec.heat_sources:
            break
        x, y = _free_point(rng, spec, rects, street_bias=1.0)
        if np.hypot(x, y) < 8 or not reachable(x, y) or not fire_clear(x, y, 0.5):
            continue
        if any(np.hypot(x - p.x, y - p.y) < 6 for p in world.people):
            continue
        if any(np.hypot(x - d.x, y - d.y) < 6 for d in world.decoys):
            continue
        kind = "drum" if placed % 2 == 0 else "locker"
        world.decoys.append(HeatDecoy(x, y, kind, float(rng.uniform(304.0, 313.0))))
        placed += 1

    # aftershocks: rubble that appears mid-run, kept only if the base still reaches everyone
    for _ in range(spec.aftershocks):
        for _try in range(60):
            t = float(rng.uniform(0.25, 0.75) * spec.time_limit_s)
            rect = _street_rubble(rng, spec)
            cand = np.vstack([world.rects, np.array([rect], dtype=float)])
            r_all = reachable_mask(cand, hx, hy)
            if all(r_all[_cell(s_.x, s_.y, 0.5, hx, hy)] for s_ in world.survivors()):
                world.aftershocks.append((t, rect))
                world.rects = cand
                break
    # aftershock rubble joins the geometry only when tick() reaches its time
    world.rects = np.array(boundary + buildings + world.blockages, dtype=float)

    # clues: each hidden target is named by one marker, released by a rescue of a different person
    targets = [i for i, s_ in enumerate(survivors) if s_.id in hidden_ids]
    releasers = [i for i in rng.permutation(len(survivors)) if survivors[i].id not in hidden_ids]
    k = 0
    for idx in targets:
        s = survivors[idx]
        ranked = sorted(world.markers, key=lambda m: np.hypot(s.x - m.x, s.y - m.y))
        near = next((m for m in ranked if np.hypot(s.x - m.x, s.y - m.y) <= 25), None)
        if near is None:
            continue
        dist = float(np.hypot(s.x - near.x, s.y - near.y))
        bearing = round(float(np.degrees(np.arctan2(s.x - near.x, s.y - near.y)) % 360) / 5.0) * 5.0 % 360
        card = _cardinal_of(bearing)
        if dist <= 4.0:
            relation, text = "BESIDE", f"Someone is right beside marker {near.id}."
        elif card is not None and 5.0 <= dist <= 16.0:
            relation = f"{card.upper().replace('-', '_')}_OF"
            text = f"Someone is about {round(dist)} m {card} of marker {near.id}."
        else:
            relation = "NEAR"
            text = f"Someone is about {round(dist)} m {_compass(bearing)} of marker {near.id}."
        rel_idx = releasers[k % len(releasers)]      # visible survivors release the clues in turn
        k += 1
        world.clues.append(Clue(hint_id=f"C-{k:02d}", survivor_id=s.id, marker_id=near.id,
                                bearing_deg=float(bearing), distance_m=float(round(dist)), text=text,
                                relation=relation, released_by=survivors[rel_idx].id))
    return world
