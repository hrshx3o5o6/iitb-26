"""The clue maths: a search circle built from a marker and a bearing must contain the named person."""
import numpy as np

from sim.world import generate
from team.interfaces import Hint
from team.memory import SemanticMemory


def test_search_circle_contains_target_for_every_clue():
    for seed in (1000, 1001, 1002, 1003):
        w = generate(seed, smoky=True)
        mem = SemanticMemory()
        for m in w.markers:                       # the marker is known exactly here: tests the formula only
            mem.markers[m.id] = {"x": m.x, "y": m.y, "n": 1}
        for c in w.clues:
            hint = Hint(c.hint_id, c.text, c.marker_id, c.bearing_deg, c.distance_m)
            (cx, cy), r = mem.resolve_clue(hint)
            target = next(p for p in w.people if p.id == c.survivor_id)
            assert np.hypot(cx - target.x, cy - target.y) <= r, (seed, c.text)


def test_unknown_marker_gives_no_circle():
    mem = SemanticMemory()
    assert mem.resolve_clue(Hint("C-1", "x", 99, 0.0, 5.0)) is None


def test_bearing_convention_north_is_plus_y():
    mem = SemanticMemory()
    mem.markers[7] = {"x": 0.0, "y": 0.0, "n": 1}
    (cx, cy), _ = mem.resolve_clue(Hint("C-1", "x", 7, 0.0, 10.0))
    assert abs(cx) < 1e-9 and abs(cy - 10.0) < 1e-9
    (cx, cy), _ = mem.resolve_clue(Hint("C-2", "x", 7, 90.0, 10.0))
    assert abs(cx - 10.0) < 1e-9 and abs(cy) < 1e-9
