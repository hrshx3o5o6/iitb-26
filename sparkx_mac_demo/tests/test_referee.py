"""Referee rules, driven directly. The robot is a plain object with the truth fields the referee reads."""
from types import SimpleNamespace

import pytest

from sim.referee import Referee
from sim.world import generate


def _robot(x, y, th=0.0):
    return SimpleNamespace(x=x, y=y, th=th, v=0.0, w=0.0)


def _still_for(ref, robot, seconds, t0=0.0, dt=0.1):
    t = t0
    for _ in range(int(round(seconds / dt))):
        t += dt
        ref.tick(t, robot, dt, None)
    return t


@pytest.fixture
def world():
    return generate(1000, smoky=True)


def test_report_on_mannequin_is_rejected(world):
    m = next(p for p in world.people if p.kind == "mannequin")
    ref = Referee(world)
    r = _robot(m.x + 1.0, m.y)
    t = _still_for(ref, r, 2.5)
    res = ref.report_survivor(m.x, m.y, r.x, r.y)
    assert not res["success"] and res["code"] == "NO_SURVIVOR_IN_RANGE"


def test_report_needs_two_seconds_still(world):
    s = world.survivors()[0]
    ref = Referee(world)
    r = _robot(s.x + 1.0, s.y)
    ref.tick(0.1, r, 0.1, None)
    assert ref.report_survivor(s.x, s.y, r.x, r.y)["code"] == "NOT_STOPPED"


def test_confirmed_rescue_and_clue_release(world):
    s = next(p for p in world.survivors() if world.clue_released_by(p.id) is not None)
    ref = Referee(world)
    r = _robot(s.x + 1.2, s.y)
    t = _still_for(ref, r, 2.5)
    res = ref.report_survivor(s.x + 0.1, s.y, r.x, r.y)
    assert res["success"] and res["code"] == "CONFIRMED"
    assert len(res["hints"]) == 1 and res["hints"][0].marker_id == world.clue_released_by(s.id).marker_id


def test_rate_limit_is_not_judged(world):
    s = world.survivors()[0]
    ref = Referee(world)
    r = _robot(s.x + 1.0, s.y)
    t = _still_for(ref, r, 2.5)
    ref.report_survivor(s.x, s.y, r.x, r.y)            # first report (rejected or not, it is judged)
    res = ref.report_survivor(s.x, s.y, r.x, r.y)
    assert res["code"] == "RATE_LIMITED" and res["score_delta"] == 0


def test_rejection_penalty_escalates(world):
    s = world.survivors()[0]
    ref = Referee(world)
    far = _robot(s.x + 30.0, s.y)
    t = _still_for(ref, far, 2.5)
    deltas = []
    for _ in range(4):
        t += 3.1
        ref.tick(t, far, 0.1, None)
        deltas.append(ref.report_survivor(s.x, s.y, far.x, far.y)["score_delta"])
    assert deltas == [-25, -25, -25, -50]
