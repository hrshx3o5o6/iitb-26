import math

import pytest

from resq_rescue_adapter.adapter import (ClueGate, LocalSimulationRescueAdapter, OrganizerRescueAdapter,
                                         confirm_against_memory, make_adapter)

CLUES = [{"target_entity_type": "SURVIVOR", "landmark_type": "RED_TANK",
          "spatial_relation": "BESIDE", "search_radius_m": 2.0}]


def test_outside_radius_fails():
    a = LocalSimulationRescueAdapter(1.0)
    r = a.request_confirmation("S-0001", (0, 0), (2, 0))
    assert not r.confirmed and r.confirmation_id == ""
    assert "assistance radius" in r.reason


def test_inside_radius_succeeds_and_is_labelled_simulated():
    a = LocalSimulationRescueAdapter(1.0)
    r = a.request_confirmation("S-0001", (0, 0), (0.6, 0.6))
    assert r.confirmed
    assert r.confirmation_id == "LOCAL-SIM-CONF-0001"
    assert "SIMULATED" in r.reason
    assert math.isclose(r.distance_m, math.hypot(0.6, 0.6))


def test_repeat_confirmation_is_idempotent():
    a = LocalSimulationRescueAdapter(1.0)
    first = a.request_confirmation("S-0001", (0, 0), (0.5, 0))
    again = a.request_confirmation("S-0001", (5, 5), (0.5, 0))
    assert again.confirmed and again.confirmation_id == first.confirmation_id
    assert a.request_confirmation("S-0002", (0, 0), (0.1, 0)).confirmation_id == "LOCAL-SIM-CONF-0002"


def test_rejects_empty_id_and_nan():
    a = LocalSimulationRescueAdapter(1.0)
    assert not a.request_confirmation("", (0, 0), (0, 0)).confirmed
    assert not a.request_confirmation("S-1", (float("nan"), 0), (0, 0)).confirmed


def test_failed_confirmation_releases_no_clue():
    a, gate = LocalSimulationRescueAdapter(1.0), ClueGate(CLUES)
    assert gate.on_confirmation(a.request_confirmation("S-0001", (0, 0), (3, 0))) is None
    clue = gate.on_confirmation(a.request_confirmation("S-0001", (0, 0), (0.5, 0)))
    assert clue["source_survivor_id"] == "S-0001"
    assert clue["clue_id"] == "C-0001" and clue["status"] == "RELEASED"


def test_clue_released_once_per_survivor_and_exhausts():
    a, gate = LocalSimulationRescueAdapter(1.0), ClueGate(CLUES)
    c = a.request_confirmation("S-0001", (0, 0), (0.5, 0))
    assert gate.on_confirmation(c) is not None
    assert gate.on_confirmation(c) is None
    assert gate.on_confirmation(a.request_confirmation("S-0002", (0, 0), (0.5, 0))) is None


def test_organizer_adapter_is_not_invented():
    with pytest.raises(NotImplementedError):
        OrganizerRescueAdapter().request_confirmation("S-1", (0, 0), (0, 0))


def test_factory():
    assert isinstance(make_adapter("local_simulation", 1.0), LocalSimulationRescueAdapter)
    with pytest.raises(ValueError):
        make_adapter("bogus", 1.0)
    with pytest.raises(ValueError):
        LocalSimulationRescueAdapter(0)


def test_unknown_survivor_is_rejected_and_releases_no_clue():
    adapter = LocalSimulationRescueAdapter(1.2)
    gate = ClueGate([{"target_entity_type": "SURVIVOR", "landmark_type": "RED_TANK",
                      "spatial_relation": "BESIDE", "search_radius_m": 2.0}])
    r = confirm_against_memory(adapter, "S-0099", (1.0, 1.0), None)
    assert not r.confirmed and r.reason == "survivor not in semantic memory"
    assert gate.on_confirmation(r) is None


def test_distance_uses_stored_position():
    adapter = LocalSimulationRescueAdapter(1.2)
    assert not confirm_against_memory(adapter, "S-0001", (0.0, 0.0), (3.0, 0.0)).confirmed
    assert confirm_against_memory(adapter, "S-0001", (2.2, 0.0), (3.0, 0.0)).confirmed


def test_memory_unavailable_reason_is_reported():
    r = confirm_against_memory(LocalSimulationRescueAdapter(1.2), "S-0001", (0.0, 0.0), None,
                               "semantic memory query service unavailable")
    assert not r.confirmed and r.reason == "semantic memory query service unavailable"
