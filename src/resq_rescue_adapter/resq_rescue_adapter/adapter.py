"""Rescue confirmation boundary and clue release gate (ROS-free).

The LocalSimulationRescueAdapter is a development/demo stand-in, visibly
labelled as simulated. It never sees Gazebo spawn coordinates: it compares
the robot's TF pose with the perception-derived survivor position.
"""
from __future__ import annotations

import abc
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

LOCAL_SIMULATION = "LOCAL_SIMULATION"


@dataclass
class RescueConfirmation:
    confirmed: bool
    survivor_id: str
    confirmation_id: str
    reason: str
    distance_m: float
    adapter_name: str


class RescueAdapter(abc.ABC):
    name = "ABSTRACT"

    @abc.abstractmethod
    def request_confirmation(self, survivor_id: str, robot_xy: Tuple[float, float],
                             survivor_xy: Tuple[float, float]) -> RescueConfirmation:
        ...


class LocalSimulationRescueAdapter(RescueAdapter):
    name = LOCAL_SIMULATION

    def __init__(self, assistance_radius_m: float) -> None:
        if assistance_radius_m <= 0:
            raise ValueError("assistance_radius_m must be positive")
        self.assistance_radius_m = assistance_radius_m
        self._confirmed: Dict[str, str] = {}

    def request_confirmation(self, survivor_id, robot_xy, survivor_xy):
        dist = math.hypot(robot_xy[0] - survivor_xy[0], robot_xy[1] - survivor_xy[1])
        if not survivor_id:
            return RescueConfirmation(False, survivor_id, "", "empty survivor_id", dist, self.name)
        if not all(math.isfinite(v) for v in (*robot_xy, *survivor_xy)):
            return RescueConfirmation(False, survivor_id, "", "non-finite pose", dist, self.name)
        if survivor_id in self._confirmed:
            return RescueConfirmation(True, survivor_id, self._confirmed[survivor_id],
                                      "already confirmed (idempotent)", dist, self.name)
        if dist > self.assistance_radius_m:
            return RescueConfirmation(False, survivor_id, "",
                                      f"robot {dist:.2f} m from survivor > assistance radius "
                                      f"{self.assistance_radius_m:.2f} m", dist, self.name)
        conf_id = f"LOCAL-SIM-CONF-{len(self._confirmed) + 1:04d}"
        self._confirmed[survivor_id] = conf_id
        return RescueConfirmation(True, survivor_id, conf_id,
                                  f"SIMULATED: robot within assistance radius ({dist:.2f} m)", dist, self.name)


class OrganizerRescueAdapter(RescueAdapter):
    """Placeholder. The organizer's service/action/topic API is not yet published."""
    name = "ORGANIZER"

    def request_confirmation(self, survivor_id, robot_xy, survivor_xy):
        raise NotImplementedError("Organizer rescue API not specified; see docs/interfaces.md")


def confirm_against_memory(adapter: RescueAdapter, survivor_id: str, robot_xy: Tuple[float, float],
                           stored_xy: Optional[Tuple[float, float]],
                           missing_reason: str = "survivor not in semantic memory") -> RescueConfirmation:
    """Distance is checked against the semantic-memory position, never a caller-supplied one."""
    if stored_xy is None:
        return RescueConfirmation(False, survivor_id, "", missing_reason, math.nan, adapter.name)
    return adapter.request_confirmation(survivor_id, robot_xy, stored_xy)


class ClueGate:
    """Releases configured clues in rescue order, only for confirmed rescues."""

    def __init__(self, scripted_clues: List[dict]) -> None:
        self._pending = list(scripted_clues)
        self._released_for: Dict[str, dict] = {}
        self._counter = 0

    def on_confirmation(self, confirmation: RescueConfirmation) -> Optional[dict]:
        if not confirmation.confirmed or not confirmation.confirmation_id:
            return None
        if confirmation.survivor_id in self._released_for:
            return None
        if not self._pending:
            return None
        self._counter += 1
        clue = dict(self._pending.pop(0))
        clue.setdefault("clue_id", f"C-{self._counter:04d}")
        clue["source_survivor_id"] = confirmation.survivor_id
        clue["status"] = "RELEASED"
        self._released_for[confirmation.survivor_id] = clue
        return clue


def make_adapter(name: str, assistance_radius_m: float) -> RescueAdapter:
    if name == "local_simulation":
        return LocalSimulationRescueAdapter(assistance_radius_m)
    if name == "organizer":
        return OrganizerRescueAdapter()
    raise ValueError(f"unknown rescue adapter {name!r}")
