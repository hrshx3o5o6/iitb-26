"""Contact episodes from the evaluation bumper (no ROS; evaluation only)."""
from __future__ import annotations

from typing import Dict, List, Sequence, Tuple


def model_of(collision_name: str) -> str:
    """The model is the part of a scoped collision name before the first '::'."""
    return collision_name.split("::", 1)[0]


class ContactEpisodes:
    """Groups contact messages into episodes: contact with one model, no gap longer than ``gap_sec``.

    A pair is (collision1, collision2) as scoped names. Pairs without exactly one robot side are ignored, and so are
    contacts with models in ``ignore``.
    """

    def __init__(self, robot: str = "resq", ignore: Sequence[str] = ("ground",), gap_sec: float = 1.0):
        self.robot = robot
        self.ignore = tuple(ignore)
        self.gap_sec = gap_sec
        self._episodes: Dict[str, List[dict]] = {}

    def add(self, t: float, pairs: Sequence[Tuple[str, str]]) -> None:
        for a, b in pairs:
            ma, mb = model_of(a), model_of(b)
            if (ma == self.robot) == (mb == self.robot):
                continue                       # both or neither side is the robot
            mine, other = (a, b) if ma == self.robot else (b, a)
            model = model_of(other)
            if model in self.ignore:
                continue
            eps = self._episodes.setdefault(model, [])
            if eps and t - eps[-1]["end"] <= self.gap_sec:
                ep = eps[-1]
                ep["end"] = max(ep["end"], t)
                ep["start"] = min(ep["start"], t)
            else:
                ep = {"model": model, "start": t, "end": t, "_parts": set()}
                eps.append(ep)
            ep["_parts"].add(mine)

    def episodes(self) -> List[dict]:
        out = []
        for eps in self._episodes.values():
            for ep in eps:
                out.append({"model": ep["model"], "start": ep["start"], "end": ep["end"],
                            "robot_collision": ",".join(sorted(ep["_parts"]))})
        return sorted(out, key=lambda e: (e["start"], e["model"]))


def has_publisher(info: str) -> bool:
    """True if the ``gz topic -i`` text lists a publisher (subscribers alone, such as the bridge, do not count)."""
    in_publishers = False
    for line in info.splitlines():
        if line.startswith("Publishers"):
            in_publishers = True
        elif line.startswith("Subscribers"):
            in_publishers = False
        elif in_publishers and "gz.msgs.Contacts" in line:
            return True
    return False
