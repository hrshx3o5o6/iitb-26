"""Live console view of a simulated mission: the map being built, the robot, mission state and the event log.

    python3 live_console.py --seed 1001                                   # small, normal, day
    python3 live_console.py --seed 1001 --size medium --difficulty hard --lighting smoky --speed 8

The map shows only what the team knows: free space, walls, its own estimated pose, survivors it has
located, markers it has seen, fire hazards and the clue search circle. The true robot position and the
hidden survivors are NOT drawn until the team has found them. --speed is simulated seconds per real second.
"""
import argparse
import os
import time

import numpy as np
from rich.console import Console, Group
from rich.live import Live
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

import run_mission
from sim.world import LIGHTING
from team import planner

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_COLS = 78
LOG_LINES = 22


class Dashboard:
    def __init__(self, speed, name):
        self.speed = speed
        self.name = name
        self.log = []
        self.started = None
        self.last = None

    # ----------------------------------------------------------- map rendering
    def _map_text(self, snap):
        # grid indices are [x, y]; the display wants rows = y (top = far +y), columns = x
        grid = snap["grid"].T
        n = grid.shape[0]
        sx = max(1, int(np.ceil(n / MAP_COLS)))          # cells per character horizontally
        sy = 2 * sx                                      # terminal characters are about twice as tall as wide
        occ = grid > 0.5
        free = grid < -0.2

        def reduce(mask):
            my, mx = n // sy * sy, n // sx * sx
            return mask[:my, :mx].reshape(my // sy, sy, mx // sx, sx).any(axis=(1, 3))

        occ_c, free_c = reduce(occ), reduce(free) & ~reduce(occ)
        H, W = occ_c.shape
        glyph = np.full((H, W), "·", dtype=object)          # unknown: dotted
        style = np.full((H, W), "grey30", dtype=object)
        glyph[free_c] = " "                                 # known free: blank
        style[free_c] = "grey15"
        glyph[occ_c] = "█"
        style[occ_c] = "white"
        canvas = [[(glyph[r, c], style[r, c]) for c in range(W)] for r in range(H)]
        origin, res = planner.ORIGIN, planner.RES
        top_y = origin + n * res

        def put(x, y, ch, st):
            c = int((x - origin) / (sx * res))
            r = int((top_y - y) / (sy * res))
            if 0 <= r < H and 0 <= c < W:
                canvas[r][c] = (ch, st)

        for x, y in snap["fire_zones"]:
            put(x, y, "▒", "red")
        for mid, (x, y) in snap["markers_seen"].items():
            put(x, y, "^", "magenta")
        for x, y in snap["survivors_located"]:
            put(x, y, "S", "bold green")
        for x, y in snap["candidates"]:
            put(x, y, "?", "yellow")
        if snap["search_circle"] is not None:
            (cx, cy), rad = snap["search_circle"]
            for ang in np.linspace(0, 2 * np.pi, 48, endpoint=False):
                put(cx + rad * np.cos(ang), cy + rad * np.sin(ang), "o", "cyan")
        put(0.0, 0.0, "B", "bold")
        put(snap["est"][0], snap["est"][1], "@", "bold bright_blue")

        text = Text()
        for row in canvas:
            for ch, st in row:
                text.append(ch, style=st)
            text.append("\n")
        return text

    # ----------------------------------------------------------- panels
    def _status_table(self, snap):
        t = Table.grid(padding=(0, 2))
        t.add_column(style="grey70")
        t.add_column()
        left = snap["time_limit"] - snap["t"]
        t.add_row("world", self.name)
        t.add_row("sim time", f"{snap['t']:6.1f} s / {snap['time_limit']:.0f} s   ({left:6.1f} s left)")
        t.add_row("state", Text(snap["state"], style="bold cyan"))
        t.add_row("rescued", f"{snap['rescued']} / {snap['survivors_total']}")
        t.add_row("score", f"{snap['score']:.0f}")
        t.add_row("pose (team)", f"x {snap['est'][0]:6.1f}  y {snap['est'][1]:6.1f}  th {np.degrees(snap['est'][2]):6.1f}°")
        wall = time.time() - self.started
        t.add_row("speed", f"{snap['t'] / max(wall, 1e-6):4.1f}× real time  (target {self.speed:g}×)")
        return Panel(t, title="mission", border_style="cyan")

    def _log_panel(self):
        text = Text()
        for ts, src, msg in self.log[-LOG_LINES:]:
            colour = "magenta" if src == "REF " else "blue"
            text.append(f"{ts:7.1f}s ", style="grey50")
            text.append(f"[{src}] ", style=colour)
            text.append(msg[:110] + "\n")
        return Panel(text, title="event log (team and referee)", border_style="green")

    def render(self, snap):
        header = Text.assemble(("RESQ · SparkX-style rescue mission (simulated)", "bold"),
                               ("   █ wall  · unknown  ' ' free  @ rover  S located  ? candidate  "
                                "^ marker  ▒ fire  o clue circle  B base", "grey70"))
        top = Table.grid(expand=True)
        top.add_column(ratio=3)
        top.add_column(ratio=2)
        map_panel = Panel(self._map_text(snap), title="team map (what the rover knows)", border_style="white")
        top.add_row(map_panel, Group(self._status_table(snap), self._log_panel()))
        return Group(header, top)

    # ----------------------------------------------------------- driving
    def on_snapshot(self, snap, live):
        if self.started is None:
            self.started = time.time()
        for src, msg in snap["new_events"]:
            self.log.append((snap["t"], src, msg))
        # pace: keep simulated time close to speed × wall time
        target_wall = self.started + snap["t"] / self.speed
        delay = target_wall - time.time()
        if delay > 0:
            time.sleep(min(delay, 0.5))
        if self.last is None or time.time() - self.last > 0.15 or snap["t"] >= snap["time_limit"] - 0.5:
            live.update(self.render(snap))
            self.last = time.time()


def make_snapshot_view(snap):
    """Only what the team knows, for drawing. Built from the observer's snapshot and the team's memory."""
    mem = snap["memory"]
    world = snap["world"]
    located = [(r["x"], r["y"]) for r in mem.survivors if r["status"] == "RESCUED" or r["n"] >= 2]
    candidates = [(r["x"], r["y"]) for r in mem.survivors if r["status"] == "CANDIDATE" and r["n"] < 2]
    markers = {mid: (m["x"], m["y"]) for mid, m in mem.markers.items()}
    circle = None
    for hid, st in snap["clue_status"].items():
        if st == "SEARCHING":
            clue = next((c for c in world.clues if c.hint_id == hid), None)
            if clue is not None and clue.marker_id in markers:
                from team.interfaces import Hint
                circle = mem.resolve_clue(Hint(hid, "", clue.marker_id, clue.bearing_deg, clue.distance_m))
    return {
        "grid": snap["grid"], "world": world, "t": snap["t"], "time_limit": snap["time_limit"],
        "state": snap["state"], "rescued": snap["rescued"], "score": snap["score"],
        "survivors_total": len(world.survivors()), "est": (snap["est"].x, snap["est"].y, snap["est"].th),
        "survivors_located": located, "candidates": candidates, "markers_seen": markers,
        "fire_zones": [(f.x, f.y) for f in world.fires], "search_circle": circle,
        "new_events": snap["new_events"],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1001)
    ap.add_argument("--size", choices=["small", "medium", "large"], default="small")
    ap.add_argument("--difficulty", choices=["easy", "normal", "hard"], default="normal")
    ap.add_argument("--lighting", choices=list(LIGHTING), default="day")
    ap.add_argument("--speed", type=float, default=8.0, help="simulated seconds per real second")
    ap.add_argument("--model", default=os.path.join(HERE, "models", "person_logreg.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "runs"))
    args = ap.parse_args()

    name = run_mission.run_name(args.seed, args.size, args.difficulty, args.lighting)
    out_dir = os.path.join(args.out, name)
    dash = Dashboard(args.speed, f"seed {args.seed} · {args.size} · {args.difficulty} · {args.lighting}")
    console = Console()

    def observer(snap):
        view = make_snapshot_view(snap)
        view["survivors_total"] = len(snap["world"].survivors())
        dash.on_snapshot(view, live)

    with Live(console=console, refresh_per_second=8, screen=True) as live:
        summary = run_mission.run(args.seed, out_dir, args.model, args.size, args.difficulty, args.lighting,
                                  observer=observer)

    sc = summary["score"]
    console.print(Panel(
        f"Finish: {sc['finish_reason']}\n"
        f"Rescued {len(sc['rescued'])} / {sc['survivors_total']}   rejected reports {sc['rejected_reports']}\n"
        f"Score {sc['total']}   (events {sc['collision_and_rescue_events']:+.0f}, clue {sc['clue_bonus']:+.0f}, "
        f"map {sc['map_score']}, record {sc['semantic_score']})\n"
        f"Artefacts: {out_dir}",
        title="mission complete", border_style="green"))


if __name__ == "__main__":
    main()
