"""Run a simulated mission and publish it on the read-only bridge, for the RESQ viewer's SparkX tab.

    ./.venv/bin/python bus/serve.py --seed 1001 --size small --difficulty normal --lighting smoky --speed 8

Then open the viewer (cd viewer && npm run dev), choose the SparkX tab, and press Connect (ws://localhost:9091).
Team topics and the organiser topic are published separately; the viewer decides which one to show.
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import run_mission  # noqa: E402
from bus.messages import TOPICS, organiser_message, team_messages  # noqa: E402
from bus.rosbridge import Bridge  # noqa: E402
from sim.world import LIGHTING, SIZES, DIFFICULTY  # noqa: E402

MODEL = os.path.join(ROOT, "models", "person_logreg.json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1001)
    ap.add_argument("--size", choices=list(SIZES), default="small")
    ap.add_argument("--difficulty", choices=list(DIFFICULTY), default="normal")
    ap.add_argument("--lighting", choices=list(LIGHTING), default="smoky")
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--port", type=int, default=9091)
    ap.add_argument("--once", action="store_true", help="run one mission and stop serving after the hold")
    args = ap.parse_args()

    bridge = Bridge(port=args.port).start()
    print(f"bridge ready on ws://127.0.0.1:{args.port} (read-only). Waiting 3 s for the viewer to subscribe...")
    time.sleep(3)
    name = run_mission.run_name(args.seed, args.size, args.difficulty, args.lighting)
    rounds = 0
    try:
        while True:
            rounds += 1
            play_once(bridge, args, name, rounds)
            if args.once:
                break
    except KeyboardInterrupt:
        pass
    print("bridge stopped")


def play_once(bridge, args, name, rounds):
    out_dir = os.path.join(ROOT, "runs", f"bus_{name}_r{rounds}")
    started = time.time()
    released = set()

    def observer(snap):
        # pace to the requested speed: simulated seconds per real second
        delay = started + snap["t"] / args.speed - time.time()
        if delay > 0:
            time.sleep(min(delay, 0.5))
        for key, msg in team_messages(snap).items():
            if key == "events":
                for ev in msg:
                    bridge.publish(TOPICS["events"][0], ev)
            elif key == "hints":                       # a hint is published once, when it is released
                for h in msg:
                    if h["hint_id"] not in released:
                        released.add(h["hint_id"])
                        bridge.publish(TOPICS["hints"][0], h)
            else:
                bridge.publish(TOPICS[key][0], msg)
        bridge.publish(TOPICS["truth"][0], organiser_message(snap))

    summary = run_mission.run(args.seed, out_dir, MODEL, args.size, args.difficulty, args.lighting, observer=observer)
    sc = summary["score"]
    bridge.publish(TOPICS["status"][0], {
        "state": "DONE", "running": False, "finish": sc["finish_reason"], "score": sc["total"],
        "rescued": len(sc["rescued"]), "rejected": sc["rejected_reports"], "clue_bonus": sc["clue_bonus"],
        "map_score": sc["map_score"], "record_score": sc["semantic_score"],
        "artefacts": os.path.relpath(out_dir, ROOT)})
    print(f"round {rounds}: {sc['finish_reason']}  score {sc['total']}  rescued {len(sc['rescued'])}"
          f"  artefacts {os.path.relpath(out_dir, ROOT)}", flush=True)
    if not args.once:
        print("next mission starts in 10 s (Ctrl-C to stop)", flush=True)
        time.sleep(10)


if __name__ == "__main__":
    main()
