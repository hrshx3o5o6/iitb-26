#!/usr/bin/env python3
"""Batch runner for generated-world evaluation. Runs on the host, standard library only.

  run_batch.py --batch NAME --seeds 1,2,5-8 [--baseline] [--variants ml_on,ml_off] [--lighting day|dim|dusk]
               [--block-at SEC] [--wall-limit 2700] [--dry-run] [--report-only]

Everything goes to runs/eval/NAME/ (worlds/, results/, batch.json, report.md, report.json); each mission writes
runs/ev_<batch>_<world>_<variant>/. One simulation at a time. There is no option to rerun a failed run: use a new
batch name, so a failure cannot be replaced. Exit codes: 0 done, 1 missing model file, 2 settings differ from an
earlier batch.json, 3 a foreign container uses the resq:jazzy image, 4 a world could not be generated or a run could not be scored,
130 interrupted.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
IMAGE = "resq:jazzy"
YOLO = "src/resq_perception/models/yolo11n.onnx"
ML = "src/resq_ml_navigation/models/traversability_rf.joblib"
VARIANTS = ("ml_on", "ml_off")
ML_OFF = "frontier_explorer:\n  ros__parameters:\n    ml_penalty_weight: 0.0\n"
SETTINGS = ("baseline", "variants", "lighting", "block_at", "wall_limit")


def parse_seeds(text: str):
    seeds = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        m = re.fullmatch(r"(\d+)-(\d+)", part)
        if m:
            lo, hi = int(m.group(1)), int(m.group(2))
            if hi < lo:
                raise ValueError(f"bad seed range {part}")
            seeds.extend(range(lo, hi + 1))
        else:
            seeds.append(int(part))
    out = []
    for s in seeds:
        if s not in out:
            out.append(s)
    return out


def sh(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def dev(*args):
    return sh([os.path.join(ROOT, "scripts", "dev.sh"), *args])


def read_json(path):
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def write_json(path, doc):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(doc, fh, indent=1, sort_keys=True)
    os.replace(tmp, path)


def git_state():
    commit = sh(["git", "-C", ROOT, "rev-parse", "HEAD"]).stdout.strip() or None
    dirty = bool(sh(["git", "-C", ROOT, "status", "--porcelain"]).stdout.strip())
    return commit, dirty


def diff_hash():
    """Hash of the working tree relative to HEAD (tracked diff plus untracked file names and contents).

    The commit alone does not identify the tested code when the tree is dirty. None if git gives nothing.
    """
    diff = sh(["git", "-C", ROOT, "diff", "HEAD"]).stdout
    h = hashlib.sha256(diff.encode())
    for name in sorted(sh(["git", "-C", ROOT, "ls-files", "--others", "--exclude-standard"]).stdout.split("\n")):
        if not name or name.startswith("runs/") or name.startswith(".cache/"):
            continue
        h.update(name.encode())
        try:
            with open(os.path.join(ROOT, name), "rb") as fh:
                h.update(fh.read())
        except OSError:
            pass
    return h.hexdigest()[:16]


def running_resq_containers():
    """(name, label) of running containers whose image is resq:jazzy."""
    res = sh(["docker", "ps", "--filter", f"ancestor={IMAGE}", "--format", '{{.Names}}\t{{.Label "resq.eval"}}'])
    out = []
    for line in res.stdout.splitlines():
        if line.strip():
            name, _, label = line.partition("\t")
            out.append((name.strip(), label.strip()))
    return out


class Batch:
    def __init__(self, args):
        self.args = args
        self.name = args.batch
        self.dir = os.path.join(ROOT, "runs", "eval", self.name)
        self.worlds = os.path.join(self.dir, "worlds")
        self.results = os.path.join(self.dir, "results")
        self.container = f"resq_eval_{self.name}"
        self.variants = args.variants
        self.seeds = args.seeds

    def settings(self):
        a = self.args
        return {"baseline": bool(a.baseline), "variants": list(a.variants), "lighting": a.lighting,
                "block_at": a.block_at, "wall_limit": a.wall_limit}

    # -- planning

    def world_list(self):
        """(world name, seed or None, generator args) in run order."""
        worlds = []
        if self.args.baseline:
            worlds.append(("resq_disaster_eval", None, ["--baseline"]))
        for seed in self.seeds:
            name = f"rw_{seed:04d}" + (f"_{self.args.lighting}" if self.args.lighting else "")
            gen = ["--seed", str(seed)] + (["--lighting", self.args.lighting] if self.args.lighting else [])
            worlds.append((name, seed, gen))
        return worlds

    def plan(self):
        runs = []
        for i, (world, seed, gen) in enumerate(self.world_list()):
            order = list(self.variants)
            if i % 2 == 1:
                order.reverse()
            for variant in order:
                runs.append({"run_id": f"ev_{self.name}_{world}_{variant}", "world": world, "seed": seed,
                             "variant": variant, "gen": gen})
        return runs

    def path(self, *parts):
        return os.path.join(self.dir, *parts)

    def pending(self, run):
        return not os.path.exists(self.path("results", f"{run['run_id']}.result.json"))

    # -- steps

    def check_models(self):
        missing = [m for m in (YOLO, ML) if not os.path.isfile(os.path.join(ROOT, m))]
        if missing:
            print("missing model file(s): " + ", ".join(missing) + " (scripts/fetch_person_model.sh; "
                  "scripts/launch_demo.sh trains the traversability model)", file=sys.stderr)
            return 1
        return 0

    def check_containers(self):
        # A leftover of this runner (exact name and an ev_ label), running or stopped: remove it. Nothing else.
        res = sh(["docker", "ps", "-a", "--filter", f"name=^{self.container}$", "--format",
                  '{{.Names}}\t{{.Label "resq.eval"}}'])
        for line in res.stdout.splitlines():
            name, _, label = line.partition("\t")
            if name.strip() == self.container and label.strip().startswith("ev_"):
                print(f"removing my own leftover container {name.strip()}", file=sys.stderr)
                sh(["docker", "rm", "-f", self.container])
        for name, label in running_resq_containers():
            if name == self.container and label.startswith("ev_"):
                continue
            print(f"a container already uses {IMAGE}: {name}; not starting. I never stop it.", file=sys.stderr)
            return 3
        return 0

    def write_batch_json(self):
        path = self.path("batch.json")
        commit, dirty = git_state()
        old = read_json(path)
        now = self.settings()
        if old is not None:
            diff = [k for k in SETTINGS if old.get(k) != now[k]]
            if diff:
                print(f"batch {self.name} was started with different settings ({', '.join(diff)}); "
                      "use a new batch name", file=sys.stderr)
                return 2
            seeds = sorted(set(old.get("seeds", [])) | set(self.seeds))
            runs = {r["run_id"]: r for r in old.get("runs", [])}
        else:
            seeds = list(self.seeds)
            runs = {}
        for r in self.plan():
            runs[r["run_id"]] = {k: r[k] for k in ("run_id", "world", "seed", "variant")}
        write_json(path, {"batch": self.name, **now, "seeds": seeds, "runs": list(runs.values()),
                          "git_commit": commit, "git_dirty": dirty})
        return 0

    def ensure_world(self, run):
        truth = os.path.join(self.worlds, f"{run['world']}.truth.json")
        if os.path.exists(truth):
            return True
        os.makedirs(self.worlds, exist_ok=True)
        rel = os.path.relpath(self.worlds, ROOT)
        res = dev("python3", "/ws/src/resq_simulation/worlds/random_world.py", *run["gen"], "--out", f"/ws/{rel}")
        if res.returncode != 0 or not os.path.exists(truth):
            detail = res.stderr.strip()[-400:]
            print(f"world generation failed for {run['world']}: {detail}", file=sys.stderr)
            write_json(self.path("results", f"{run['run_id']}.failure.json"),
                       {"status": "world_generation_failed", "detail": detail})
            return False
        return True

    def write_overlay(self, run):
        text = open(os.path.join(self.worlds, f"{run['world']}.mission.yaml")).read()
        if run["variant"] == "ml_off":
            text = text.rstrip("\n") + "\n" + ML_OFF
        path = os.path.join(self.worlds, f"{run['run_id']}.overlay.yaml")
        with open(path, "w") as fh:
            fh.write(text)
        return path

    def set_aside(self, run_dir):
        k = 1
        while os.path.exists(f"{run_dir}.interrupted{k}"):
            k += 1
        os.rename(run_dir, f"{run_dir}.interrupted{k}")
        return f"{os.path.basename(run_dir)}.interrupted{k}"

    def execute(self, run):
        """Run one mission in its own container. Returns (outcome, wall seconds, interruptions) or raises."""
        rid = run["run_id"]
        run_dir = os.path.join(ROOT, "runs", rid)
        interruptions = []
        if os.path.exists(run_dir):
            interruptions.append(self.set_aside(run_dir))
        overlay = self.write_overlay(run)
        cont = lambda p: "/ws/" + os.path.relpath(p, ROOT)   # noqa: E731
        cmd = ["docker", "run", "-d", "--name", self.container, "--label", f"resq.eval={rid}",
               "-v", f"{ROOT}/.cache/gz:/root/.gz", "-v", f"{ROOT}:/ws", "-w", "/ws", IMAGE,
               "bash", "/ws/scripts/eval/container_entry.sh", rid,
               cont(os.path.join(self.worlds, f"{run['world']}.sdf")), cont(overlay)]
        if self.args.block_at is not None:
            cmd += [str(self.args.block_at), cont(os.path.join(self.worlds, f"{run['world']}.truth.json"))]
        os.makedirs(os.path.join(ROOT, ".cache", "gz"), exist_ok=True)
        started = time.monotonic()
        outcome = None
        created, refusal = False, "interrupted before docker run"
        try:
            res = sh(cmd)
            created, refusal = res.returncode == 0, res.stderr.strip()
            if res.returncode != 0:
                print(f"docker run failed: {res.stderr.strip()}", file=sys.stderr)
                outcome = "infrastructure_failure"      # the container never started: not a robot crash
            summary = os.path.join(run_dir, "mission_summary.json")
            while outcome is None:
                if os.path.exists(summary):
                    time.sleep(8)
                    outcome = "completed"
                elif sh(["docker", "inspect", "-f", "{{.State.Running}}", self.container]).stdout.strip() != "true":
                    outcome = "crashed"
                elif time.monotonic() - started > self.args.wall_limit:
                    outcome = "timeout"
                else:
                    time.sleep(5)
        finally:
            os.makedirs(run_dir, exist_ok=True)
            if created:      # only a container this runner started; a refused `docker run` leaves nothing of ours
                sh(["docker", "stop", "-t", "20", self.container])
                logs = sh(["docker", "logs", self.container])
                with open(os.path.join(run_dir, "mission.log"), "w") as fh:
                    fh.write(logs.stdout + logs.stderr)
                sh(["docker", "rm", self.container])
            else:
                with open(os.path.join(run_dir, "mission.log"), "w") as fh:
                    fh.write(f"no container was started: {refusal}\n")
        return outcome, round(time.monotonic() - started, 1), interruptions

    def score(self, run):
        rid = run["run_id"]
        run_dir = os.path.join(ROOT, "runs", rid)
        os.makedirs(run_dir, exist_ok=True)
        truth_src = os.path.join(self.worlds, f"{run['world']}.truth.json")
        shutil.copyfile(truth_src, os.path.join(run_dir, "truth.json"))   # only now, after the mission has ended
        rel = os.path.relpath(self.dir, ROOT)
        res = dev("python3", "/ws/scripts/eval/score.py", "run", "--run", f"/ws/runs/{rid}",
                  "--truth", f"/ws/runs/{rid}/truth.json", "--outcome", f"/ws/{rel}/results/{rid}.outcome.json",
                  "--out", f"/ws/{rel}/results/{rid}.result.json")
        if res.returncode != 0:
            print(f"scoring {rid} failed: {res.stderr.strip()[-400:]}", file=sys.stderr)
        return res.returncode == 0

    def report(self):
        rel = os.path.relpath(self.dir, ROOT)
        res = dev("python3", "/ws/scripts/eval/score.py", "report", "--batch-dir", f"/ws/{rel}")
        if res.returncode != 0:
            print(f"report failed (exit {res.returncode}): {(res.stderr or res.stdout).strip()[-400:]}", file=sys.stderr)
        return res.returncode

    # -- main

    def run(self):
        a = self.args
        if a.dry_run:
            for r in self.plan():
                print(f"{r['run_id']}: world {r['world']}, variant {r['variant']}")
            return 0
        if a.report_only:
            return self.report()
        code = self.check_models() or self.check_containers() or self.write_batch_json()
        if code:
            return code
        plan = self.plan()
        todo = [r for r in plan if self.pending(r)]
        if not todo:
            print("nothing to run: every run has a result")
            return self.report()
        build = sh([os.path.join(ROOT, "scripts", "build.sh")])
        if build.returncode != 0:
            print("scripts/build.sh failed:\n" + build.stderr[-800:], file=sys.stderr)
            return 1
        commit, dirty = git_state()
        dhash = diff_hash()
        failed = False
        for run in todo:
            if not self.ensure_world(run):
                failed = True
                continue
            rid = run["run_id"]
            outcome_path = self.path("results", f"{rid}.outcome.json")
            if read_json(outcome_path) is None:
                print(f"== {rid}", flush=True)
                try:
                    outcome, wall, interruptions = self.execute(run)
                except KeyboardInterrupt:
                    print(f"interrupted during {rid}; no outcome written, the run will be repeated", file=sys.stderr)
                    return 130
                block = read_json(os.path.join(ROOT, "runs", rid, "blockage.json"))
                write_json(outcome_path, {
                    "run_id": rid, "batch": self.name, "world": run["world"], "seed": run["seed"],
                    "variant": run["variant"], "lighting": a.lighting, "outcome": outcome, "wall_sec": wall,
                    "commit": commit, "dirty": dirty, "diff_sha": dhash, "block_at": a.block_at,
                    "blockage": block, "interruptions": interruptions})
                print(f"   {outcome} after {wall} s", flush=True)
                if outcome == "infrastructure_failure":
                    failed = True
            if not self.score(run):
                failed = True
        code = self.report()
        if failed:
            print("some runs could not be generated or scored; see results/*.failure.json and the report",
                  file=sys.stderr)
        return code or (4 if failed else 0)


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--batch", required=True, help="batch name (letters, digits, - and _)")
    ap.add_argument("--seeds", default="", help="e.g. 1,2,5-8")
    ap.add_argument("--baseline", action="store_true", help="also run the fixed resq_disaster_eval world")
    ap.add_argument("--variants", default="ml_on", help="ml_on, ml_off or both, comma separated")
    ap.add_argument("--lighting", choices=("day", "dim", "dusk"))
    ap.add_argument("--block-at", type=float, dest="block_at", help="sim seconds at which a box appears")
    ap.add_argument("--wall-limit", type=float, default=2700.0, dest="wall_limit")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--report-only", action="store_true")
    return ap


def main(argv=None):
    ap = build_parser()
    args = ap.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.batch):
        ap.error("batch name must be letters, digits, - or _")
    args.seeds = parse_seeds(args.seeds)
    args.variants = [v for v in args.variants.split(",") if v]
    if not args.variants or any(v not in VARIANTS for v in args.variants):
        ap.error(f"variants must be from {VARIANTS}")
    if not args.seeds and not args.baseline and not args.report_only:
        ap.error("give --seeds and/or --baseline")
    return Batch(args).run()


if __name__ == "__main__":
    sys.exit(main())
