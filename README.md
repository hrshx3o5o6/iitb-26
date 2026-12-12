# RESQ — Autonomous Disaster-Response Robot (ROS 2 / Gazebo)

**Status: scaffold only — no implementation yet.**

This repository is scaffolded directly from the full engineering
implementation spec at
[`docs/RESQ_End_to_End_Agent_Implementation_Spec.md`](docs/RESQ_End_to_End_Agent_Implementation_Spec.md).
**Read that file first and in full before writing any code** — it is
the authoritative source of truth for architecture, interfaces,
acceptance criteria, the 3-day build plan, and the non-negotiable
engineering rules (no fake autonomy/perception/rescue, inspect-before-
changing, etc.).

## What exists right now

- The full `src/` package layout from spec Section 12, with empty
  subdirectories matching each ROS package's expected structure.
- Placeholder `package.xml` / `setup.py` / `CMakeLists.txt` for every
  package (ament_cmake for `resq_interfaces`, `resq_robot_description`,
  `resq_simulation`, `resq_bringup`; ament_python for the rest) —
  enough for `colcon build` to discover them, but **no nodes, no logic,
  no URDF, no world file, no launch files yet.**
- `docs/` stubs for the files the spec requires
  (`environment_report.md`, `architecture.md`, `interfaces.md`,
  `assumptions_and_limitations.md`, `acceptance_matrix.md`,
  `demo_script.md`, `troubleshooting.md`) — each just a heading and a
  pointer back to the relevant spec section, to be filled in as work
  progresses.
- `scripts/` stubs (`setup_environment.sh`, `build.sh`,
  `launch_demo.sh`, `run_unit_tests.sh`, `collect_demo_evidence.sh`) —
  each currently just an `exit 1` placeholder with a TODO, so a stale
  no-op script is never silently treated as "done."
- `runs/` (gitignored contents, directory kept via `.gitkeep`) for
  per-mission output (maps, semantic memory JSON, logs).

## What does NOT exist yet (next steps for whoever picks this up)

Everything else. In the spec's own words (Section 0.1, rule 1):
**"Inspect before changing."** The very first real step is environment
discovery (Section 3.1 / Milestone 1 in Section 14) — do not assume a
ROS distro, Gazebo version, or host OS; run the discovery commands in
Section 3.1 and write real findings into `docs/environment_report.md`
before installing anything.

Follow the 3-day plan in spec Section 14 in order. The strict priority
list in Section 19 is the tie-breaker if time runs short.

## Repository layout

See spec Section 12 for the full annotated tree and the rationale for
each package boundary. The layout below is what's physically present on
disk right now — all directories exist, all are currently empty except
for the placeholder build files listed above.
