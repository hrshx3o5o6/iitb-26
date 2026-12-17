# Live demo runbook (Mac)

## Every time you present

```bash
cd /Users/harsha/Documents/iitb-26
scripts/demo_live.sh demo_live
```

Wait for `Live bridge ready on ws://127.0.0.1:9090` (about 10–30 s).
The script starts the viewer, starts the mission, opens the two Terminal windows and opens the viewer.

Then in the viewer (http://127.0.0.1:5173/):
1. Open the **Live** tab.
2. Press **Connect** (`ws://127.0.0.1:9090`).

The mission takes about 4 minutes. Start it 5 minutes before you need it.

## Restart only the live bridge

The bridge lives inside the mission container. To restart it, run the script again. It clears the old container first:

```bash
scripts/demo_live.sh demo_live
```

## Stop everything

```bash
docker rm -f resq_demo
pkill -f "vite"          # viewer, optional
```

## Fallback if the live run fails

Open http://127.0.0.1:5173/#demo_live and use the saved replay.

## Checks before going on stage

| Check | Command | Expected |
|---|---|---|
| Docker up | `docker info` | no error |
| Viewer up | `curl -s -o /dev/null -w "%{http_code}" http://127.0.0.1:5173/` | `200` |
| Bridge up | `nc -z 127.0.0.1 9090 && echo OPEN` | `OPEN` |
| Mission state | `docker exec resq_demo bash -lc 'source /ws/install/setup.bash; ros2 topic echo --once /resq/mission_state'` | a state name |

## Common errors

- **"no connection to ws://127.0.0.1:9090"**: the mission is not running. Run `scripts/demo_live.sh` again.
- **"image resq:jazzy missing"**: run `scripts/setup_environment.sh` (about 6 minutes).
- **Mission exits early**: check `runs/<id>.console.log` for `ERROR`.

## SparkX-style simulator, live console (no Docker)

Runs entirely in Python on the Mac. Use a terminal at least 150 columns wide.

```bash
cd /Users/harsha/Documents/iitb-26/sparkx_mac_demo
./.venv/bin/python live_console.py --seed 1001 --size small --difficulty normal --lighting smoky --speed 8
```

- `--size small|medium|large`, `--difficulty easy|normal|hard`, `--lighting day|afternoon|dusk|smoky`
- `--speed 8` plays about 8 simulated seconds per real second (a small world takes about 2 minutes).
- Press Ctrl-C to stop. Artefacts for the run are in `runs/`.

Checks before going on stage:

| Check | Command | Expected |
|---|---|---|
| Python env | `./.venv/bin/python -c "import rich, cv2, numpy"` | no error |
| Tests | `./.venv/bin/python -m pytest -q tests` | `24 passed` |
