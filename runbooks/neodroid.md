# neodroid stack runbook

Run π0.5-DROID through **`artoo` on `bb8`** and **`threepio` plus openpi on
`chopper`**. Same prompt, scene, cameras, horizon, and postprocessing as the
official runbook.

Topology: `artoo` on `bb8` owns the arm, Robotiq, and both ZEDs and streams
320×180 RGB over the v1.0 WebSocket contract. The m3_policy runner and the
openpi server both live on `chopper`. No policy code or package is installed on
`bb8`.

Prerequisites: arm in Desk FCI mode, Robotiq powered, both ZEDs connected,
`bb8` has `~/neodroid/.venv` with `artoo`, and `chopper` has a `uv` environment
for this repo. `bb8` is `10.42.0.1`; `chopper` is `10.42.0.2`.

Only one process may own the arm. **Stop the official DROID stack first.**

---

## 1. Stop the official stack and start `artoo` on `bb8`

Terminal 1 (on `chopper`):

```bash
ssh bb8 'docker rm -f droid-nuc 2>/dev/null || true'
```

Terminal 2 (on `bb8`), start the station:

```bash
cd /home/andy/neodroid
.venv/bin/artoo --config artoo.toml
```

`artoo.toml` must serve the same policy stream and port as the A/B setup.
For the next-session runs the session cadence must be client-paced (opt-in);
the default `"clock"` keeps the old fixed grid for other clients:

```toml
[server]
host = "0.0.0.0"
port = 9090
rate_hz = 15.0
cadence = "client"        # opt-in: client owns the period; default "clock"
action_timeout_s = 10.0

[robot]
backend = "franky"
ip = "172.16.0.2"
reset_on_start = true
reset_relative_dynamics = 0.1
payload_mass_kg = 1.1
payload_com_m = [0.0, 0.0, 0.057]

[gripper]
backend = "robotiq"
device_id = 9
com_port = "/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAAL8UB3-if00-port0"
speed = 150
force = 100

[cameras]
"observation/wrist_image_left" = { backend = "zed", serial = 14452055, width = 320, height = 180 }
"observation/exterior_image_1_left" = { backend = "zed", serial = 23474280, width = 320, height = 180 }
```

In `cadence = "client"` the station applies the action on arrival and returns
the observation immediately: it does not sleep to a grid and does not count
`late_action`. The m3_policy runner and the replay own the period. This is the
mode the next-session policy runs and replays use, because the synchronous
`"clock"` grid clamps the 27.7 ms source holds that a source-paced replay must
reproduce. The addition is additive; the API version stays 1.0.

Wait for `artoo: listening on ws://0.0.0.0:9090 at 15 Hz`. Since M4 the station
listens **before** it touches the hardware and warms in the background; it no
longer exits when the arm/ZED/gripper is missing. The defaults are
`warm_on_boot = true`, `idle_grace_s = 300`, and
`connect_timeout_s = 60`; add an optional `[lifecycle]` table only to override
them.

From `chopper`, check reachability (the preflight in step 4 also waits for the
lifecycle to be warm):

```bash
nc -z 10.42.0.1 9090 && echo artoo-ok
```

If a client gets `hardware_fault`, read `spec_response.data.lifecycle.last_error`
(or the `artoo` stderr), fix the bench, and retry with a new client. The station
does not need a restart for a hardware fault.

## 2. Start the openpi policy server on `chopper`

Terminal 3 (on `chopper`):

```bash
cd /home/andy/openpi
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid
```

Wait for port 8000. Leave it running; it is the same server the official
runbook uses.

## 3. Build and install `threepio` into the m3_policy environment

`neodroid-threepio` is not on PyPI. Build the two wheels on `bb8` and copy them
to `chopper`:

```bash
cd /home/andy/m3_policy
uv sync --group dev

ssh bb8 'cd ~/neodroid && uv build --all-packages --out-dir dist'

mkdir -p vendor
scp 'bb8:~/neodroid/dist/neodroid_protocol-*.whl' vendor/
scp 'bb8:~/neodroid/dist/neodroid_threepio-*.whl' vendor/
uv pip install --reinstall --find-links vendor neodroid-threepio
uv pip install --python .venv/bin/python "typing-extensions>=4.4"

.venv/bin/python -c "import threepio; print(threepio.__version__)"
```

The two wheels are local build artifacts; `vendor/` is gitignored. After this
step use `.venv/bin/python`, not `uv run`: `uv run` would re-sync the project
environment and remove the manually installed `neodroid-threepio`.

## 4. Preflight (read-only, no motion)

```bash
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.preflight \
  --stack neodroid \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --robot-host 10.42.0.1 --robot-port 9090 \
  --ready-timeout 30
```

Expected output:

```text
ok   openpi: 127.0.0.1:8000 metadata keys=...
ok   artoo: 10.42.0.1:9090 ready state=ready rate=15 Hz
versions: {...}
PREFLIGHT OK
```

The preflight handshakes with `threepio` and polls the additive
`spec.lifecycle` block; it does **not** reset or move the arm. The first
`reset()` in the rollout uses `threepio`'s 30 s readiness timeout. Old clients
that still use the 5 s socket timeout can fail on a cold station; use the
current `threepio` for cold starts.

### Station gate (client cadence and ground-truth target)

Before any rollout, check that the station is in client-paced mode (T6) and
declares the ground-truth target (T3). This is a read-only handshake and does
not move the arm:

```bash
cd /home/andy/m3_policy
.venv/bin/python - <<'PY'
from threepio import Robot

with Robot(host="10.42.0.1", port=9090) as robot:
    robot.wait_ready(timeout_s=30)
    spec = robot.spec()
    names = sorted(robot.manifest.observations)
assert spec.get("cadence") == "client", spec
assert "observation/joint_target" in names, names
print("station gate ok: cadence=client, joint_target declared")
PY
```

Expected: `station gate ok: cadence=client, joint_target declared`. If
`cadence` is missing or `"clock"`, the station code or `artoo.toml` is wrong:
stop, do not run the source-paced replays against the clock grid.

## What the loop records (fixed openpi loop)

The runner implements openpi's DROID iteration for both stacks: observe at the
start of the cycle, infer, apply, then sleep only the unused part of the 1/15 s
period. In client-paced mode the station returns immediately and the runner
owns the period; in the default clock mode `threepio.Robot.step` blocks to the
station's next grid boundary and the runner's remaining sleep is zero.

`steps.csv` keeps the old columns and appends `t_apply_s`, `hold_prev_ms`,
`joint_velocity_0..6`, `joint_target_0..6` after `warnings`:

- `t_wall_s` — cycle start (observation time);
- `t_apply_s` — command send time, same origin;
- `hold_prev_ms` — `t_apply_s[i] - t_apply_s[i-1]`, the measured hold of the
  previous command, `-1` on the first row;
- `step_ms` — the `threepio.Robot.step` call duration. In client mode this is
  the station round trip (RTT, ~ms) because the runner/replay owns the period;
  in clock mode it includes the station's block to its 15 Hz grid (~66 ms);
- `joint_target_*` — the station's ground truth `observation/joint_target`
  after the station change, otherwise the reconstructed
  `q + 0.2 * v / max(max|v|, 1)`; `run.json.robot.joint_target` says
  `measured` or `reconstructed`. The last row is always reconstructed.

The corrected cadence facts, from the 7 old neodroid policy runs (400 steps
each, clock mode) [R: `investigation/analysis/next-session-analysis.md` §1, §2]:
the median `t_wall_s` interval is 65.8–66.5 ms. At an `inferred=1` row the
interval is **85.2 ms** (7-run medians 84.3–86.1; this corrects the earlier
diagnosis figure) and the next is **52.4 ms** (51.7–53.6). The inference
command's own send-to-send hold is **24.9 ms**, the preceding hold **126.5 ms**, the next
**52.7 ms**, and normal holds 62–70 ms. The 8-command chunk is **533.4 ms**
versus openpi's expected ~550 ms: the fixed grid is ~3 % fast. The cycle is
**not** truncated to a few milliseconds, but the inference action itself is
held only ~25 ms: that is why the next-session replays need client-paced mode
to reproduce a 27.7 ms source hold.

`run.json` records `robot.joint_target` as `measured` only when `artoo` was
started from the merged station branch. If it says `reconstructed`, `artoo` is
still running old code: restart it.

## 5. Rollout

```bash
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.neodroid \
  --prompt "put the block in the bowl" \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --robot-host 10.42.0.1 --robot-port 9090 \
  --max-steps 600 \
  --open-loop-horizon 8 \
  --out runs
```

Expected output:

```text
neodroid: 600 steps in ... s
wrote runs/neodroid-.../run.json
wrote runs/neodroid-.../steps.csv
```

Inspect:

```bash
ls runs/neodroid-*/
cat runs/neodroid-*/result.json
head -3 runs/neodroid-*/steps.csv
```

`run.json` records the horizon, prompt, client/package versions, the
`threepio` manifest, and `robot.joint_target` (`measured` on this stack after
the station change, else `reconstructed`). `steps.csv` has the same columns as
the official run, including the timing columns above, so the two traces can be
compared directly.

In client-paced mode the expected cadence is the runner pattern: `hold_prev_ms`
median 66.7 ± 2 ms, normal rows 62–70 ms, an inference cycle of ~85 ms (about
127 ms on the hold ending at an `inferred=1` row, then ~22 ms). This is not
the old clock-mode 85 → 52 pair. `late_action` is not counted in client mode;
if it appears, the station is not client-paced (see the station gate in §4).
`step_ms` is the station round trip (RTT, ~ms), not the old ~66 ms grid block.

## Replay diagnostic (pace-controlled)

If an official DROID rollout hovers or wiggles around an object, take its
`steps.csv` and replay the logged actions on neodroid. This removes the policy
from the loop: same reset pose, same action stream, different controller. It
is a plant diagnostic only: the replay is open loop, so DROID's relative
action law (`q_d = q_measured + 0.2 * v / max(1, max|v|)`) integrates any
per-tick plant difference. It does not measure the closed-loop policy hover.

The replay is paced. Two flags remove the two old confounds:

- `--pace source` holds each action for the recording's own command interval,
  reconstructed from `t_wall_s + policy_infer_ms` (new recordings also carry
  `t_apply_s`); `--pace fixed --hold-ms 66.667` holds every action for the
  openpi period and is a nominal control, not a like-for-like replay.
- `--track-target` builds the absolute target
  `q_d_ref = q_ref + 0.2 * v_ref / max(1, max|v_ref|)` from each source row and
  sends `clip((q_d_ref - q_observed) / 0.2, -1, 1)`. It tests the controller
  law without the relative-action integrator and should track to ~mrad (M2b:
  0.0023 rad RMS [R]).

On `chopper` (with the station in client-paced mode, §4 gate):

```bash
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.replay \
  --stack neodroid \
  --steps runs/official-.../steps.csv \
  --out runs \
  --robot-host 10.42.0.1 --robot-port 9090 \
  --pace source \
  --track-target
```

The replay writes `runs/replay-neodroid-.../replay_steps.csv` and
`replay.json`. `replay.json` records `pace`, `hold_ms`, `track_target`, and
the source-hold min/median/max; check that `pace` is `source` (not the fixed
fallback) before reading the comparison.

Source holds: the old A0 recordings cluster at **27.7 / 88.9 / 148.7 ms**;
the new A1 runs at about 27 / 66.7 / 126.7 ms. The replay clips source holds
to [1, 500] ms, so the 905 ms camera-bridge stall in
`official-20261208T234958Z` becomes a 500 ms hold; report that pair separately
[R: `investigation/analysis/next-session-analysis.md` §2]. Client-paced mode is
required to reproduce the 27.7 ms holds: a clock-mode station stretches them to
its grid and the replay is no longer source-paced. In client mode `late_action`
is not counted; if it appears in a replay, the station was not client-paced.

If the realized `joint_*` and `gripper_position` columns match the source
trace, the controller is faithful at that rate; if they diverge, the plant or
the state path is implicated. The replay is a plant diagnostic, not a measure
of the closed-loop policy hover; the old relative-action replay is expected to
diverge by multi-cm even with perfect pacing.

## 6. Teardown

```bash
# Ctrl-C the artoo terminal on bb8 and the openpi server on chopper.
```

Do not leave `artoo` running when starting the official DROID stack: only one
process may own the arm.

## Failure modes

| symptom | cause | fix |
|---|---|---|
| `openpi: ... metadata failed` | server not up / wrong port | check terminal 3; `ss -ltnp \| grep 8000` |
| `artoo: ... unreachable` | station not running, wrong port, or startup failed | read the `artoo` stderr; `nc -z 10.42.0.1 9090` |
| `ModuleNotFoundError: threepio` | wheels not installed or wrong venv | rerun the `uv pip install --find-links vendor ...` step; `.venv/bin/python -c "import threepio"` |
| `Disconnected: cannot connect` | wrong host/port, or a previous client still owns the session | verify `artoo.toml` port 9090; close stale clients |
| `SessionBusy` | another client owns the station | close the old client; only one session is supported |
| `ActionTimeout` | policy inference exceeded `action_timeout_s` | keep `action_timeout_s = 10.0` while inference is cold |
| `KeyError: observation/...` | station manifest camera keys differ | check the `[cameras]` keys in `artoo.toml`; both must be the DROID policy keys |
| image shape error | station configured for another resolution | set `width = 320`, `height = 180` for both cameras |
| `uv run` cannot import `artoo` | ran station through `uv run` and lost manually installed franky | use `.venv/bin/artoo` |
| official stack still holds the arm | `droid-nuc` not removed | `docker ps -a`; `docker rm -f droid-nuc` on bb8 |
| `joint_target_*` all `nan` or `run.json.robot.joint_target = reconstructed` | T3 not on `bb8`, or the wheel was not rebuilt | merge T3; rebuild the wheels; restart `artoo`; a running process keeps the old code |
| station gate fails: `spec["cadence"]` missing or `"clock"` | T6 not merged, or `artoo.toml` lacks `cadence = "client"` | fix the merge/config and restart `artoo`; do not run source-paced replays in clock mode |
| `late_action` appears in a client-mode run or replay | the station is not client-paced (client mode does not count it) | restart `artoo` with `cadence = "client"`; redo the §4 gate |
| source-paced replay cannot reach the 27.7 ms holds (hold clusters stretched) | the station is in clock mode and clamps short holds to its grid | switch to client-paced mode; a clock-mode replay is not source-paced |
| unknown option `--pace`, `--hold-ms`, or `--track-target` | T2 is not on this checkout | stop; check `git rev-parse` and `replay --help`; do not run the old fixed 15 Hz replay as a like-for-like comparison |
