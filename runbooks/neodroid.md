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

`artoo.toml` must serve the same policy stream and port as the A/B setup:

```toml
[server]
host = "0.0.0.0"
port = 9090
rate_hz = 15.0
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
uv pip install --find-links vendor neodroid-threepio
uv pip install --python .venv/bin/python "typing-extensions>=4.4"

python -c "import threepio; print(threepio.__version__)"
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

`run.json` records the horizon, prompt, client/package versions, and the
`threepio` manifest. `steps.csv` has the same columns as the official run, so
the two traces can be compared directly.

## Hover diagnostic: replay actions on the other stack

If an official DROID rollout hovers or wiggles around an object, take its
`steps.csv` and replay the logged actions on neodroid. This removes the policy
from the loop: same start pose, same action sequence, different controller.

```bash
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.replay \
  --stack neodroid \
  --steps runs/official-.../steps.csv \
  --out runs \
  --robot-host 10.42.0.1 --robot-port 9090
```

The replay writes `runs/replay-neodroid-.../replay_steps.csv` and
`replay.json`. It calls `reset()` once, then steps the logged actions exactly
(no policy, no re-binarization, no clipping). If the realized `joint_*` and
`gripper_position` columns match the source trace, the controller is faithful
and the hover is policy/chunking; if they diverge, the station or controller is
implicated.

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
