# M3 policy runner — π0.5-DROID on the `neodroid` station

Closed-loop policy runner and evaluation harness for the neodroid Franka Panda
station. One `openpi` `serve_policy.py` (checkpoint `pi05_droid`) serves both
this runner and the official DROID stack; this project is the **neodroid-side**
client. It runs episodes from the same scene, prompt, and camera streams as the
official DROID runner, logs objective evidence, and produces optional review
video for the qualitative 20-trial M3 gate.

## Why this lives outside the shipped workspace

`neodroid-threepio` is deliberately an ultra-light control client: numpy plus a
WebSocket. The M3 policy runner pulls in the openpi client and is a validation
tool, not a shipped package. Keeping it in this scratch repo means:

- the shipped client never grows a torch/openpi dependency;
- this runner can be rewritten or thrown away after M3 without touching the
  station or the client;
- the station (`artoo`) and openpi are consumed unchanged.

`neodroid-threepio` is a path dependency in `pyproject.toml`; this repo does not
edit the neodroid workspace or openpi.

## Prerequisites

- Python 3.12 and [`uv`](https://docs.astral.sh/uv/) on the inference/control
  machine (this repo pins 3.12 in `.python-version`).
- Checked-out `openpi` repository with the `openpi-client` package
  (`<openpi>/packages/openpi-client`). The client is **not** a dependency of
  this project; install it into this venv by hand:

  ```bash
  uv sync
  uv pip install --python .venv/bin/python -e /path/to/openpi/packages/openpi-client
  uv run python -c "import openpi_client; print(openpi_client.__file__)"
  ```

  For this scratch checkout the openpi root is
  `/Users/andywang/Projects/flow-workspace/openpi`, so the install command is
  `uv pip install --python .venv/bin/python -e /Users/andywang/Projects/flow-workspace/openpi/packages/openpi-client`.

  Two verified caveats: `uv sync` prunes packages it does not own, so it
  **removes** the manually installed `openpi-client`; always install the client
  *after* the last `uv sync`, and reinstall it if you sync again. The client
  declares `numpy<2.0.0`, so its install downgrades numpy to `1.26.4` in this
  venv (this project allows `>=1.24`; the 74-test suite was re-run green on
  numpy 1.26.4). Do not `uv sync` after the client install unless you intend to
  reinstall the client.
- Network reachability from the runner to the station (`--robot-host` /
  `--robot-port`) and to the GPU policy server (`--policy-host` /
  `--policy-port`).
- The station running `artoo` with the real Robotiq gripper (W1) and the two ZED
  streams configured as `observation/wrist_image_left` and
  `observation/exterior_image_1_left` (320x180 RGB8 in the current config).
  For policy runs set `[server] action_timeout_s = 10.0` (instead of the M1
  default 2.0): the first, cold openpi inference can otherwise close the
  station session before the first action arrives.
- The DROID pose set, workspace clear, e-stop in reach, one human at the arm.

## Start the policy server (GPU inference machine)

From the openpi checkout:

```bash
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid
```

The equivalent default is `uv run scripts/serve_policy.py --env=DROID`; both
serve on port `8000` by default (`--port` to override). Keep this one process
running for both the neodroid and the official DROID runs — M3 requires the same
server, checkpoint, and day. If you already have a shell with `serve_policy.py`,
use that and point `--policy-host`/`--policy-port` at it.

Verify from the control machine before running the arm:

```bash
uv run python -c "from openpi_client import websocket_client_policy as w; \
c = w.WebsocketClientPolicy('<gpu-host>', 8000); print(c.get_server_metadata())"
```

## Run the neodroid trials

On the inference/control machine, from this repo:

```bash
uv run python -m m3_policy \
  --prompt "put the cube in the bowl" \
  --trials 10 \
  --robot-host 127.0.0.1 --robot-port 50051 \
  --policy-host <gpu-host> --policy-port 8000 \
  --max-steps 600 --open-loop-horizon 8 \
  --out runs/neodroid --video-dir videos/neodroid
```

Add `--yes` only after you have accepted the safety confirmation once; without
it the CLI prints the station/arm warning and requires the literal answer
`yes`. The runner will:

1. connect once to the station and the policy server;
2. for each trial, call `Robot.reset()`, execute up to `--max-steps` station
   steps at the station's own 15 Hz cadence (no added sleep), refreshing the
   policy chunk every `--open-loop-horizon` actions with a background prefetch;
3. execute the DROID action semantics: binarize the gripper `> 0.5`, clip the
   whole 8-vector to `[-1, 1]`, then `robot.step(action)`;
4. after each episode, ask the human `y`/`n` and, on `n`, a failure reason;
5. before trials 2..N, pause so the human can reset the task object to the same
   scene;
6. write each episode to `<out>/episodes.jsonl` incrementally and the aggregate
   to `<out>/summary.json`.

`--fake-policy` replaces the openpi client with deterministic zero chunks. It
still needs a reachable station (or a fake robot via the test seam); it is for
exercising the loop and wiring, not for evaluation. The test suite is the
offline path:

```bash
uv run python -m unittest discover -s tests -t .
```

Ctrl+C during an episode aborts that trial, records it as aborted, stops the
session, and still writes the summary. Ctrl+C while answering a prompt stops the
session without inventing a trial.

## The 20-trial protocol (M3)

Record the task card before any arm time: fixed start scene (jig or marked
pose), one language prompt, one binary success criterion, one checkpoint, the
same two camera streams and the same resize/color convention on both stacks.

1. **Alternate stacks**: neodroid trial, official DROID trial, neodroid, …
   for 10 trials each (20 total). Same scene reset, prompt, checkpoint,
   inference host, and day. Only one process may own the arm at a time, so do
   not run both runners concurrently.
2. **Per trial**, immediately after the episode, the operator records
   success `y`/`n` and a failure reason from the fixed taxonomy: grasp failure,
   approach failure, policy stall, controller abort, camera/observation
   problem. The runner asks for exactly these two values.
3. **Same success criterion on both stacks**; do not renegotiate it after
   seeing results.
4. **Optional video**: `--video-dir` saves combined exterior+wrist JPEG frames
   at ~10 Hz, one directory per trial, with no stack label in the path shown to
   the reviewer. Shuffle the clips and have the reviewer score them without
   knowing the stack; use the live labels only for the operator's immediate
   safety/failure reason.
5. **The pre-written "close enough" rule** (approved in the M3 scope doc):
   success counts differ by at most 2, failures are the same kind
   (grasp/approach/policy stall), no new reflex/abort/e-stop events, and
   cadence/latency are comparable. If the read is ambiguous (e.g. 6/10 vs
   9/10), run 10 more rather than deciding on vibes.
6. **Decision memo**: go/no-go for M4, naming caveats (two-camera checkpoint,
   gripper model, payload, inference hardware). Ten trials are a qualitative
   gate, not statistical parity.

The official DROID side is the openpi `examples/droid/main.py` runner with the
same two ZED streams and the same prompt; it writes its own CSV/MP4 results.
Either transcribe its per-trial rows into the same JSONL schema or summarize
the two logs side by side.

## Log format and summarizing

`<out>/episodes.jsonl` — one JSON object per trial:

| field | meaning |
|---|---|
| `trial` | 1-based trial index within this run |
| `timestamp` | local ISO-8601 time the record was written |
| `stack` | always `"neodroid"` for this runner |
| `prompt` | the language instruction sent to the policy |
| `success` | human label (`y` → true) |
| `failure_reason` | human reason, or the abort reason for aborted trials |
| `steps` | station steps executed |
| `duration_s` | wall time for the episode |
| `station_rate_hz` | `achieved_rate_hz` from the station's `spec` (null if unavailable) |
| `policy_latency_p50_ms` / `p95_ms` | inference latency per chunk within the episode |
| `warnings` | station warning code → count (e.g. `{"late_action": 3}`) |
| `aborted` / `abort_reason` | expected-failure value; `aborted` trials still count in the log |
| `video_path` | trial video directory, if `--video-dir` was used |

`<out>/summary.json` — `stack`, `trials`, `successes`, `success_rate`,
`aborted`, `mean_steps`, `mean_duration_s`, `mean_station_rate_hz`,
`policy_latency_p50_ms`, `policy_latency_p95_ms`, `warnings`,
`failure_reasons`, plus `prompt` and `generated_at`.

Quick checks:

```bash
jq -s 'map({trial, success, failure_reason, steps, aborted, warnings})' runs/neodroid/episodes.jsonl
jq . runs/neodroid/summary.json
```

Both output paths are git-ignored (`runs/`, `videos/`); keep the evidence on
the machine that ran the trials and attach it to the M3 decision memo.

## Tests and layout

| file | contents |
|---|---|
| `src/m3_policy/observation.py` | `build_policy_request`: `threepio.droid.to_openpi` + Pillow resize-with-pad to 224, RGB, no channel flip |
| `src/m3_policy/actions.py` | pure `postprocess_action`: shape/finite validation, gripper `> 0.5` binarization, clip to `[-1, 1]` |
| `src/m3_policy/policy.py` | `PolicyPort` protocol, lazy openpi `OpenpiPolicy`, deterministic `FakePolicy` |
| `src/m3_policy/runner.py` | `run_episode`: reset, chunked act/step, timings, warnings, abort values |
| `src/m3_policy/records.py` | frozen `EpisodeRecord`, percentiles, summary (pure) |
| `src/m3_policy/video.py` | 10 Hz combined JPEG frames and a robot decorator |
| `src/m3_policy/report.py` | console formatting for a trial and the summary |
| `src/m3_policy/cli.py` | the composition root: args, confirmation, real robot/policy, files |
| `tests/` | stdlib `unittest` fakes; no hardware, no network, no openpi server |

The suite also enforces the architecture budgets: files ≤300 lines, public
functions ≤30 lines and ≤4 parameters, openpi imported lazily and only by the
policy adapter, and the station client constructed only in the composition root.

Proving command from this repo:

```bash
UV_CACHE_DIR=/Users/andywang/Projects/control-workspace/.uv-cache uv sync
UV_CACHE_DIR=/Users/andywang/Projects/control-workspace/.uv-cache uv run python -m unittest discover -s tests -t .
UV_CACHE_DIR=/Users/andywang/Projects/control-workspace/.uv-cache uv run ruff check .
UV_CACHE_DIR=/Users/andywang/Projects/control-workspace/.uv-cache uv run ruff format --check .
UV_CACHE_DIR=/Users/andywang/Projects/control-workspace/.uv-cache uv run mypy src
```

The leading `uv sync` is for a fresh clone and prunes `openpi-client` (see
above), so run the proving command before installing the client, or reinstall
the client afterwards on the inference machine.

## Limitations

- **Ten trials is a qualitative gate, not statistical parity.** The pass rule
  tolerates a difference of 2 successes and asks whether anything regressed;
  report it as such.
- **Camera parity is the comparison.** If the neodroid runner feeds different
  views, crop, or color convention than the official DROID runner, the 20
  trials measure the cameras, not the station. Both runners use the checkpoint's
  two inputs: exterior + wrist, resized to 224x224 with zero padding, RGB.
- **The openpi client is not a `threepio` dependency.** The real run needs the
  manual `uv pip install -e <openpi>/packages/openpi-client`; `--fake-policy`
  and the test suite do not.
- **Latency/failure handling is bounded by the station.** The runner executes
  `--open-loop-horizon` actions per chunk and asks for the next chunk with a
  background prefetch; if inference is slower than the station tolerates, the
  station's action timeout surfaces as an aborted trial rather than stale
  commands. There is no separate client-side inference deadline knob.
- **Video is cheap review material**, ~10 Hz JPEG tiles, not a real recording.
  Randomized/shuffled review is what makes it useful.
- **One checkpoint, one task, one day.** M3 claims "no observed regression on
  this task, enough to move to M4", not DROID parity in general.
