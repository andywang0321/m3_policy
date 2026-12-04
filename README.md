# M3 policy runner — π0.5-DROID on the `neodroid` station

Closed-loop policy runner and evaluation harness for the neodroid Franka Panda
station. One `openpi` `serve_policy.py` (checkpoint `pi05_droid`) serves both
this runner and the official DROID stack; this project is the **neodroid-side**
client. It runs episodes from the same scene, prompt, and camera streams as the
official DROID runner, logs objective evidence, and produces optional review
video. M3 was concluded on 2026-12-04; this repo remains the reproducibility
toolkit for that milestone.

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

## Lab topology (M3)

| machine | address | role |
|---|---|---|
| `bb8` | `10.42.0.1` | arm, Robotiq, ZEDs; runs `artoo` for neodroid trials or the official DROID container; also runs this runner |
| `chopper` | `10.42.0.2` | RTX 5090; runs openpi `serve_policy.py` (`pi05_droid`) on port `8000` |

The machines are on a direct Ethernet link and can `ping` each other. This is
the n-droids topology; it is adequate for M3. M4 can revisit it.

Run this project on **`bb8`**: it is the control-side client and only needs to
talk to the local station (`127.0.0.1:50051`) and the policy server
(`10.42.0.2:8000`). Keep the openpi server on `chopper`; do not run policy
inference on `bb8`.

## Prerequisites

- Python 3.12 and [`uv`](https://docs.astral.sh/uv/) on `bb8` (this repo pins
  3.12 in `.python-version`).
- `neodroid` checked out at `/home/andy/neodroid` on `bb8` and current with the
  M3 gripper/runner work (`git pull`).
- This repo copied to `/home/andy/m3_policy` on `bb8`. It has no remote in this
  session; from the development machine use, for example,
  `rsync -a --exclude .venv --exclude .git m3_policy/ bb8:/home/andy/m3_policy/`
  (or push it to a git remote first). Do not copy the macOS `.venv`.
- The `openpi-client` package available on `bb8`. The easy path is to copy the
  small client package from `chopper`:
  `rsync -a 10.42.0.2:/home/andy/openpi/packages/openpi-client /home/andy/openpi-client`
  (or clone openpi on `bb8` at commit `215abfb`). Then, from
  `/home/andy/m3_policy`:

  ```bash
  uv sync
  uv pip install --python .venv/bin/python -e /home/andy/openpi-client
  .venv/bin/python -c "import openpi_client; print(openpi_client.__file__)"
  ```

  Caveats verified earlier: `uv sync` prunes packages it does not own, so it
  **removes** the manually installed `openpi-client`; always install the client
  *after* the last `uv sync`, and reinstall it if you sync again. The client
  declares `numpy<2.0.0`, so its install downgrades numpy to `1.26.4` in this
  venv (this project allows `>=1.24`; the test suite was re-run green on numpy
  1.26.4).
- The station running on `bb8` with the real Robotiq gripper and the two ZED
  streams configured as `observation/wrist_image_left` and
  `observation/exterior_image_1_left` (320x180 RGB8). Set
  `[server] action_timeout_s = 10.0` (instead of the M1 default 2.0): the first,
  cold openpi inference can otherwise close the session before the first action
  arrives. Run `.venv/bin/python scripts/gripper_check.py --yes --config artoo.toml` in the
  `neodroid` checkout before the policy trials. This reads the same `[gripper]`
  block the station will use; pin the serial path per
  `neodroid/docs/hardware-deploy.md` §2b if desired.
- Network: `ping 10.42.0.2` from `bb8`, and `ss -ltnp | grep 8000` on
  `chopper` after starting the server.
- The DROID pose set, workspace clear, e-stop in reach, one human at the arm.
- A fixed task card: object layout, language prompt, and binary success
  criterion, agreed before the first trial. Do not change it after seeing
  results.

## Start the policy server on `chopper`

On `chopper` (the openpi checkout is `/home/andy/openpi`, commit `215abfb`):

```bash
cd /home/andy/openpi
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid
```

The equivalent default is `uv run scripts/serve_policy.py --env=DROID`; both
bind `0.0.0.0:8000` by default. Keep this one process running for both the
neodroid and the official DROID runs — M3 requires the same server, checkpoint,
and day. Verify on `chopper` with `ss -ltnp | grep 8000`.

## Read-only preflight on `bb8`

Before moving the arm, check both links without commanding motion:

```bash
cd /home/andy/m3_policy
.venv/bin/python scripts/preflight.py
```

It prints a JSON object with the artoo handshake/spec (no reset, no step) and
the policy-server metadata. Both `ok` fields must be `true`. If the policy
times out, check `ping 10.42.0.2`, the chopper firewall, and that
`serve_policy.py` is listening on `0.0.0.0:8000`.

## Run the neodroid trials on `bb8`

From `/home/andy/m3_policy`:

```bash
.venv/bin/python -m m3_policy \
  --prompt "put the cube in the bowl" \
  --trials 10 \
  --robot-host 127.0.0.1 --robot-port 50051 \
  --policy-host 10.42.0.2 --policy-port 8000 \
  --max-steps 600 --open-loop-horizon 8 \
  --out runs/neodroid --video-dir videos/neodroid
```

`--policy-host` now defaults to `10.42.0.2`; the explicit flag is shown so the
topology is unambiguous. The station port `50051` is the one in `artoo.toml`.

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

## Official DROID side on `bb8`

**This lab uses the remote camera bridge**: the DROID client runs on `chopper`
(where the GPU is), and the bridge on `bb8` supplies the two ZED images. Follow
[`droid_remote/README.md`](droid_remote/README.md) for that path. The local-ZED
instructions below are the standard DROID laptop setup and are not used when
the bridge is active.

The official baseline runs against the same openpi server on `chopper`. Only
one stack may own the arm at a time.

### What "the DROID Python environment" means

It is the Python environment where **DROID's own control application** runs —
the one in which this succeeds:

```bash
python -c "import sys; from droid.robot_env import RobotEnv; print(sys.executable); print(RobotEnv)"
```

It is **not** the `neodroid` `.venv`, **not** this `m3_policy` `.venv`, and not
the openpi environment on `chopper`. Those environments do not contain the
`droid` package and cannot construct `RobotEnv`.

You have two valid arrangements:

- **DROID app on the host**: activate the DROID **`robot`** conda environment
  created by DROID's laptop/control setup (`conda activate robot`), then run
  the check above. The DROID checkout is normally `/home/andy/droid`; set
  `DROID_ROOT=/home/andy/droid`.
- **DROID app in the official laptop/control container**: this is the
  `.docker/laptop` container (`ghcr.io/droid-dataset/droid_laptop:<robot>` or
  a local build of `.docker/laptop/Dockerfile.laptop`). Its conda env is
  **`robot`**, not `polymetis-local`:

  ```bash
  docker ps --format '{{.Names}}'
  docker exec -it <laptop-container> bash
  source /root/miniconda3/etc/profile.d/conda.sh
  conda activate robot
  python -c "from droid.robot_env import RobotEnv; print('DROID env ok')"
  ```

  In that case the DROID checkout is `/app`; set `DROID_ROOT=/app`.

Two traps:

- `droid_ref` is the **M2 Polymetis reference container**, not the DROID
  application. Its `polymetis-local` env intentionally lacks the `droid`
  package. Do not use it for the official baseline.
- The official **NUC server** container is also not the app environment; the
  host/laptop `robot` environment is where `RobotEnv` runs.

If the `import` fails, stop and fix the environment selection before touching
the arm. Do not install `droid` into `neodroid`.

### Install the openpi client into that environment

The official runner imports `droid` **and** `openpi_client`. Put the small
openpi client package somewhere visible to the DROID environment. If openpi is
not on `bb8`, copy it from chopper first:

```bash
rsync -a 10.42.0.2:/home/andy/openpi/packages/openpi-client /home/andy/openpi-client
```

Host DROID environment:

```bash
python -m pip install -e /home/andy/openpi-client
python -m pip install tyro
export DROID_ROOT=/home/andy/droid
mkdir -p "$DROID_ROOT/scripts"
cp /home/andy/openpi/examples/droid/main.py "$DROID_ROOT/scripts/openpi_eval.py"
```

Docker laptop/control environment:

```bash
# find the laptop/control container name; it is not droid_ref
docker ps --format '{{.Names}}'
docker cp /home/andy/openpi/packages/openpi-client <laptop-container>:/root/openpi-client
docker cp /home/andy/openpi/examples/droid/main.py <laptop-container>:/app/scripts/openpi_eval.py
docker exec -it <laptop-container> bash
source /root/miniconda3/etc/profile.d/conda.sh && conda activate robot
python -m pip install -e /root/openpi-client
python -m pip install tyro
export DROID_ROOT=/app
```

I deliberately use the name `openpi_eval.py`, not `main.py`: DROID's own
`scripts/main.py` is the teleoperation client and should not be overwritten.

### Start the DROID stack and run the official trials

1. Stop `artoo` (Ctrl-C, wait for `artoo: stopped`).
2. Start the DROID stack: the **NUC server** container (Polymetis 1 kHz client)
   and the **laptop/control** container (the `robot` env that runs `RobotEnv`).
   The app container needs to reach `10.42.0.2:8000`; the DROID compose files
   use host networking, which is the simplest path.
3. In the DROID Python environment from above, edit
   `$DROID_ROOT/scripts/openpi_eval.py`:
   - set the three camera IDs to the ZED serials (wrist `14452055`, exterior
     `23474280`);
   - add the one-exterior fallback before the alpha-dimension slice, because
     this station has only one exterior camera:

     ```python
     if right_image is None:
         right_image = left_image
     ```

     This only affects the saved preview; the policy still gets one exterior +
     one wrist view.
4. Run it against chopper:

   ```bash
   cd "$DROID_ROOT"
   python scripts/openpi_eval.py \
     --remote_host=10.42.0.2 --remote_port=8000 \
     --external_camera=left
   ```

5. Stop the DROID stack before restarting `artoo` for the next neodroid trial.

Alternate stacks trial-by-trial; do not run both concurrently and do not start
a second openpi server.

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
