# m3_policy

A **chopper-only** π0.5-DROID rollout runner with two thin robot adapters:

- **official** — the DROID NUC server plus DROID's own client container
  (`droid.robot_env.RobotEnv`), with a temporary camera bridge from `bb8`;
- **neodroid** — `artoo` on `bb8` plus `threepio` from a small `uv` venv on
  `chopper`.

The shared runner, transforms, and openpi client are identical for both stacks.
The only difference is the adapter, so an A/B experiment measures the station,
not two different policy loops.

```
chopper (10.42.0.2)                              bb8 (10.42.0.1)
┌──────────────────────────────────┐            ┌──────────────────────────────┐
│ openpi server :8000              │            │ arm + Robotiq + two ZEDs     │
│                                  │            │                              │
│ m3_policy runner                 │            │ official: DROID NUC :4242    │
│  official: DROID RobotEnv ───────┼─ zerorpc ─►│                              │
│  neodroid: threepio ─────────────┼─ ws 9090 ─►│ neodroid: artoo              │
│                                  │            │                              │
│                                  │◄─ HTTP ────│ camera bridge :8765 (temp)   │
└──────────────────────────────────┘            └──────────────────────────────┘
```

## Runbooks

- [Official DROID stack](runbooks/official.md)
- [neodroid stack](runbooks/neodroid.md)
- [Next session: fixed loop and pace-controlled replay](runbooks/next-session.md) —
  the session plan and the A1/D0/B1/C1/D1/E1/E2 experiment matrix

Use one arm owner at a time. Both runbooks start with the same conditions and
use the same prompt, scene, camera resolution, `--execute-steps 8` (the
`open_loop_horizon` in older runbook commands is still accepted), control
scheme, and postprocessing.

## Camera bridge is temporary baseline-only infrastructure

`bb8/camera_bridge.py` exists only because stock DROID expects the ZEDs on the
client machine while the lab cameras are on `bb8`. It is copied to `/tmp` on
`bb8` and run with the neodroid venv, which already has PyZED. It is **not**
part of the neodroid product and should be deleted when the official baseline
is retired. `m3_policy` is never installed on `bb8`.

## Loop semantics

For both stacks, one cycle is openpi's DROID iteration:

1. `t0 = clock()`;
2. observe the station at the start of the period (two RGB images, seven joint
   positions, gripper; joint velocity and target when the stack has them);
3. build the openpi DROID request (`resize_with_pad(224)`, joint/gripper keys,
   prompt);
4. obtain a chunk when the selected control scheme asks for one (default:
   receding horizon, executing the first 8 rows);
5. binarize the gripper at 0.5, clip the 8-vector to `[-1, 1]`;
6. `t_apply = clock()`, step the robot; the adapters only send the action, the
   runner owns the pace;
7. sleep until `t0 + 1/control_hz s` (default 15 Hz = 66.7 ms); if the
   iteration overran, do not sleep.

So the command-to-command interval is
`max(1000/control_hz ms, observe + infer + apply)`. The observation is inside
the paced period, and an inference overrun is not compensated by shortening the
next hold. The official stack needs no adapter sleep. The neodroid station
applies on arrival in client cadence (`[server] cadence = "client"`), so the
runner owns the period; in the default clock cadence the station blocks its
`step` to its grid and the runner's remaining sleep is zero.

### Chunk-control schemes

`--loop {rh,rtc}` selects how a returned chunk is consumed, `--execute-steps N`
(alias `--open-loop-horizon`, default 8) is how many actions are executed from
each chunk, and `--ensembling` (default off) blends overlapping predictions.
The default `--loop rh --execute-steps 8` with no `--ensembling` is exactly
openpi's DROID loop, so existing runbook commands behave as before.

- **`rh` (receding horizon)** — infer inline when the current chunk's
  `execute_steps` window is spent, execute those rows, discard the rest. This
  is the `ActionChunkExecutor` behaviour and the default.
- **`rtc` (real-time chunking)** — when the execute window reaches
  `lead = min(2, max(1, execute_steps - 1))` rows, submit the next inference to
  one background thread and keep returning the current chunk's actions while it
  runs. When the future completes, the next cycle switches to the new chunk
  aligned to the global step the request was launched from (new-chunk row
  `current_step - launch_step`); the switch row is the one that reports
  `inferred=True`/`policy_infer_ms`. If the inference is not ready by the
  execute horizon, the current chunk's remaining rows are executed (the whole
  returned chunk is kept) and the loop only blocks when the chunk is exhausted.
  The runner shuts the worker down in a `finally`.
- **`--ensembling`** — keeps the previous chunk. For an older prediction
  `age_steps` behind, `w_old = exp(-0.01 * age_steps)` and `w_new = 1`, so the
  blended row is `(new + w_old * old) / (1 + w_old)`. RH blends every
  overlapping row of the next chunk; RTC blends the switch row with the old
  chunk's prediction for the same global step (when it exists). The runner
  still binarizes and clips the blended action.

The scheme is recorded in `run.json` as `loop`, `execute_steps`, and
`ensembling`.

### Control-rate sweep

`--rate HZ` (alias `--robot-rate`) sets the command period, `1 / rate`. 15 Hz
is the trained DROID cadence (66.7 ms); 11.25 Hz is the lab's old official
reference cadence (88.8 ms). The rate is in `run.json` as `control_hz`; the
achieved interval is `steps.csv.hold_prev_ms`.

```bash
# on chopper, with the venv that has threepio (runbook §3.6)
# default: openpi's DROID loop (receding horizon, execute 8, no ensembling)
.venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15
.venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 11.25

# spell the default chunk-control scheme out, or change it
.venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15 --loop rh --execute-steps 8
.venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15 --loop rtc --execute-steps 8 --ensembling

# show the wrist and exterior images the policy receives, side by side
.venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15 --view
```

`--view` needs `opencv-python` (optional, not a project dependency) and a
display: `uv pip install --python .venv/bin/python opencv-python`, then
`ssh -X chopper` if the window should appear on the Mac. `q` or Esc stops the
rollout. The raw 320×180 station images are shown; the policy receives the
`resize_with_pad(224)` version.

`pi05-infer.py` writes to `runs/rate-<rate>/` unless `--out` is given. Plain
`uv run` re-syncs the project and removes the manually installed
`neodroid-threepio`; use `.venv/bin/python` or `uv run --no-sync`. The station
must be client-paced for the rate to be exact; the script checks nothing, the
runbook's station gate does.

pi05-DROID returns a `(15, 8)` chunk; the executor accepts any
`(rows >= execute_steps, columns >= 8)` chunk, keeps the whole chunk for
RTC/ensembling, and uses the first 8 columns. It does **not** assert the older
pi0 `(10, 8)` shape. Openpi's DROID example default horizon is 8; DROID+ uses
10 of 15. The loop, execute steps, and ensembling flag are recorded in
`run.json`.

Each run writes:

- `run.json` — stack, prompt, `execute_steps` (also `open_loop_horizon` for
  compatibility), `loop`, `ensembling`, `control_hz`, policy server metadata,
  robot details (including whether `joint_target` is `measured` or
  `reconstructed`), git/package versions;
- `steps.csv` — step, timing, action 8-vector, joint state, gripper, warnings,
  then `t_apply_s`, `hold_prev_ms`, `joint_velocity_0..6`,
  `joint_target_0..6`. `t_wall_s` is the cycle start (observation time) and
  `t_apply_s` the command send time, both monotonic since episode start.
  `hold_prev_ms` is the measured previous command interval (`-1` on the first
  row). `step_ms` is the `robot.step` call duration only. `joint_target_*` is
  reconstructed as `q + 0.2 * v / max(max|v|, 1)` from the pre-action
  observation and action; when the stack provides measured targets, the
  previous row is backfilled from the next observation (the last row is always
  reconstructed);
- `result.json` — duration, step count, expected-failure string.

There is deliberately no video, trial framework, pandas, moviepy, or PIL
preview. The camera bridge is the only baseline-specific extra.

## Layout

| path | purpose |
|---|---|
| `src/m3_policy/runner.py` | shared reset → infer → step loop |
| `src/m3_policy/transforms.py` | shared request/action transforms |
| `src/m3_policy/chunk.py` | selectable RH/RTC chunk executor with temporal ensembling |
| `src/m3_policy/policy.py` | openpi websocket client wrapper |
| `src/m3_policy/manifest.py` | `run.json` / `steps.csv` logging |
| `src/m3_policy/preflight.py` | read-only service checks |
| `src/m3_policy/replay.py` | replay a logged action sequence on either stack |
| `src/m3_policy/official.py` | DROID `RobotEnv` adapter (Python 3.8-safe) |
| `src/m3_policy/neodroid.py` | `threepio.Robot` adapter |
| `pi05-infer.py` | one neodroid rollout at `--rate HZ` (the rate sweep) |
| `bb8/camera_bridge.py` | temporary baseline camera bridge |
| `droid_remote/entrypoint.sh` | fixed DROID client entrypoint mount |
| `droid_remote/parameters.py` | DROID client parameters mount |
| `droid_remote/multi_camera_wrapper.py` | DROID camera wrapper mount |
| `runbooks/` | the two copy-paste procedures |

Shared modules are Python 3.8 syntax-compatible because the official DROID
client container is Python 3.8. `import threepio` appears only in
`neodroid.py`; `import droid` appears only in `official.py`.

## Development

```bash
cd ~/m3_policy
./scripts/check.sh
```

`check.sh` uses `uv sync`, `ruff`, `ty`, and the offline unittest suite. The
same commands run individually are:

```bash
uv sync --group dev
uv run ruff check .
uv run ruff format --check .
uv run ty check src
uv run python -m unittest discover -s tests -t .
```

All tests are offline: fake robot, fake policy, transforms, chunk execution,
manifest/CSV, preflight probes, and architecture/import-boundary budgets.
Nothing here has been hardware-verified in this rebuild; the runbooks are the
hardware procedure.

The camera bridge can only be tested on `bb8` with both ZEDs connected.
