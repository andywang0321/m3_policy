# Next hardware session: fixed loop and pace-controlled replay

Status: plan for the next `bb8`/`chopper` bench session. Written 2026-12-08
against `investigation/next-session-design.md` (corrected facts §0, experiment
matrix §2, frozen interface §3, success criteria §4, decision tree §5),
`investigation/analysis/next-session-analysis.md` (cadence, source holds, plant
model and predictions), and `investigation/droid-replay-drift-diagnosis.md`.

This is the single procedure for the session. It uses the two stack runbooks
([official](official.md), [neodroid](neodroid.md)) for setup detail and only
restates what the session needs.

**Marks.** Numbers marked **[R]** are predictions or quoted from the design,
the diagnosis, or the analysis and were not measured on hardware. Numbers
marked **[V]** were recomputed from the copies of the old runs in this
workspace; the command is in §7. The merged code and CLI are **[V]** on the
laptop `main`; the bench behaviour of each command remains **[R]** until it
runs. See "Code state".

## Goal: two decisions in one session

1. **Replay (plant diagnostic).** With the recording's exact command intervals,
   how much of the 5–10 cm replay offset remains (D0, D1), and does an
   absolute-target replay track to mrad (E1/E2)? The rate mismatch is predicted
   to explain only ~6–35 % of the offset, so a multi-cm residual is expected;
   a collapse would falsify the model, not the data.
2. **Policy (the product question).** At openpi's cadence, does the official
   stack still reach, and does neodroid differ (A1/B1)? The old official
   reference over-held every command by ~33 %, so its "reach" may be an
   artefact. The four official and seven neodroid old policy traces differ by
   ≤ 2.7 cm in flange/fingertip z [R: analysis §4], so a 5–10 cm *policy* hover
   is not supported by FK; the call needs the video plus a fingertip-to-block
   clearance (§1).

| ID | stack | experiment | expected if the model is right |
|---|---|---|---|
| **A1** | official | fixed-loop policy, 4 runs × 600 | 66.7 ms normal holds, inference cycle ~85 ms; per-chunk motion ~0.87× A0 [R: analysis §5] |
| **D0** | official | replay old A0, `--pace source`, 2 runs × 400 | offset ≈ 0 (same plant); a nonzero D0 invalidates D1 [R: design §2] |
| **B1** | neodroid | fixed-loop policy, 4 runs × 600, client-paced station | cadence 66.7/85; joint RMS vs A1 0.02–0.06 rad [R] |
| **C1** | neodroid | replay A1, `--pace source` | joint RMS 0.04–0.08 rad (M2b matched-rate floor 0.0425); mean \|dz\| 1–3 cm [R] |
| **D1** | neodroid | replay old A0, `--pace source` | 6–35 % (mean ~22 %) reduction vs D2; residual 4–7 cm, joint RMS 0.06–0.08 [R] |
| **E1** | neodroid | replay old A0, `--track-target --pace source` | joint RMS vs source 0.002–0.005 rad (M2b comparator); max \|dz\| 1–2 cm; `trackRMS` is a diagnostic only [R] |
| **E2** | neodroid | replay A1, `--track-target --pace source` | same as E1 [R] |

`A0` = the four old runs on disk: `official-20261208T234709Z`,
`official-20261208T234958Z`, `official-20261208T235048Z`,
`official-20261208T235246Z`. `234958Z` has a 905 ms camera-bridge stall and an
early abort; report that pair separately, never averaged into D1.
`D2` = the old 15 Hz replays (`runs/replay-neodroid-20261209T00*`); they need
no rerun and are the control for D1. `--pace fixed` is an optional control
only, not the like-for-like mode.

## Code state: all four changes are merged

- **T1 (loop + instrumentation)** — `m3_policy` `main` `798002a`; **T2
  (`--pace`/`--hold-ms`/`--track-target`)** — `main` `d8d7fd2`; **T7 (fresh
  observe in client cadence)** — `main` `6daebd7`. `m3_policy` `main` passes
  the full offline check (87 tests, ruff, ty) [V].
- **T3 (`observation/joint_target`)** — neodroid `main` `e3eab60`; **T6
  (`[server] cadence = "client"`)** — neodroid `main` `b28ccd8`; the neodroid
  full check passes (282 artoo tests) [V]. The additive contract notes are in
  `neodroid/docs/contract.md`.
- The lead verified the merged CLI on `main`: `--pace {source,fixed}`,
  `--hold-ms`, `--track-target` are in `replay --help`; `CSV_HEADER` has 38
  columns ending in `joint_target_0..6` [V].
- The gates in §3.5 and §5.2 are still worth running on the bench checkouts:
  they prove the sync, not the merge. Hardware behaviour remains `[R]` until
  the runs below.

Consequences for the operator:

- If a gate fails, the bench checkout is not the merged code: **stop**. Do not
  run the old fixed 15 Hz replay and present it as D1/C1; that measurement is
  the control D2, not a replay at the source's rate.
- The old 88.8 ms cadence and the old 15 Hz clock replay are the artefacts this
  session exists to remove, not fallbacks.

## 1. Decision tree: what each result means

Pre-register **before A1** how "reaches" and "hovers" will be called. Do not
call either from the minimum flange z: the four official and seven neodroid old
policy traces differ by ≤ 2.7 cm in flange/fingertip z (flange min 1.8 cm,
fingertip min 1.3 cm; final and mean 2.3–2.7 cm in the opposite direction,
ranges overlapping) [R: analysis §4]. Write in the session log before the
first rollout:

- **reach / hover call:** from the per-run video, plus the fingertip-to-block-top
  clearance. Log the block-top z once per run (and the block xy), the FK flange
  z, and the FK fingertip z; the clearance is `tip_min_z − block_top_z`.
- the camera/lighting and block start pose, held fixed across A1 and B1.

**A1/B1 (policy):**

| A1 | B1 | meaning | next |
|---|---|---|---|
| reaches | reaches | no policy stack difference at the fixed cadence; the old "hover" is not reproduced | report the reach table; the 5–10 cm was the replay, not the policy |
| reaches | hovers | a real stack difference remains | compare the observation path (bridge vs direct ZED), the gripper path, then the 1 kHz state path |
| hovers | reaches | the official reference got worse; a stack-independent cause | inspect the official loop/plant; do not tune neodroid |
| hovers | hovers | the policy is the limitation | report; no retune |

**Replay (D0/D1/E1/E2):**

- D0 ≈ 0 (mean and final \|dz\| < 1 cm) and D1 residual 4–7 cm: the rate is a
  minor term. E1/E2 decide whether the remaining gap is the relative-law
  integration (E tracks to mrad) or the plant/state path (E drifts).
- D0 nonzero: the pacing reconstruction or the replay tool is wrong. Stop and
  fix before D1; do not interpret D1.
- D1 collapses (> 60 % reduction): the rate dominated; the M2b transfer is
  wrong; re-run the model.
- D1 < 10 %: the rate is not the cause, or pacing was not achieved; check the
  `hold_prev_ms` clusters before interpreting.
- E1/E2 joint RMS vs source is ~mrad but the offset is still cm: the
  reconstruction/sampling phase is wrong, not the controller. A joint RMS
  vs source > 0.01 rad implicates the state/feedback path.

### Success criteria (write these into the session log first)

| ID | criterion |
|---|---|
| A1 cadence | `hold_prev_ms` median 66.7 ± 2 ms; inference rows > 80 ms; normal rows 62–70 ms; no uniform 88.8 ms; exclude step 0 |
| A1 start | tick-0 joints within 0.01 rad of the DROID reset pose; block at the marked position |
| D0 | mean and final \|dz\| < 1 cm; if not, stop and fix the pacing reconstruction or replay tool before D1 |
| C1 | joint RMS 0.04–0.08 rad (M2b matched-rate floor 0.0425); mean \|dz\| 1–3 cm. A value below 0.02 is surprising and should be checked for a replay bug |
| D1 | pre-register 6–35 % (mean ~22 %) reduction vs D2; > 60 % overturns the rate model; < 10 % means the rate is not the cause or pacing failed; the achieved `hold_prev_ms` clusters must be 27.7 / 88.9 / 148.7 ms for the result to count |
| E1/E2 | joint RMS vs source 0.002–0.005 rad (M2b comparator); max \|dz\| vs source 1–2 cm; a joint RMS > 0.01 rad implicates the state/feedback path; `trackRMS` (q − target at the same observation) is reported as a diagnostic, not a pass/fail |
| A1 vs B1 | report min/final flange and fingertip z, fingertip-to-block-top clearance, and the per-run video call; FK spread is ≤ 2.7 cm, so FK alone cannot support a hover claim |

**Comparators.** Joint RMS is the M2b comparator: over paired steps and the
seven joints, RMS of `q_replay - q_source`; it is the pass/fail for C1/D1 and
also for E1/E2 (the absolute-target test should make the two trajectories
agree, not just track a target). `trackRMS` is a secondary diagnostic: RMS of
`q_realized − joint_target` at the same observation (row `k+1`'s realized q
versus row `k`'s backfilled measured target). The target step is 0.2 rad and
the impedance does not reach it in one tick, so `trackRMS` is not expected at
mrad and has no pass/fail threshold; report it. Flange and fingertip positions
come from `investigation/explainer/tools/panda_fk.py` and the fingertip helper
in `investigation/analysis/analyze_next_session.py` (§7.4).

## 2. Topology and the one-arm-owner order

| machine | address | owns | runs |
|---|---|---|---|
| laptop | this workspace; `ssh chopper`, `ssh bb8` | nothing real time | git, analysis, copying data back |
| `chopper` | `10.42.0.2` | no hardware | openpi server `:8000`; m3_policy repo and `.venv`; the DROID client container |
| `bb8` | `10.42.0.1` | the arm at `172.16.0.2`, the Robotiq, both ZEDs | exactly one of: `droid-nuc` (`:4242`) plus camera bridge (`:8765`), **or** `artoo` (`:9090`) |

One arm owner at a time. The two allowed states on `bb8` are:

- **Phase A (official):** `droid-nuc` owns the arm and gripper; the camera
  bridge owns the ZEDs; the client container on `chopper` drives the NUC.
- **Phase B (neodroid):** `artoo` owns the arm, gripper, and both ZEDs, in
  **client-paced mode** (`[server] cadence = "client"`): the station applies on
  arrival and returns immediately, so the runner and the replay own the period.

The camera bridge and `artoo` both open the ZEDs, and `droid-nuc` and `artoo`
both open the arm. Never run one from each state. The DROID parameters call
the client machine `laptop_ip = "10.42.0.2"`; in this deployment the client is
the container on `chopper`, so `laptop_ip` means `chopper`, not the laptop you
type on.

Order for the whole session (each step waits for the previous one to be
healthy):

1. start `droid-nuc` on `bb8`;
2. start the camera bridge on `bb8`;
3. start openpi on `chopper`;
4. start the `droid-client` container on `chopper`;
5. preflight official; A1 (4 runs); D0 (2 runs);
6. remove the client container, stop the camera bridge, remove `droid-nuc`;
7. verify `bb8` owns no arm and no ZED (commands in §5.1);
8. start `artoo` on `bb8` with `cadence = "client"`; preflight neodroid; run
   the station gate (§5.2);
9. B1, C1, D1, E1, E2;
10. stop `artoo`, stop openpi, verify the bench is free (§8).

Only one process may own the arm, so a phase transition is a stop-then-start,
never a start-before-stop.

## 3. Phase 0: sync and provenance

Do this before touching hardware. The session is only interpretable if the
commit on each machine is known and the same code produced every run.

### 3.1 What must be on each machine

| machine | repo | must contain |
|---|---|---|
| laptop | `~/Projects/control-workspace/m3_policy` (main worktree) | `main` with T1 (798002a), T2 (d8d7fd2), T7 (6daebd7) |
| laptop | `~/Projects/control-workspace/neodroid` (main worktree) | `main` with T3 (e3eab60), T6 (b28ccd8) |
| `chopper` | `/home/andy/m3_policy` | the same merged `main`; `.venv` with the rebuilt `threepio` (§3.6) |
| `bb8` | `/home/andy/neodroid` | the same merged `main`; `.venv` with `artoo`, franky, `pyrobotiqgripper` |

`bb8` does not run m3_policy. The only m3_policy file it needs is
`bb8/camera_bridge.py`, copied to `/tmp` in step 2. `bb8` must also have the
merged `main` with T3 and T6.

### 3.2 Preferred: push from the laptop, pull on each machine

On the laptop, confirm the merges are on `origin/main` (the lead does the
merges and sends the verified flag output):

```bash
git -C /Users/andywang/Projects/control-workspace/m3_policy fetch origin
git -C /Users/andywang/Projects/control-workspace/m3_policy log --oneline -3 origin/main
git -C /Users/andywang/Projects/control-workspace/m3_policy rev-parse --short origin/main
git -C /Users/andywang/Projects/control-workspace/neodroid fetch origin
git -C /Users/andywang/Projects/control-workspace/neodroid log --oneline -3 origin/main
git -C /Users/andywang/Projects/control-workspace/neodroid rev-parse --short origin/main
```

The m3_policy `origin/main` must contain 798002a, d8d7fd2, and 6daebd7; the
neodroid `origin/main` must contain e3eab60 and b28ccd8. The laptop `main` has
them; the lead did not push, so `origin/main` may still be behind. If a merge
is missing on the bench after the sync, stop and report it; do not improvise
the code on the bench.

If the laptop has the merges but `origin/main` does not, push them (do not
force):

```bash
git -C /Users/andywang/Projects/control-workspace/m3_policy push origin main
git -C /Users/andywang/Projects/control-workspace/neodroid push origin main
```

Then on `chopper` and `bb8`:

```bash
ssh chopper 'cd /home/andy/m3_policy && git fetch origin && git checkout main && git pull --ff-only origin main && git rev-parse --short HEAD'

ssh bb8 'cd /home/andy/neodroid && git fetch origin && git checkout main && git pull --ff-only origin main && git rev-parse --short HEAD'
```

If a checkout refuses because the remote tree has local changes, stop and
report it. Do not stash, reset, or overwrite the bench checkout.

### 3.3 Known limitation: local commits may not be pushed

All four merges are on the laptop `main`; the lead did not push them. The
push/pull path requires `origin/main` to have them. If `git push` fails (no
credential, no network, or the branch is only local), the pull above cannot
work. The fallback is a file copy, which **loses the commit identity**:

```bash
# laptop -> chopper (m3_policy). No --delete: the bench checkout keeps its
# runs/, .venv/, and vendor/.
rsync -a --info=progress2 \
  --exclude='.git' --exclude='.venv' --exclude='runs' --exclude='vendor' \
  --exclude='.uv-cache' --exclude='.ruff_cache' --exclude='__pycache__' \
  /Users/andywang/Projects/control-workspace/m3_policy/ \
  chopper:/home/andy/m3_policy/

# laptop -> bb8 (neodroid)
rsync -a --info=progress2 \
  --exclude='.git' --exclude='.venv' --exclude='runs' --exclude='vendor' \
  --exclude='.uv-cache' --exclude='.ruff_cache' --exclude='__pycache__' \
  /Users/andywang/Projects/control-workspace/neodroid/ \
  bb8:/home/andy/neodroid/
```

`.git` is excluded on purpose: the remote repository stays intact, the copied
files show up as a dirty working tree, and the remote `HEAD` keeps pointing at
the old commit. The provenance caveat follows: after an rsync, `run.json`'s
`git` field and `git rev-parse` on the machine do **not** identify the code
that ran. The DROID client container has no usable git checkout in the first
place, so its `run.json` may report `git: unavailable` even on a clean sync.
In that case:

1. record the laptop hash at the top of the session log;
2. treat "dirty tree synced from laptop" as the provenance, not the remote
   hash;
3. never merge, push, or rebase on the bench checkouts.

Do not run `uv sync` on `bb8` unless `pyproject.toml`/`uv.lock` changed: it
removes the manually installed `franky-control` and `pyrobotiqgripper`. If it
did run, reinstall both per `neodroid/docs/hardware-deploy.md` §2 and §2b.
On `chopper`, if a sync drops `threepio`, redo §3.6.

### 3.4 Verify the hashes and write them down

From the laptop, after either sync method:

```bash
git -C /Users/andywang/Projects/control-workspace/m3_policy rev-parse --short HEAD
git -C /Users/andywang/Projects/control-workspace/neodroid rev-parse --short HEAD

ssh chopper 'git -C /home/andy/m3_policy rev-parse --short HEAD; git -C /home/andy/m3_policy status --short'

ssh bb8 'git -C /home/andy/neodroid rev-parse --short HEAD; git -C /home/andy/neodroid status --short'
```

With a push/pull sync the m3_policy hashes must match, and the neodroid pair
must match. With rsync they will not match; write both hashes in the session
log and mark the run provenance "rsync from laptop". The m3_policy hash must
be 798002a or later (T1); the chopper checkout must also contain T2. The
neodroid hash must be e3eab60 or later (T3) and contain T6.

### 3.5 Gate before any motion (go/no-go) [R]

Run these on `chopper`. T1 is merged, so the CSV check should pass; the replay
flags are T2 and are the part to verify. If a check fails, the merge is not on
this checkout: **stop**.

```bash
ssh chopper
cd /home/andy/m3_policy

.venv/bin/python -m m3_policy.replay --help | grep -E -- '--pace|--hold-ms|--track-target'

.venv/bin/python -c 'from m3_policy.manifest import CSV_HEADER as H; assert {"t_apply_s", "hold_prev_ms", "joint_target_0"} <= set(H), H; print("loop instrumentation present")'
```

Expected: three flag lines from `grep`, then `loop instrumentation present`.
The replay help must list `--pace {source,fixed}`, `--hold-ms FLOAT`, and
`--track-target`.

Check the station change on `bb8`:

```bash
ssh bb8 'grep -r "observation/joint_target" ~/neodroid/packages/neodroid-artoo/src ~/neodroid/packages/neodroid-threepio/src'
```

Expected: at least one match in `artoo`. If it is missing, T3 is not on
`bb8`: `artoo` will report `joint_target` as `reconstructed`, and E1/E2 lose
the ground-truth target. Record that as a deviation; do not edit the bench
checkout.

The client container mounts the same `/home/andy/m3_policy`, so once the host
has the code, the container has it. Verify it again inside the container in
§4.2. The T6 client-paced mode is gated separately in §5.2, because it needs
`artoo` running.

### 3.6 Rebuild `threepio` after the station change

The station change is additive and does not bump the API version, but the
wheels are versioned `0.1.0`; reinstall with `--reinstall` so a stale wheel is
not kept. On `bb8` and `chopper`:

```bash
ssh bb8 'cd ~/neodroid && uv build --all-packages --out-dir dist'

# on chopper
mkdir -p /home/andy/m3_policy/vendor
scp 'bb8:~/neodroid/dist/neodroid_protocol-*.whl' /home/andy/m3_policy/vendor/
scp 'bb8:~/neodroid/dist/neodroid_threepio-*.whl' /home/andy/m3_policy/vendor/

cd /home/andy/m3_policy
uv pip install --reinstall --find-links vendor neodroid-threepio
uv pip install --python .venv/bin/python "typing-extensions>=4.4"
.venv/bin/python -c 'import threepio; print("threepio", threepio.__version__)'
```

After this step use `.venv/bin/python`, not `uv run`: `uv run` re-syncs the
project environment and can remove the manually installed wheel.

### 3.7 Session log

Keep one file on `chopper` and append to it as the session runs:

```bash
cd /home/andy/m3_policy
mkdir -p runs/next-session
cat > runs/next-session/log.md <<'EOF'
# next session log

- date:
- laptop m3_policy HEAD:
- laptop neodroid HEAD:
- chopper m3_policy HEAD:
- bb8 neodroid HEAD:
- sync method (push/pull or rsync):
- scope gate (--help, CSV header, station key): pass / fail
- station gate (spec cadence = client, joint_target declared, §5.2): pass / fail
- pre-registered reach/hover call (video + fingertip-to-block-top clearance):
- block top z and xy (one per run):
- scene (block, bowl, camera positions):
- prompt: put the block in the bowl
EOF
```

Right after the sync, write the machine-readable provenance next to it:

```bash
cd /home/andy/m3_policy
{
  echo "date $(date -Is)"
  echo "m3_policy $(git rev-parse --short HEAD)"
  echo "threepio $(.venv/bin/python -c 'import threepio; print(threepio.__version__)')"
  echo "neodroid $(ssh bb8 'git -C ~/neodroid rev-parse --short HEAD')"
} | tee runs/next-session/provenance.txt
```

Fill the `log.md` header from the laptop and from these two files before A1.

## 4. Phase A: official stack and A1

Start in the order below. Each start waits for the previous service to be
healthy. The full setup detail (image tags, Anaconda ToS, container mounts) is
in [official.md](official.md).

### 4.1 Start the official stack

Terminal 1, on `bb8` — the DROID NUC (arm plus gripper):

```bash
ssh bb8
grep -E '^(nuc_ip|robot_ip|laptop_ip)' /home/andy/droid/droid/misc/parameters.py
# expected: nuc_ip = "10.42.0.1", robot_ip = "172.16.0.2", laptop_ip = "10.42.0.2"

docker rm -f droid-nuc 2>/dev/null || true

docker run -d --name droid-nuc \
  --network host --privileged --cap-add SYS_NICE \
  --ulimit rtprio=99 --ulimit memlock=102400 \
  -v /dev:/dev \
  -e ROBOT_TYPE=panda -e LIBFRANKA_VERSION=0.9.0 \
  -e ROBOT_IP=172.16.0.2 -e NUC_IP=10.42.0.1 -e LAPTOP_IP=10.42.0.2 \
  -v /home/andy/droid/droid/misc/parameters.py:/app/droid/misc/parameters.py:ro \
  -v /home/andy/droid/config/panda/franka_hardware.yaml:/app/droid/fairo/polymetis/polymetis/conf/robot_client/franka_hardware.yaml:ro \
  -v /home/andy/droid/config/panda/franka_panda.yaml:/app/droid/fairo/polymetis/polymetis/conf/robot_model/franka_panda.yaml:ro \
  droid-standard-nuc:panda

docker logs --tail 40 droid-nuc
ss -ltnp | grep 4242
```

Wait for port 4242. If it never opens, do not continue; see §6.

Terminal 2, on `chopper` — copy the bridge and start it on `bb8` (the bridge
uses `bb8`'s neodroid venv, which has PyZED):

```bash
ssh chopper
cd /home/andy/m3_policy
scp bb8/camera_bridge.py bb8:/tmp/m3b_camera_bridge.py

ssh bb8 '~/neodroid/.venv/bin/python /tmp/m3b_camera_bridge.py \
  --wrist-serial 14452055 --exterior-serial 23474280 \
  --host 0.0.0.0 --port 8765 2>&1 | tee /tmp/camera-bridge-next-session.log'
```

Wait for `camera bridge on http://0.0.0.0:8765/frame`, then check it from
`chopper`:

```bash
curl -s http://10.42.0.1:8765/health
curl -s -o /tmp/frame.npz http://10.42.0.1:8765/frame
ls -l /tmp/frame.npz
```

`/health` must return `{"ok": true, ...}` and the frame must be non-empty.

Terminal 3, on `chopper` — openpi:

```bash
ssh chopper
cd /home/andy/openpi
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid \
  2>&1 | tee /tmp/openpi-next-session.log
```

Wait for the listening message on port 8000. This server is shared by both
phases; leave it running.

Terminal 4, on `chopper` — the DROID client container:

```bash
docker rm -f droid-client 2>/dev/null || true
mkdir -p /home/andy/m3_policy/runs/a1 /home/andy/m3_policy/runs/d0

docker run -d --name droid-client --runtime=runc --network=host \
  -e DROID_CAMERA_BRIDGE_URL=http://10.42.0.1:8765/frame \
  -e DROID_ROOT=/app \
  -v /home/andy/m3_policy:/m3_policy:ro \
  -v /home/andy/m3_policy/runs:/m3_policy/runs \
  -v /home/andy/m3_policy/droid_remote/entrypoint.sh:/app/.docker/laptop/entrypoint.sh:ro \
  -v /home/andy/m3_policy/droid_remote/parameters.py:/app/droid/misc/parameters.py:ro \
  -v /home/andy/m3_policy/droid_remote/multi_camera_wrapper.py:/app/droid/camera_utils/wrappers/multi_camera_wrapper.py:ro \
  droid-standard-client:panda sleep infinity

docker exec -it droid-client bash
source /root/miniconda3/etc/profile.d/conda.sh
conda activate robot
export DROID_ROOT=/app
export PYTHONPATH=/m3_policy/src
python -c "from droid.robot_env import RobotEnv; import openpi_client; print('DROID env ok')"
```

If the last line fails with `ModuleNotFoundError: No module named
'openpi_client'`, the container is fresh: the earlier install lived only in
that container's writable layer, not in the image. Install the Python 3.7
client once in this shell:

```bash
python -V   # expected 3.7

python -m pip install --no-deps openpi-client==0.1.2
python -m pip install \
  "websockets==11.0.3" "pillow==9.5.0" \
  "typing-extensions==4.7.1" "importlib-metadata==6.7.0"

python -c "from openpi_client import image_tools; from openpi_client.websocket_client_policy import WebsocketClientPolicy; print('openpi-client ok')"
python -c "from droid.robot_env import RobotEnv; import openpi_client; print('DROID env ok')"
```

`dm-tree` is not needed by this runner. The Gym warning from `droid.robot_env`
is benign. If the container is Python 3.8 or newer, plain
`python -m pip install openpi-client==0.1.2` is enough. The install is inside
the container; recreating it means repeating this block.

### 4.2 Preflight (read-only, no motion)

Inside the same `docker exec` shell:

```bash
python -m m3_policy.preflight \
  --stack official \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --nuc-host 10.42.0.1 --nuc-port 4242 \
  --bridge-url http://10.42.0.1:8765
```

Expected:

```text
ok   openpi: 127.0.0.1:8000 metadata keys=...
ok   droid-nuc: 10.42.0.1:4242 reachable
ok   camera-bridge: http://10.42.0.1:8765/health cameras=['wrist', 'exterior']
versions: {...}
PREFLIGHT OK
```

Do not run A1 if any line says `FAIL`. Also confirm the container sees the new
code, or stop:

```bash
python -c 'from m3_policy.manifest import CSV_HEADER as H; assert {"t_apply_s", "hold_prev_ms"} <= set(H), H; print("loop instrumentation present")'
```

### 4.3 A1: fixed-loop official rollouts, 4 × 600 steps [R]

**What it tests:** the official reference at openpi's cadence — a normal
66.7 ms command hold, an overrun when the chunk is spent, and the policy closed
loop on the DROID station. The expected per-chunk hold pattern is about
22 / 66.7 × 6 / 127.7 ms and a chunk of about 550 ms versus A0's 710.9 ms
[R: analysis §5].

Inside the container, from `/m3_policy`. First warm the policy server with one
throwaway 1-step rollout; discard its run directory. The old reference's
step 0 took 12.0 s of inference on a cold server, and that would poison the
first interval [R: analysis §6.2].

```bash
cd /m3_policy
python -m m3_policy.official \
  --prompt "put the block in the bowl" \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --bridge-url http://10.42.0.1:8765 \
  --max-steps 1 \
  --open-loop-horizon 8 \
  --out /m3_policy/runs/warmup
```

Then the four A1 runs:

```bash
cd /m3_policy
for i in 1 2 3 4; do
  read -r -p "A1 run $i: place the block, then press Enter " _
  python -m m3_policy.official \
    --prompt "put the block in the bowl" \
    --policy-host 127.0.0.1 --policy-port 8000 \
    --bridge-url http://10.42.0.1:8765 \
    --max-steps 600 \
    --open-loop-horizon 8 \
    --out /m3_policy/runs/a1
done
```

Reset the scene by hand before each run: the same block start pose, the same
bowl position, both ZED mounts untouched. Note the block pose and the run
outcome after each run in the session log. Keep the e-stop within reach
throughout.

Expected output per run:

```text
official: 600 steps in ... s
wrote /m3_policy/runs/a1/official-.../run.json
wrote /m3_policy/runs/a1/official-.../steps.csv
```

Runs land on the `chopper` host at `/home/andy/m3_policy/runs/a1/official-*/`.
Check that each `result.json` has `"error": null` and 600 steps, and that the
first row's `policy_infer_ms` is below 2000 ms (the warm-up worked):

```bash
ls /home/andy/m3_policy/runs/a1/
cat /home/andy/m3_policy/runs/a1/official-*/result.json
head -2 /home/andy/m3_policy/runs/a1/official-*/steps.csv
```

**A1 start check:** row 0's joints must be within 0.01 rad of the DROID reset
pose `[0, −π/5, 0, −4π/5, 0, 3π/5, 0]`, and the block must be at the marked
position. The DROID reset does not always settle before the first observation
(within-stack `q0` spread 0.0236 rad in the old official runs [R: analysis
§6.3]); if `q0` is off by more than 0.01 rad, rerun that rollout.

### 4.4 A1 go/no-go: cadence, and the histogram [R]

Run on the `chopper` host (stdlib only). It reads only the A1 directory, so
the old A0 runs cannot contaminate the statistic. It drops step 0 and the
interval that spans the warm-up:

```bash
python3 - <<'PY'
import csv, glob, statistics

for path in sorted(glob.glob('/home/andy/m3_policy/runs/a1/official-*/steps.csv')):
    rows = [r for r in csv.DictReader(open(path, newline='')) if int(r['step']) >= 2]
    holds = [float(r['hold_prev_ms']) for r in rows if float(r['hold_prev_ms']) >= 0]
    infer = [float(r['hold_prev_ms']) for r in rows if int(r['inferred'])]
    normal = [float(r['hold_prev_ms']) for r in rows
              if not int(r['inferred']) and float(r['hold_prev_ms']) >= 0]
    band = sum(1 for h in holds if 87.0 <= h <= 90.0)
    buckets = {}
    for h in holds:
        key = int(h // 10) * 10
        buckets[key] = buckets.get(key, 0) + 1
    ordered = sorted(holds)
    normal_med = statistics.median(normal) if normal else float('nan')
    infer_med = statistics.median(infer) if infer else float('nan')
    normal_p90 = sorted(normal)[int(0.9 * (len(normal) - 1) + 0.5)] if normal else float('nan')
    print(f'{path.split("/")[-2]}: n={len(rows)}')
    print(f'  hold median {statistics.median(holds):.1f} ms  '
          f'IQR {ordered[len(ordered) // 4]:.1f}-{ordered[3 * len(ordered) // 4]:.1f}')
    print(f'  normal median {normal_med:.1f} ms  p90 {normal_p90:.1f} ms')
    print(f'  inference rows > 80 ms: {sum(h > 80 for h in infer)}/{len(infer)} '
          f'(median {infer_med:.1f} ms)')
    print(f'  holds in the uniform 87-90 ms band: {band}/{len(holds)}')
    print('  histogram ' + ' '.join(f'{k}-{k + 10}:{buckets[k]}' for k in sorted(buckets)))
PY
```

**Go:** every run has a `hold_prev_ms` median of 66.7 ± 2 ms, normal rows
62–70 ms with p90 < 72 ms, inference rows above 80 ms (about 127.7 ms on the
hold that ends at an `inferred=1` row [R: analysis §5]), and few holds in the
87–90 ms band. A normal iteration is 66.7 ms; the long hold contains the
inference; the following hold is short (~22 ms) because the overrun shifted
the phase. That short hold is the loop working, not the station truncating an
action. A p90 above 72 ms on normal rows points at the camera bridge
(observation costs ≈21.5 ms; one of the four old A0 runs was already a bridge
casualty) [R: analysis §6.1].

**No-go:** a uniform 88.8 ms median means the old loop is still running (the
adapter slept and observed after the paced period). Stop; check the §3.5
`--help`/header gate and the container mount, recreate the container, and
rerun A1. Do not run B1 against an invalid A1; the comparison needs both
references at the same loop.

### 4.5 D0: replay old A0 on the official stack, source pace [R]

**What it tests:** the replay tool and the source-hold reconstruction on the
stack that made the recording. The same plant should reproduce its own
trajectory, so D0 isolates the tool and the `--pace source` reconstruction
from the neodroid plant difference. A nonzero D0 invalidates D1.

Run inside the same `docker exec` shell, while the official stack is still up.
Use the two A0 runs that are already 400 steps (`235048Z`, `235246Z`) and cap
the replay at 400 steps; this avoids the 905 ms bridge stall in `234958Z`:

```bash
cd /m3_policy
for src in /m3_policy/runs/official-20261208T235048Z/steps.csv \
           /m3_policy/runs/official-20261208T235246Z/steps.csv; do
  python -m m3_policy.replay \
    --stack official \
    --steps "$src" \
    --out /m3_policy/runs/d0 \
    --bridge-url http://10.42.0.1:8765 \
    --pace source \
    --max-steps 400
done
```

**Expected:** two `runs/d0/replay-official-*/` directories. `replay.json` says
`"pace": "source"` and records source-hold min/median/max about
27 / 88.9 / 148.7 ms [R: design §0.3]. The replay should reproduce the source
trajectory: mean and final \|dz\| < 1 cm, and a joint RMS far below the
0.076–0.091 rad of a cross-stack replay (the same plant and the same law)
[R: diagnosis §1].

**Go/no-go:** mean and final \|dz\| < 1 cm. A larger D0 means the pacing
reconstruction or the replay tool is wrong; stop and fix before D1, and do not
report D1 from that run.

**Fallback:** if the official replay stops early, record `replay.json.error`
and the station warnings; a replay on the recording's own plant should not
fail. If `--pace` is missing, the §3.5 gate failed in disguise: stop.

### 4.6 A1 and D0 fallback

- If a run stops with a policy or NUC error, record `result.json`, fix the
  service, and rerun that run. Four completed 600-step A1 runs are required.
- If the cadence check fails, stop the session at Phase A and report the
  histogram and commit hashes. Phase A alone answers "the old reference was an
  adapter artifact" only if the fix is present; a failing gate means it is not.
- Do not adjust the scene, prompt, horizon, or stack flags to get a "better"
  run.
- If D0 is nonzero, keep the runs, record the numbers, and stop before Phase B
  until the replay tool is fixed; D1/E1/E2 share the same reconstruction.

## 5. Phase B: neodroid stack, B1, and the replays

### 5.1 Stop the official stack and free the arm

Reverse order. Leave openpi running.

```bash
# on chopper
docker rm -f droid-client

# the camera bridge terminal on chopper: Ctrl-C; if it was lost:
ssh bb8 'pkill -f m3b_camera_bridge.py || true'

# on chopper
ssh bb8 'docker rm -f droid-nuc 2>/dev/null || true'
```

Verify `bb8` is free before starting `artoo`:

```bash
ssh bb8 'docker ps -a --filter name=droid-nuc --format "{{.Names}}"; pgrep -af "artoo|m3b_camera_bridge" || true; ss -ltn | grep -E "4242|8765" || true'
```

Expected: no container name, no process, no listening port. If port 4242 or
8765 is still open, do not start `artoo`.

### 5.2 Start `artoo` in client-paced mode and preflight [R]

`artoo.toml` must carry the opt-in client-paced setting. The default is
`cadence = "clock"` (the old fixed grid), which is **not** what this session
uses:

```toml
[server]
host = "0.0.0.0"
port = 9090
rate_hz = 15.0
cadence = "client"        # opt-in: the client owns the period; default "clock"
action_timeout_s = 10.0
```

Set it before starting the station. In client mode the station applies the
action on arrival and returns the observation immediately; it does not sleep
to a grid and does not count `late_action`.

Terminal on `bb8`:

```bash
ssh bb8
cd /home/andy/neodroid
.venv/bin/artoo --config artoo.toml 2>&1 | tee /tmp/artoo-next-session.log
```

Wait for `artoo: listening on ws://0.0.0.0:9090 at 15 Hz`. **Restart `artoo`
if it was already running before the Phase 0 sync**: a process started before
the pull still runs the old station code, and would report `joint_target` as
`reconstructed`.

On `chopper`:

```bash
ssh chopper
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.preflight \
  --stack neodroid \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --robot-host 10.42.0.1 --robot-port 9090 \
  --ready-timeout 30
```

Expected:

```text
ok   openpi: 127.0.0.1:8000 metadata keys=...
ok   artoo: 10.42.0.1:9090 ready state=ready rate=15 Hz
versions: {...}
PREFLIGHT OK
```

The preflight does not reset or move the arm.

**Station gate before B1 (go/no-go).** This checks T6 and T3 together: the
station must report the client cadence and declare the ground-truth target.
Run it on `chopper`; it is a read-only handshake and does not move the arm:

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
`cadence` is missing or is `"clock"`, T6 is not merged or `artoo.toml` is
wrong: **stop before B1**. Do not run Phase B in clock mode: the station then
clamps the 27.7 ms source holds, and D1/E1/E2 are not source-paced replays.

### 5.3 B1: fixed-loop neodroid rollouts, 4 × 600 steps [R]

On `chopper`:

```bash
cd /home/andy/m3_policy
for i in 1 2 3 4; do
  read -r -p "B1 run $i: place the block, then press Enter " _
  .venv/bin/python -m m3_policy.neodroid \
    --prompt "put the block in the bowl" \
    --policy-host 127.0.0.1 --policy-port 8000 \
    --robot-host 10.42.0.1 --robot-port 9090 \
    --max-steps 600 \
    --open-loop-horizon 8 \
    --out /home/andy/m3_policy/runs/b1
done
```

Reset the scene as in A1. Expected per run:

```text
neodroid: 600 steps in ... s
wrote /home/andy/m3_policy/runs/b1/neodroid-.../run.json
wrote /home/andy/m3_policy/runs/b1/neodroid-.../steps.csv
```

**What it tests:** the closed-loop A/B at the same loop as A1, with the
station in client-paced mode and the runner owning the period. Expected
cadence is 66.7 ms normal and an ~85 ms inference cycle, i.e. the runner
pattern, not the old clock-mode 85 → 52 pair [R: design §2]. `late_action` is
not counted in client mode; if it appears, the station was not in client mode.
`step_ms` is the station round trip (RTT, ~ms), not the old ~66 ms grid block.

**Go/no-go:** each run completes 600 steps; `hold_prev_ms` median 66.7 ± 2 ms,
not a uniform 88.8; `run.json.robot.joint_target` is `measured` (if it says
`reconstructed`, restart `artoo` as in §5.2 and rebuild the wheel in §3.6).
Joint RMS versus A1 should be 0.02–0.06 rad, and the flange/fingertip reach
numbers should be reported with the clearance (§7.4). The decisive outcome is
whether A1 still reaches; do not call B1 a hover without the video and the
fingertip-to-block clearance.

**Fallback:** `SessionBusy`, `ActionTimeout`, or a hardware fault is a station
problem, not a result. Fix per §6 and rerun the affected run. If `artoo`
cannot start, stop the session with Phase A data only; C1/D1/E1/E2 all need
`artoo`.

### 5.4 Scene for the replays (C1, D1, E1, E2)

The replay does not observe the block or the cameras. The recorded trajectory
did, however, run in a scene. Keep the scene as close as possible to the one
the source was recorded in: for C1/E2 restore the block start pose noted for
that A1 run, and for D1/E1 use the same scene as the old D2 replays. If the
scene cannot be reconstructed, record what you used; a changed obstacle in the
arm path invalidates the D1-vs-D2 comparison and the E1/E2 absolute check.

In client mode the station applies on arrival and returns immediately, so the
replay's own pace sleeps own the period; `late_action` is not counted. If a
`late_action` warning appears in a replay, the station is in clock mode: stop
and redo the §5.2 gate.

### 5.5 C1: replay A1 at the source pace [R]

**What it tests:** the like-for-like replay. A1's command intervals are not
uniform 66.7 ms: they are 66.7 ms on normal holds, about 126.7 ms on the hold
that ends at an `inferred=1` row, and about 22–27 ms on the hold after it.
`--pace source` reconstructs those exact intervals from `t_wall_s +
policy_infer_ms`, so C1 replays at the rate the reference was actually
executed. `--pace fixed` would erase the inference pattern; it is the optional
control, not C1.

On `chopper`, one replay per A1 run:

```bash
cd /home/andy/m3_policy
for src in runs/a1/official-*/steps.csv; do
  .venv/bin/python -m m3_policy.replay \
    --stack neodroid \
    --steps "$src" \
    --out /home/andy/m3_policy/runs/c1 \
    --robot-host 10.42.0.1 --robot-port 9090 \
    --pace source
done
```

Optional control (label the directory `c1-control`; it is not part of the
decision) — one A1 source at a nominal uniform 15 Hz:

```bash
cd /home/andy/m3_policy
.venv/bin/python -m m3_policy.replay \
  --stack neodroid \
  --steps "$(ls -d runs/a1/official-* | head -1)/steps.csv" \
  --out /home/andy/m3_policy/runs/c1-control \
  --robot-host 10.42.0.1 --robot-port 9090 \
  --pace fixed --hold-ms 66.667
```

**Expected:** four `runs/c1/replay-neodroid-*/` directories, each with
`replay_steps.csv` and `replay.json`. `replay.json` must say `"pace":
"source"`, `"track_target": false`, and source-hold min/median/max of about
27 / 66.7 / 126.7 ms [R: reconstruction from `t_wall_s +
policy_infer_ms`]. If it says `pace: "fixed"`, the source had no timing
columns and `--pace source` fell back with a warning: that replay is not C1;
stop and report it.

**Go/no-go:** joint RMS 0.04–0.08 rad and mean |dz| 1–3 cm against the A1
source (§7.5). These are the expected numbers, not a target to beat: the M2b
matched-rate velocity replay already diverged 0.0425 rad RMS = 27.8 % of
motion, so a C1 joint RMS below ~0.04 is surprising and should be checked for
a replay bug [R: analysis §5]. A C1 near the old 15 Hz value (0.076–0.091 rad
[R: diagnosis §1]) means the pacing did not happen.

**Fallback:** if `--pace` is not recognised, the §3.5 gate failed in disguise:
stop; do not use the old fixed replay as C1. If the flag exists but
`replay.json` reports the fixed fallback, check the A1 `steps.csv` has
`policy_infer_ms`. Check that the replay's `hold_prev_ms` clusters match
27/66.7/126.7 ms; if they do not, the source pace was not achieved. If a
replay stops early, read `replay.json.error` and the station warnings, fix per
§6, rerun that source.

### 5.6 D1: replay the old 11.2 Hz A0 runs at the source pace [R]

**What it tests:** the rate contribution. The old official runs executed with
88.8 ms cycle starts (11.2 Hz); they are the A0 files. Replayed at
`--pace source`, the reference's own command intervals are reproduced: the
source holds cluster at **27.7 / 88.9 / 148.7 ms** (one short, six normal, one
long per 8-command chunk; chunk 710.9 ms = 1.333 × 8 × 66.67 ms) [R: design
§0.3]. The old 15 Hz replays (D2, already on disk) are the control.

```bash
cd /home/andy/m3_policy
for src in runs/official-20261208T23*/steps.csv; do
  .venv/bin/python -m m3_policy.replay \
    --stack neodroid \
    --steps "$src" \
    --out /home/andy/m3_policy/runs/d1 \
    --robot-host 10.42.0.1 --robot-port 9090 \
    --pace source
done
```

**Expected:** four replay directories. `replay.json` says `"pace": "source"`
with source-hold min/median/max about **27 / 88.9 / 148.7 ms** (the replay
clips source holds to [1, 500] ms, so `234958Z`'s 905 ms bridge stall becomes a
500 ms hold; report that pair separately, never averaged into D1).
`late_action` is not expected in client mode; if it appears, the station was
not client-paced.

**Go/no-go:** compare with D2 per source run. The prediction is a **6–35 %
(mean ~22 %) reduction** in mean and final |dz|, with a **4–7 cm residual** and
joint RMS 0.06–0.08 rad [R: analysis §3, §5]. This is the pre-registered range:
- > 60 % reduction would overturn the rate model (the rate dominated; re-run
  the model);
- < 10 % means the rate is not the cause, or pacing was not achieved;
- the achieved `hold_prev_ms` clusters must be 27.7 / 88.9 / 148.7 ms for the
  result to count as a source-paced replay. If the station clamps the 27.7 ms
  hold (clock mode), D1 is not source-paced: stop and redo the §5.2 gate.

D2 baseline from the diagnosis [R: diagnosis §1]: mean dz 7.47 / 5.70 / 5.80 /
7.95 cm and final dz 9.94 / 4.80 / 3.26 / 8.16 cm for `234709Z` / `234958Z` /
`235048Z` / `235246Z`.

**Fallback:** a reduction outside 10–60 % is a result about the model, not a
reason to retune: keep the data, run E1/E2 to separate the plant response, and
report the range and the hold clusters. Do not add a z-offset, retune gains,
or scale the action. If the 500 ms-clipped `234958Z` pair is uninterpretable,
record it and report the other three.

### 5.7 E1: absolute-target replay of the old A0 runs [R]

**What it tests:** plant fidelity without the relative-action integrator.
`--track-target` builds `q_d_ref = q_ref + 0.2 * v_ref / max(1, max|v_ref|)`
from each source row and sends `clip((q_d_ref - q_observed) / 0.2, -1, 1)`, so
the station targets the recorded target directly; M2b measured 0.0023 rad RMS
on this recipe [R: diagnosis §3]. E1/E2 are the only experiments that can
reach mrad.

```bash
cd /home/andy/m3_policy
for src in runs/official-20261208T23*/steps.csv; do
  .venv/bin/python -m m3_policy.replay \
    --stack neodroid \
    --steps "$src" \
    --out /home/andy/m3_policy/runs/e1 \
    --robot-host 10.42.0.1 --robot-port 9090 \
    --pace source \
    --track-target
done
```

**Expected:** `replay.json` says `"pace": "source"`, `"track_target": true`,
same source-hold statistics as D1, and the replay actions are not the source
actions (the target law changes the sent velocity), so do not pair E1 to its
source by action stream; `replay.json.source` is authoritative.

**Go/no-go:** joint RMS vs source 0.002–0.005 rad and max |dz| versus the
source 1–2 cm (§7.5) [R: analysis §5]. A joint RMS above 0.01 rad implicates
the state/feedback path; mrad agreement with a cm-scale source offset points
at the target reconstruction or the sampling phase, not the controller.
`trackRMS` is printed for diagnosis only; do not fail on it.

**Fallback:** if `--track-target` is missing, §3.5 failed: stop, do not fake
the recipe with a fixed-pace replay. If the replay saturates (clipped target
on most steps), record the clip fraction; M2b already saw one documented
saturation tick, a large fraction would mean the source action magnitude and
the observed state disagree.

### 5.8 E2: absolute-target replay of A1 at the source pace [R]

**What it tests:** the same absolute-target test at the policy's own
intervals. Together with E1 it separates "controller law is faithful" from
"the period changed".

```bash
cd /home/andy/m3_policy
for src in runs/a1/official-*/steps.csv; do
  .venv/bin/python -m m3_policy.replay \
    --stack neodroid \
    --steps "$src" \
    --out /home/andy/m3_policy/runs/e2 \
    --robot-host 10.42.0.1 --robot-port 9090 \
    --pace source \
    --track-target
done
```

**Expected:** `replay.json` says `"pace": "source"`, `"track_target": true`,
source-hold min/median/max about 27 / 66.7 / 126.7 ms.

**Go/no-go:** same as E1: joint RMS vs source 0.002–0.005 rad, max |dz| 1–2 cm; `trackRMS` is diagnostic.

**Fallback:** same as E1.

## 6. Failure table

| symptom | where | cause | fix |
|---|---|---|---|
| `openpi: ... metadata failed` | preflight | server not up, still loading the checkpoint, or wrong port | wait for the listening line; `ss -ltnp \| grep 8000` on `chopper`; restart terminal 3 |
| `droid-nuc: ... unreachable` | preflight | container not running, arm not in FCI, wrong `parameters.py` | `docker logs --tail 60 droid-nuc`; `ss -ltnp \| grep 4242`; check Desk FCI mode |
| `camera-bridge: ... failed` or `/frame` 503 | preflight | bridge not running, wrong ZED serial, or another process owns the ZEDs | `pkill -f artoo` on `bb8`; rerun the bridge; `ZED_Explorer --all`; check `/tmp/camera-bridge-next-session.log` |
| normal `hold_prev_ms` p90 > 72 ms, or a run much slower than ~45 s | A1 | slow camera bridge (observation is inside the period; one old A0 run was a bridge casualty) | check `curl /health`; restart the bridge; record the run as a bridge outlier |
| `ImportError: pyzed` or `libcuda.so.1` in the official client | client container | the bridge wrapper mount is missing or the image wrapper is used | verify the two `-v` mounts in §4.1; the client uses `--runtime=runc` |
| `ModuleNotFoundError: threepio` | `chopper` | wheel dropped by a `uv run`/sync, or a pull without §3.6 | reinstall per §3.6; run with `.venv/bin/python` |
| `SessionBusy` | neodroid | another client owns the `artoo` session | close the stale client; if none, restart `artoo` (safe stop, then start) |
| `ActionTimeout` | neodroid | an inference round trip exceeded `action_timeout_s` | keep `action_timeout_s = 10.0`; check openpi load and the network; retry that run |
| station gate: `spec["cadence"]` missing or `"clock"` | Phase B preflight | T6 not merged, or `artoo.toml` is not in client mode | **stop before B1**; merge T6 / fix the `[server] cadence = "client"` key; do not run Phase B in clock mode |
| `late_action` appears in B1 or a replay | Phase B | station is not in client mode (client mode does not count it) | stop; redo the §5.2 gate and restart `artoo` from the merged code |
| `hold_prev_ms` median 88.8 ms, uniform | A1 | the old loop is still in the container | check the §3.5/§4.2 gate and the container mount; recreate `droid-client`; rerun A1 |
| unknown option `--pace` / `--hold-ms` / `--track-target` | `chopper` | T2 is not on this checkout | **stop**; report; do not run the old 15 Hz replay and call it like-for-like |
| `joint_target_*` all `nan`, `run.json.robot.joint_target = reconstructed` | B1/E1/E2 | T3 not on `bb8`, or the wheel was not rebuilt | merge T3; rebuild the wheels per §3.6; restart `artoo` per §5.2 |
| D0 mean or final \|dz\| ≥ 1 cm | D0 | the source-hold reconstruction or the replay tool is wrong | stop; fix before D1; do not report D1 from that state |
| `replay stopped early: ...` | replays | station/policy fault, or a bad source row | read `replay.json.error` and `replay_steps.csv`; fix per §6; rerun that source |
| `git pull --ff-only` fails | Phase 0 | the bench checkout has local commits or changes | stop; report the hashes; do not reset the bench checkout |

## 7. Data return and analysis

### 7.1 Copy the run directories back

On the laptop:

```bash
mkdir -p /Users/andywang/Projects/control-workspace/investigation/next-session-data/runs \
         /Users/andywang/Projects/control-workspace/investigation/next-session-data/session
for d in a1 d0 b1 c1 d1 e1 e2; do
  rsync -a "chopper:/home/andy/m3_policy/runs/$d/" \
    "/Users/andywang/Projects/control-workspace/investigation/next-session-data/runs/$d/"
done
rsync -a chopper:/home/andy/m3_policy/runs/next-session/ \
  /Users/andywang/Projects/control-workspace/investigation/next-session-data/session/
```

Keep the layout `next-session-data/runs/<id>/<run>/` so `replay.json.source`
(`runs/...`) resolves. The old A0 and D2 runs stay in the laptop's
`m3_policy/runs/`; §7.5 reads them from there. Do not use `--delete`.

The official runs are written by the container as root. If the copy reports
permission errors, fix ownership on `chopper` first and retry:

```bash
ssh chopper 'sudo chown -R andy:andy /home/andy/m3_policy/runs/a1 /home/andy/m3_policy/runs/d0 /home/andy/m3_policy/runs/c1'
```

### 7.2 What else to bring back, besides the run directories

- `runs/next-session/log.md` and `runs/next-session/provenance.txt`;
- the terminal logs:

  ```bash
  cd /Users/andywang/Projects/control-workspace
  scp bb8:/tmp/artoo-next-session.log \
      bb8:/tmp/camera-bridge-next-session.log \
      investigation/next-session-data/session/
  scp chopper:/tmp/openpi-next-session.log \
      investigation/next-session-data/session/
  ```

- the scene notes: block start pose per run, block-top z and xy (measured once
  per run), bowl position, ZED mount positions, and any scene change between
  runs;
- the run outcome table (fill it in as the session runs). The reach/hover call
  needs the video and the fingertip-to-block-top clearance, not just the FK z:

| run | start block pose | block top z (cm) | reached? (video) | flange min z (cm) | fingertip min z (cm) | clearance (cm) | notes |
|---|---|---|---|---|---|---|---|
| A1-1 | | | | | | | |
| A1-2 | | | | | | | |
| A1-3 | | | | | | | |
| A1-4 | | | | | | | |
| B1-1 | | | | | | | |
| B1-2 | | | | | | | |
| B1-3 | | | | | | | |
| B1-4 | | | | | | | |

D0 and the replays need the offset numbers from §7.5, not this table.

Prompt is constant: `put the block in the bowl`.

### 7.3 Cadence (A1 and B1)

On the laptop, after the copy:

```bash
python3 - <<'PY'
import csv, glob, statistics

DATA = '/Users/andywang/Projects/control-workspace/investigation/next-session-data/runs'

for tag in ('a1', 'b1'):
    pattern = 'official-*' if tag == 'a1' else 'neodroid-*'
    for path in sorted(glob.glob(f'{DATA}/{tag}/{pattern}/steps.csv')):
        rows = list(csv.DictReader(open(path, newline='')))
        holds = [float(r['hold_prev_ms']) for r in rows if float(r['hold_prev_ms']) >= 0]
        infer = [float(r['hold_prev_ms']) for r in rows if int(r['inferred'])]
        infer_med = statistics.median(infer) if infer else float('nan')
        late = sum(1 for r in rows if 'late_action' in r['warnings'])
        print(f'{tag} {path.split("/")[-2]}: n={len(rows)} '
              f'median {statistics.median(holds):.1f} ms '
              f'inference median {infer_med:.1f} ms late_action {late}')
PY
```

The command below reproduces the old-run reference values:

```bash
python3 - <<'PY'
import csv, glob, statistics

OLD = '/Users/andywang/Projects/control-workspace/m3_policy/runs'

for pattern in ('official-*', 'neodroid-*'):
    for path in sorted(glob.glob(f'{OLD}/{pattern}/steps.csv')):
        rows = list(csv.DictReader(open(path, newline='')))
        t = [float(r['t_wall_s']) for r in rows]
        holds = [(b - a) * 1000.0 for a, b in zip(t, t[1:])]
        # D1/E1 source pace: command time = t_wall_s + policy_infer_ms.
        c = [float(r['t_wall_s']) + float(r['policy_infer_ms']) / 1000.0 for r in rows]
        source_holds = [(b - a) * 1000.0 for a, b in zip(c, c[1:])]
        late = sum(1 for r in rows if 'late_action' in r['warnings'])
        print(f'{path.split("/")[-2]}: n={len(rows)} t_wall median '
              f'{statistics.median(holds):.1f} ms source-hold min/median/max '
              f'{min(source_holds):.1f}/{statistics.median(source_holds):.1f}/'
              f'{max(source_holds):.1f} ms late_action {late}')
PY
```

Reference values from the old runs (the command below recomputes the
min/median/max in this workspace) [V]. The old official `t_wall_s` interval is
88.5–88.8 ms and its source holds cluster at **27.7 / 88.9 / 148.7 ms**
(min/max 25/152; the `234958Z` run also shows the 905.3 ms bridge stall)
[R: analysis §1, §2]; the old neodroid `t_wall_s` interval is 65.8–66.5 ms with
the inference row at **85.2 ms** and the next at **52.4 ms**, and 50
`late_action` rows per 400 steps [R: analysis §1, §2].
These are reference numbers, not criteria; the criteria are in §1. The
offline analysis and the model's falsifiers are in
`investigation/analysis/next-session-analysis.md`; read it before judging a
result that lands outside these ranges.

### 7.4 Reach: A1 vs B1 (flange and fingertip z)

On the laptop, with the m3_policy venv (numpy), the explainer FK, and the
analysis helpers:

```bash
cd /Users/andywang/Projects/control-workspace
PYTHONPATH=investigation/explainer/tools:investigation/analysis \
  m3_policy/.venv/bin/python - <<'PY'
import csv, glob
import numpy as np
import analyze_next_session as A

DATA = 'investigation/next-session-data/runs'
JOINT = [f'joint_{i}' for i in range(7)]

def load_q(path):
    with open(path, newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    return np.array([[float(r[c]) for c in JOINT] for r in rows])

for tag in ('a1', 'b1'):
    for path in sorted(glob.glob(f'{DATA}/{tag}/*/steps.csv')):
        h = A.hover({'q': load_q(path)})
        print(f'{tag} {path.split("/")[-2]}: '
              f'flange z min/final/mean '
              f'{h["flange_min_z"] * 100:.1f}/{h["flange_final_z"] * 100:.1f}/'
              f'{h["flange_mean_z"] * 100:.1f} cm  '
              f'tip z min/final/mean '
              f'{h["tip_min_z"] * 100:.1f}/{h["tip_final_z"] * 100:.1f}/'
              f'{h["tip_mean_z"] * 100:.1f} cm')
PY
```

`A.hover` uses `panda_fk.flange_position` for the hand mount plus the fingertip
centre at `flange + R_hand · [0, 0, 0.1034] m` (the Panda hand length used in
`investigation/analysis/next-session-analysis.md` §4). The fingertip estimate
carries a ±5 mm calibration and hand-geometry error, and the centre is ~1 cm
above the lowest finger point; do not present it as a measured contact point.

**Clearance and the reach/hover call.** For each A1/B1 run, subtract the
block-top z logged in §7.2 from the fingertip minimum z:
`clearance = tip_min_z − block_top_z`. Apply the pre-registered call from §1
to the video plus this clearance, not to the minimum z alone. Report the FK
table *and* the clearance; the old traces differ by ≤ 2.7 cm in these metrics
with overlapping ranges, so FK alone is not a hover measurement [R: analysis
§4]. The expected ranges and what would falsify the prediction are in
`investigation/analysis/next-session-analysis.md` §5.

### 7.5 Replay comparisons (D0, C1, D1, E1, E2) and the D1 reduction

On the laptop. `replay.json.source` is authoritative, so E1/E2 (whose sent
actions differ from the source) pair correctly without action matching.
D2 is recomputed from the old replays in `m3_policy/runs/`. The D1 output also
prints the achieved hold clusters; D1 only counts as a source-paced replay if
they are 27.7 / 88.9 / 148.7 ms.

```bash
cd /Users/andywang/Projects/control-workspace
PYTHONPATH=investigation/explainer/tools m3_policy/.venv/bin/python - <<'PY'
import csv, glob, json, os
import numpy as np
from panda_fk import flange_position

DATA = 'investigation/next-session-data'
OLD = '/Users/andywang/Projects/control-workspace/m3_policy'
JOINT = [f'joint_{i}' for i in range(7)]
TARGET = [f'joint_target_{i}' for i in range(7)]

def read(path):
    with open(path, newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))

def load(path):
    return np.array([[float(r[c]) for c in JOINT] for r in read(path)])

def resolve(source):
    for root in (DATA, OLD):
        path = os.path.join(root, source)
        if os.path.exists(path):
            return path
    raise SystemExit(f'missing source {source}; copy the runs first')

def compare(source, replay):
    qs, qr = load(source), load(replay)
    n = min(len(qs), len(qr))
    joint_rms = float(np.sqrt(np.mean((qr[:n] - qs[:n]) ** 2)))
    ps = np.array([flange_position(row) for row in qs[:n]])
    pr = np.array([flange_position(row) for row in qr[:n]])
    dz = (pr - ps)[:, 2] * 100.0
    return (joint_rms, float(np.abs(dz).mean()), float(dz.mean()),
            float(dz[-1]), float(np.abs(dz).max()))

def tracking_rms(replay):
    rows = read(replay)
    q = np.array([[float(r[c]) for c in JOINT] for r in rows])
    target = np.array([[float(r[c]) for c in TARGET] for r in rows])
    n = min(len(q) - 1, len(target))
    return float(np.sqrt(np.mean((q[1:n + 1] - target[:n]) ** 2)))

def hold_clusters(replay):
    rows = read(replay)
    holds = [float(r['hold_prev_ms']) for r in rows if float(r['hold_prev_ms']) >= 0]
    def med(values):
        return float(np.median(values)) if values else float('nan')
    short = med([h for h in holds if h < 50.0])
    normal = med([h for h in holds if 50.0 <= h <= 120.0])
    long_ = med([h for h in holds if h > 120.0])
    return short, normal, long_

print('== D0, C1, E1, E2 versus source ==')
for tag in ('d0', 'c1', 'e1', 'e2'):
    pattern = 'replay-official-*' if tag == 'd0' else 'replay-neodroid-*'
    for meta_path in sorted(glob.glob(f'{DATA}/runs/{tag}/{pattern}/replay.json')):
        meta = json.load(open(meta_path, encoding='utf-8'))
        if meta.get('error') is not None:
            print(f'{tag} {meta_path}: skipped, error={meta["error"]}')
            continue
        replay = meta_path.replace('replay.json', 'replay_steps.csv')
        source = resolve(meta['source'])
        joint_rms, mean_abs, mean, final, max_abs = compare(source, replay)
        track = tracking_rms(replay) if tag in ('e1', 'e2') else float('nan')
        print(f'{tag} {os.path.basename(os.path.dirname(replay))} '
              f'(source {os.path.basename(os.path.dirname(source))}): '
              f'pace={meta.get("pace")} target={meta.get("track_target")} '
              f'jointRMS={joint_rms:.4f} rad mean|dz|={mean_abs:.2f} cm '
              f'max|dz|={max_abs:.2f} cm final dz={final:+.2f} cm '
              f'trackRMS={track:.4f} rad')

print('== D1 versus D2 (same source run) ==')
d2 = {}
for meta_path in sorted(glob.glob(f'{OLD}/runs/replay-neodroid-*/replay.json')):
    meta = json.load(open(meta_path, encoding='utf-8'))
    source = os.path.join(OLD, meta['source'])
    if not os.path.exists(source):
        continue
    replay = meta_path.replace('replay.json', 'replay_steps.csv')
    d2[os.path.basename(os.path.dirname(source))] = compare(source, replay)

for meta_path in sorted(glob.glob(f'{DATA}/runs/d1/replay-neodroid-*/replay.json')):
    meta = json.load(open(meta_path, encoding='utf-8'))
    if meta.get('error') is not None:
        print(f'd1 {meta_path}: skipped, error={meta["error"]}')
        continue
    replay = meta_path.replace('replay.json', 'replay_steps.csv')
    source = resolve(meta['source'])
    name = os.path.basename(os.path.dirname(source))
    if name not in d2:
        print(f'd1 {name}: no D2 baseline found')
        continue
    new = compare(source, replay)
    old = d2[name]
    reduction = 1.0 - new[1] / old[1] if old[1] else float('nan')
    short, normal, long_ = hold_clusters(replay)
    print(f'd1 {name}: pace={meta.get("pace")} '
          f'mean|dz| {new[1]:.2f} -> {old[1]:.2f} cm '
          f'(reduction {reduction * 100:.0f}%), jointRMS {new[0]:.4f} rad, '
          f'final dz {new[3]:+.2f} -> {old[3]:+.2f} cm, '
          f'hold clusters {short:.1f}/{normal:.1f}/{long_:.1f} ms')
PY
```

Read it against the criteria in §1. D0 should show `mean|dz| < 1 cm` and a
small joint RMS (same plant); a large D0 means the pacing reconstruction or the
replay tool is wrong, and D1 must not be interpreted. D1 is expected to reduce
mean/final |dz| by 6–35 % (mean ~22 %), not by 60 %; its hold clusters must be
27.7 / 88.9 / 148.7 ms. E1/E2 joint RMS vs source is expected at 0.002–0.005 rad; `trackRMS` is a diagnostic.
The D2 numbers are the rows labeled `replay-neodroid-20261209T00*`, all at the
old 15 Hz clock. Skip any replay whose `replay.json.error` is not `null`; a
partial trace makes the comparison meaningless. The expected ranges, the
model, and its falsifiers are in
`investigation/analysis/next-session-analysis.md` §5–§6.

## 8. Teardown and one-arm-owner cleanup

At the end, stop the arm owner first, then the policy server.

```bash
# Phase B: stop artoo. Prefer Ctrl-C in its terminal.
# If the terminal was lost:
ssh bb8 'pkill -INT -f "artoo --config artoo.toml" || true'

# openpi: Ctrl-C in terminal 3 on chopper.

# Phase A leftovers, if the session stopped there:
# on chopper
docker rm -f droid-client
# on chopper (stops the bridge on bb8)
ssh bb8 'pkill -f m3b_camera_bridge.py || true'
# on chopper
ssh bb8 'docker rm -f droid-nuc 2>/dev/null || true'
```

Verify the bench is free:

```bash
ssh bb8 'pgrep -af "artoo|m3b_camera_bridge" || true; docker ps -a --filter name=droid-nuc --format "{{.Names}} {{.Status}}"; ss -ltn | grep -E "4242|8765|9090" || true'

ssh chopper 'docker ps -a --filter name=droid-client --format "{{.Names}} {{.Status}}"; ss -ltnp | grep 8000 || true'
```

Expected: no arm process, no camera bridge, no DROID container, no listening
port. Check Desk: no errors and the arm in a safe pose. The e-stop stays
within reach until the arm is confirmed safe. Remove the copied bridge:

```bash
ssh bb8 'rm -f /tmp/m3b_camera_bridge.py'
```

Leave `runs/` in place until §7.1 has copied every directory; the runs are the
session's evidence.

## 9. Do not do

- No z-offset, no gain retune, no action scaling, no "make the arm faster".
  The design forbids all three (design §6).
- No protocol break: `observation/joint_target` and `cadence` are additive;
  the API version stays 1.0.
- Do not run Phase B with the station in clock mode. The client cadence is
  opt-in for this session; clock mode clamps the 27.7 ms source holds and makes
  D1/E1/E2 not source-paced.
- Do not run the old fixed 15 Hz replay and present it as C1 or D1. It is D2,
  the control.
- Do not start `artoo` while `droid-nuc` or the camera bridge is up, and do
  not start the official stack while `artoo` is up.
- Do not delete the old A0 or D2 runs. They are the comparison.
- Do not edit, merge, or push on the bench checkouts. If a fix is needed there,
  stop and report it.
- Do not call A1/B1 "reach" or "hover" without the video and the
  fingertip-to-block-top clearance from §7.4. Do not describe the 5–10 cm
  replay offset as a policy hover: the old policy traces differ by ≤ 2.7 cm in
  FK z.

## Appendix: how this runbook resolves the open points in the design

1. **C1/E2 pace mode.** The experiment matrix uses `--pace source` for C1/E2:
   A1's command intervals are not uniform (66.7 / 126.7 / ~22–27 ms) and only
   `source` replays them. `--pace fixed` is kept as a labelled optional
   control, not the like-for-like mode.
2. **E1/E2 metric.** Resolved: the pass/fail is the M2b joints-vs-source
   comparator (`q_replay - q_source`, 0.002–0.005 rad), because E1/E2 ask
   whether both plants track the same absolute-target stream. `trackRMS`
   (`q_realized - joint_target` at the same observation, row `k+1` versus row
   `k`'s backfilled target) is printed as a diagnostic; the target step is
   0.2 rad and the impedance does not reach it in one tick, so it has no mrad
   threshold.
3. **B1 vs A1 reach/hover.** The design requires the call from the video plus
   the fingertip-to-block-top clearance and states that FK alone does not
   support a 5–10 cm hover. The runbook pre-registers that call in §1 and logs
   the block top and fingertip z in §7.2/§7.4.
4. **`--pace source` for new recordings.** The frozen reconstruction is
   `t_wall_s + policy_infer_ms`, clipped to [1, 500] ms. New A1 recordings also
   carry `t_apply_s`/`hold_prev_ms`; if the implementation prefers those for
   new sources, the reconstructed C1/E2 intervals should agree to within
   observe-time jitter. `replay.json`'s source-hold min/median/max is the
   check, and the replay `hold_prev_ms` clusters are the achieved check.
5. **`hold_prev_ms` and inference.** `hold_prev_ms` is the hold of the
   *previous* command, so the long hold (~126.7 ms for A1, ~148.7 ms for A0)
   appears on the `inferred=1` row and the short hold (~22–27 ms) on the next
   row. Compare like with like when reading the histogram.
6. **D0 scope.** The design says "2 runs, 400 steps" and does not name the
   sources. This runbook uses the two A0 runs that are already 400 steps
   (`235048Z`, `235246Z`), which also avoids `234958Z`'s 905 ms bridge stall.
7. **D1 expectation.** The pre-registered 6–35 % (mean ~22 %) reduction comes
   from the offline plant model, not from the earlier 60 %. A
   > 60 % reduction is recorded as a model failure, not a success to chase.
