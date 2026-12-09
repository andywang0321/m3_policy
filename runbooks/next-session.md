# Next hardware session: fixed loop and pace-controlled replay

Status: plan for the next `bb8`/`chopper` bench session. Written 2026-12-08
against `investigation/next-session-design.md` (experiment matrix §2, frozen
interface §3, success criteria §4, decision tree §5) and
`investigation/droid-replay-drift-diagnosis.md`.

This is the single procedure for the session. It uses the two stack runbooks
([official](official.md), [neodroid](neodroid.md)) for setup detail and only
restates what the session needs.

**Marks.** Numbers marked **[R]** are quoted from the design or the diagnosis
and were not measured for this runbook. Numbers marked **[V]** were recomputed
from the copies of the old runs in this workspace; the command is in §7.
Commands marked **[R]** use the new loop or the new replay flags, which are
**not in this worktree yet**; see the next section.

## Goal: two decisions in one session

1. **Replay (plant diagnostic).** Does pacing the replay to the recording's
   command intervals remove the 5–10 cm offset (D1), and does an
   absolute-target replay track to mrad (E1/E2)?
2. **Policy (the product question).** At openpi's cadence, does the official
   stack still reach the block (A1), and does neodroid still hover (B1)? If
   the official reference starts hovering too, the old "reach" was the
   over-hold.

| ID | stack | experiment | what it decides |
|---|---|---|---|
| **A1** | official | fixed-loop policy, 4 runs × 600 steps | the reference at openpi cadence |
| **B1** | neodroid | fixed-loop policy, 4 runs × 600 steps | closed-loop A/B at the same loop |
| **C1** | neodroid | replay A1 at `--pace source` | like-for-like replay at A1's own intervals |
| **D1** | neodroid | replay old A0 at `--pace source` | was the 5–10 cm offset the rate mismatch? |
| **E1** | neodroid | replay old A0 at `--track-target --pace source` | absolute-target plant fidelity |
| **E2** | neodroid | replay A1 at `--track-target --pace source` | same, at the policy's exact intervals |

`A0` = the four old runs on disk: `official-20261208T234709Z`,
`official-20261208T234958Z`, `official-20261208T235048Z`,
`official-20261208T235246Z`. `D2` = the old 15 Hz replays
(`runs/replay-neodroid-20261209T00*`); they need no rerun and are the control
for D1. `--pace fixed` is an optional control only, not the like-for-like mode.

## Code state: the loop fix and replay flags are merged branches

The loop fix (T1) is on m3_policy `feat/openpi-loop`; the replay pacing and
`--track-target` (T2) is on m3_policy `feat/replay-pace`, built on T1; the
station `observation/joint_target` change (T3) is on neodroid
`feat/joint-target-log`. The lead merges all three into `main` before the
session and verifies the flags. This runbook was written in the
`docs/next-session` worktree, which does **not** contain that code.

Consequences for the operator:

- Treat every `[R]` command as unverified until §3.5 passes on `chopper`.
- If the §3.5 gate fails, **stop**. Do not run the old fixed 15 Hz replay and
  present it as D1/C1; that measurement is the control D2, not a replay at the
  source's rate.
- The old 88.8 ms cadence and the old fixed 15 Hz replay are the artefacts
  this session exists to remove, not fallbacks.

## 1. Decision tree: what each result means

Pre-register **before A1** what counts as "reaches" and "hovers". The design
fixes no threshold for either, and the flange is not the fingertip, so a
block-height threshold is only a sanity check. Suggested entry in the session
log: "reach = the minimum base-frame flange z falls at least X cm below the
start flange z and stays there for 20 steps; hover = the minimum is within
Y cm of the start". Choose X and Y from the old A0 and neodroid traces before
the first rollout, and record the block-centre height as a scene note. The
call is not post hoc.

| observation | meaning | next step |
|---|---|---|
| A1 reaches, B1 hovers | cadence is not the policy cause | compare the observation path (camera bridge vs direct ZED) and the gripper path, then the 1 kHz state path. Record the reach numbers that support "hovers". |
| A1 hovers like B1 | the old reach was the 88.8 ms over-hold; the policy is the limitation; the cadence fix removes the apparent stack difference | report the A1/B1 reach table. No retune. |
| D1 collapses: mean and final \|dz\| at least 60 % below D2 | the replay offset was the rate mismatch | the residual gap is the plant difference measured by C1/E1/E2 |
| D1 does not collapse | the rate mismatch alone does not explain the offset | keep the data; E1/E2 still separate the controller law from the plant; report "rate not sufficient". Do not add a z-offset or retune a gain. |
| E1/E2 track to ~mrad | the controller law is faithful at matched targets; the old drift was the open-loop relative-action integrator | report C1/D1/E1/E2 together |
| E1/E2 drift cm-scale | the state/feedback path is genuinely different from Polymetis | record the 1 kHz franky loop (`q_d`, `dq_est`, `tau_d`) and A/B it against Polymetis. Do not apply an offset or a gain change. |

The design tree does not cover "A1 reaches and B1 reaches" or "A1 hovers and
B1 reaches". If either happens, record the numbers and report it; do not force
a story onto it.

### Success criteria (write these into the session log first)

| ID | criterion |
|---|---|
| A1 cadence | `hold_prev_ms` median 66.7 ± 2 ms; inference rows > 80 ms; not a uniform 88.8 ms |
| C1 | joint RMS < 0.02 rad; mean \|dz\| < 2 cm (the old 15 Hz replay differed by 0.076–0.091 rad [R: diagnosis §1]) |
| D1 vs D2 | mean and final absolute dz reduced by at least 60 % versus the D2 replay of the same source run |
| E1/E2 | joint RMS against the source trajectory < 0.01 rad; max \|dz\| < 2 cm (M2b absolute-target: 0.0023 rad RMS [R: diagnosis §3]) |
| B1 vs A1 | report `min`/`final` flange z from FK for both; the decisive number is whether A1 still reaches at the fixed cadence |

Joint RMS here is the M2b comparator: over paired steps and the seven joints,
RMS of `q_replay - q_source`. Flange positions come from
`investigation/explainer/tools/panda_fk.py` (§7).

## 2. Topology and the one-arm-owner order

| machine | address | owns | runs |
|---|---|---|---|
| laptop | this workspace; `ssh chopper`, `ssh bb8` | nothing real time | git, analysis, copying data back |
| `chopper` | `10.42.0.2` | no hardware | openpi server `:8000`; m3_policy repo and `.venv`; the DROID client container |
| `bb8` | `10.42.0.1` | the arm at `172.16.0.2`, the Robotiq, both ZEDs | exactly one of: `droid-nuc` (`:4242`) plus camera bridge (`:8765`), **or** `artoo` (`:9090`) |

One arm owner at a time. The two allowed states on `bb8` are:

- **Phase A (official):** `droid-nuc` owns the arm and gripper; the camera
  bridge owns the ZEDs; the client container on `chopper` drives the NUC.
- **Phase B (neodroid):** `artoo` owns the arm, gripper, and both ZEDs.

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
5. preflight official; A1 (4 runs);
6. remove the client container, stop the camera bridge, remove `droid-nuc`;
7. verify `bb8` owns no arm and no ZED (commands in §5.1);
8. start `artoo` on `bb8`; preflight neodroid;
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
| laptop | `~/Projects/control-workspace/m3_policy` (main worktree) | the merged `main` |
| laptop | `~/Projects/control-workspace/neodroid` (main worktree) | the merged `main` |
| `chopper` | `/home/andy/m3_policy` | the same merged `main`; `.venv` with `threepio` |
| `bb8` | `/home/andy/neodroid` | the same merged `main`; `.venv` with `artoo`, franky, `pyrobotiqgripper` |

`bb8` does not run m3_policy. The only m3_policy file it needs is
`bb8/camera_bridge.py`, copied to `/tmp` in step 2.

### 3.2 Preferred: push from the laptop, pull on each machine

On the laptop, confirm the merge is on `origin/main` (the lead does the merge):

```bash
git -C /Users/andywang/Projects/control-workspace/m3_policy fetch origin
git -C /Users/andywang/Projects/control-workspace/m3_policy log --oneline -1 origin/main
git -C /Users/andywang/Projects/control-workspace/m3_policy rev-parse --short origin/main
git -C /Users/andywang/Projects/control-workspace/neodroid fetch origin
git -C /Users/andywang/Projects/control-workspace/neodroid rev-parse --short origin/main
```

If the laptop has the merge but `origin/main` does not, push it (do not force):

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

The loop, replay, and station commits were built on the laptop. If `git push`
fails (no credential, no network, or the branch is only local), the pull above
cannot work either. The fallback is a file copy, which **loses the commit
identity**:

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
log and mark the run provenance "rsync from laptop".

### 3.5 Gate before any motion (go/no-go) [R]

Run these on `chopper`. If the loop flag or the CSV column is missing, the
merge is not on this checkout: **stop**.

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

Expected: at least one match in `artoo`. If it is missing, the station branch
is not on `bb8`: `artoo` will report `joint_target` as `reconstructed`, and
E1/E2 lose the ground-truth target. Record that as a deviation; do not edit
the bench checkout.

The client container mounts the same `/home/andy/m3_policy`, so once the host
has the code, the container has it. Verify it again inside the container in
§4.2.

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
- pre-registered reach threshold:
- pre-registered hover threshold:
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
mkdir -p /home/andy/m3_policy/runs/a1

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

**What it tests:** the official reference at openpi's cadence — a normal 66.7 ms
command hold, an overrun when the chunk is spent, and the policy closed loop on
the DROID station.

Inside the container, from `/m3_policy`:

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
Check that each `result.json` has `"error": null` and 600 steps:

```bash
ls /home/andy/m3_policy/runs/a1/
cat /home/andy/m3_policy/runs/a1/official-*/result.json
head -3 /home/andy/m3_policy/runs/a1/official-*/steps.csv
```

### 4.4 A1 go/no-go: cadence, and the histogram [R]

Run on the `chopper` host (stdlib only). It reads only the A1 directory, so
the old A0 runs cannot contaminate the statistic:

```bash
python3 - <<'PY'
import csv, glob, statistics

for path in sorted(glob.glob('/home/andy/m3_policy/runs/a1/official-*/steps.csv')):
    rows = list(csv.DictReader(open(path, newline='')))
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
    print(f'{path.split("/")[-2]}: n={len(rows)}')
    print(f'  hold median {statistics.median(holds):.1f} ms  '
          f'IQR {ordered[len(ordered) // 4]:.1f}-{ordered[3 * len(ordered) // 4]:.1f}')
    print(f'  normal median {normal_med:.1f} ms')
    print(f'  inference rows > 80 ms: {sum(h > 80 for h in infer)}/{len(infer)} '
          f'(median {infer_med:.1f} ms)')
    print(f'  holds in the uniform 87-90 ms band: {band}/{len(holds)}')
    print('  histogram ' + ' '.join(f'{k}-{k + 10}:{buckets[k]}' for k in sorted(buckets)))
PY
```

**Go:** every run has a `hold_prev_ms` median of 66.7 ± 2 ms, inference rows
above 80 ms (the openpi pattern is about 126.7 ms on the hold that ends at an
`inferred=1` row [R: design §2]), and few holds in the 87–90 ms band.
A normal iteration is 66.7 ms; the 126.7 ms hold is the cycle that ran
inference; the following hold is short (~27 ms) because the overrun shifted
the phase. That short hold is the loop working, not the station truncating an
action.

**No-go:** a uniform 88.8 ms median means the old loop is still running (the
adapter slept and observed after the paced period). Stop; check the §3.5
`--help`/header gate and the container mount, recreate the container, and
rerun A1. Do not run B1 against an invalid A1; the comparison needs both
references at the same loop.

### 4.5 A1 fallback

- If a run stops with a policy or NUC error, record `result.json`, fix the
  service, and rerun that run. Four completed 600-step runs are required.
- If the cadence check fails, stop the session at Phase A and report the
  histogram and commit hashes. Phase A alone still answers "the old reference
  was an adapter artifact" only if the fix is present; a failing gate means it
  is not.
- Do not adjust the scene, prompt, horizon, or stack flags to get a "better"
  run.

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

### 5.2 Start `artoo` and preflight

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

**What it tests:** the closed-loop A/B at the same loop as A1. The station
keeps its fixed 15 Hz grid, so a normal hold is ~66 ms (measured old neodroid
policy runs: median 65.8–66.5 ms [V: §7.3]) with a ±10–15 ms phase slip; the
station does not truncate the action to a few milliseconds. `late_action`
warnings on inference steps are expected (old runs: 50 late of 400 steps,
one inference per 8 steps; on 600 steps expect about 75).

**Go/no-go:** each run completes 600 steps; `hold_prev_ms` median is ~66 ms,
not 88.8; `run.json.robot.joint_target` is `measured` (if it says
`reconstructed`, restart `artoo` as in §5.2). Then compare B1 and A1 reach
numbers in §7.4. The decisive outcome is whether A1 still reaches; do not call
B1 a hover without the flange numbers.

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

### 5.5 C1: replay A1 at the source pace [R]

**What it tests:** the like-for-like replay. A1's command intervals are not
uniform 66.7 ms: they are 66.7 ms on normal holds, about 126.7 ms on the hold
that ends at an `inferred=1` row, and about 27 ms on the hold after it.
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
27 / 66.7 / 126.7 ms. If it says `pace: "fixed"`, the source had no timing
columns and `--pace source` fell back with a warning: that replay is not C1;
stop and report it.

**Go/no-go:** joint RMS < 0.02 rad and mean |dz| < 2 cm against the A1 source
(§7.5). Old relative replay at the mismatched clock differed by
0.076–0.091 rad [R: diagnosis §1]; a C1 near that value means the replay is
not like-for-like.

**Fallback:** if `--pace` is not recognised, the §3.5 gate failed in disguise:
stop; do not use the old fixed replay as C1. If the flag exists but
`replay.json` reports the fixed fallback, check the A1 `steps.csv` has
`policy_infer_ms`. If a replay stops early, read `replay.json.error` and the
station warnings, fix per §6, rerun that source.

### 5.6 D1: replay the old 11.2 Hz A0 runs at the source pace [R]

**What it tests:** the rate confound. The old official runs executed with
88.8 ms cycle starts (11.2 Hz); they are the A0 files. Replayed at
`--pace source`, the reference's own command intervals are reproduced: about
88.8 ms normal, about 148.8 ms on the hold that ends at an inference row, and
about 28.8 ms after it [R: design §2]. The old 15 Hz replays (D2, already on disk) are the
control.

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
with source-hold median about 88.8 ms, min about 25 ms, and max about 152 ms
[V: recomputed from the four A0 files; §7.3].
One A0 run (`official-20261208T234958Z`) contains two operator/bench gaps of
about 740 ms and 905 ms; the replay reproduces them, so its `source-hold max`
is ~905 ms. Record it. Expect `late_action` warnings on most steps: a 15 Hz
station asked to hold for 88.8 ms is late by design. That is the point of D1,
not a failure.

**Go/no-go:** compare with D2 per source run: mean and final |dz| must drop by
at least 60 % (§7.5). D2 baseline from the diagnosis [R: diagnosis §1]:
mean dz 7.47 / 5.70 / 5.80 / 7.95 cm and final dz 9.94 / 4.80 / 3.26 / 8.16 cm
for `234709Z` / `234958Z` / `235048Z` / `235246Z`.

**Fallback:** if the reduction is under 60 %, the rate mismatch is not the
whole story; keep the data, run E1/E2 to separate the plant response, and
report "rate not sufficient". Do not add a z-offset, retune gains, or scale
the action. If the 905 ms gap makes the `234958Z` pair uninterpretable, record
it and report the other three.

### 5.7 E1: absolute-target replay of the old A0 runs [R]

**What it tests:** plant fidelity without the relative-action integrator.
`--track-target` builds `q_d_ref = q_ref + 0.2 * v_ref / max(1, max|v_ref|)`
from each source row and sends `clip((q_d_ref - q_observed) / 0.2, -1, 1)`, so
the station targets the recorded target directly; M2b measured 0.0023 rad RMS
on this recipe [R: diagnosis §3].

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

**Go/no-go:** joint RMS against the source trajectory < 0.01 rad and max |dz|
< 2 cm (§7.5). A cm-scale drift means the state/feedback path is genuinely
different; go to the 1 kHz franky recording in the decision tree.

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

**Go/no-go:** same as E1: joint RMS < 0.01 rad, max |dz| < 2 cm.

**Fallback:** same as E1.

## 6. Failure table

| symptom | where | cause | fix |
|---|---|---|---|
| `openpi: ... metadata failed` | preflight | server not up, still loading the checkpoint, or wrong port | wait for the listening line; `ss -ltnp \| grep 8000` on `chopper`; restart terminal 3 |
| `droid-nuc: ... unreachable` | preflight | container not running, arm not in FCI, wrong `parameters.py` | `docker logs --tail 60 droid-nuc`; `ss -ltnp \| grep 4242`; check Desk FCI mode |
| `camera-bridge: ... failed` or `/frame` 503 | preflight | bridge not running, wrong ZED serial, or another process owns the ZEDs | `pkill -f artoo` on `bb8`; rerun the bridge; `ZED_Explorer --all`; check `/tmp/camera-bridge-next-session.log` |
| `ImportError: pyzed` or `libcuda.so.1` in the official client | client container | the bridge wrapper mount is missing or the image wrapper is used | verify the two `-v` mounts in §4.1; the client uses `--runtime=runc` |
| `ModuleNotFoundError: threepio` | `chopper` | wheel dropped by a `uv run`/sync, or a pull without §3.6 | reinstall per §3.6; run with `.venv/bin/python` |
| `SessionBusy` | neodroid | another client owns the `artoo` session | close the stale client; if none, restart `artoo` (safe stop, then start) |
| `ActionTimeout` | neodroid | an inference round trip exceeded `action_timeout_s` | keep `action_timeout_s = 10.0`; check openpi load and the network; retry that run |
| `late_action` on most steps under `--pace source` | D1/E1 | expected: 88.8 ms source holds against a 15 Hz station grid | record the count; do not stop the replay |
| `hold_prev_ms` median 88.8 ms, uniform | A1 | the old loop is still in the container | check the §3.5/§4.2 gate and the container mount; recreate `droid-client`; rerun A1 |
| unknown option `--pace` / `--hold-ms` / `--track-target` | `chopper` | the merged replay branch is not on this checkout | **stop**; report; do not run the old 15 Hz replay and call it like-for-like |
| `joint_target_*` all `nan`, `run.json.robot.joint_target = reconstructed` | B1/E1/E2 | `artoo` was not restarted after the station branch | restart `artoo` per §5.2; rerun the affected runs |
| `replay stopped early: ...` | replays | station/policy fault, or a bad source row | read `replay.json.error` and `replay_steps.csv`; fix per §6; rerun that source |
| `git pull --ff-only` fails | Phase 0 | the bench checkout has local commits or changes | stop; report the hashes; do not reset the bench checkout |

## 7. Data return and analysis

### 7.1 Copy the run directories back

On the laptop:

```bash
mkdir -p /Users/andywang/Projects/control-workspace/investigation/next-session-data/runs \
         /Users/andywang/Projects/control-workspace/investigation/next-session-data/session
for d in a1 b1 c1 d1 e1 e2; do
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
ssh chopper 'sudo chown -R andy:andy /home/andy/m3_policy/runs/a1 /home/andy/m3_policy/runs/c1'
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

- the scene notes: block start pose per run, bowl position, ZED mount
  positions, and any scene change between runs;
- the run outcome table (fill it in as the session runs):

| run | start block pose | reached? (yes/no) | final flange z (cm) | notes |
|---|---|---|---|---|
| A1-1 | | | | |
| A1-2 | | | | |
| A1-3 | | | | |
| A1-4 | | | | |
| B1-1 | | | | |
| B1-2 | | | | |
| B1-3 | | | | |
| B1-4 | | | | |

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

Reference values from the old runs (recomputed in this workspace) [V]. The
same command reproduces them against `m3_policy/runs/`:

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

Old official `t_wall_s` interval: 88.5–88.8 ms. Old official source-hold
(median/min/max, from `t_wall_s + policy_infer_ms`): about 88.8 / 25 / 152 ms
(the `234958Z` run also shows the 740 ms and 905 ms bench gaps). Old neodroid
policy interval: 65.8–66.5 ms, with 50 `late_action` rows per 400 steps. These
are reference numbers, not criteria; the criteria are in §1.

### 7.4 Reach: A1 vs B1

On the laptop, with the m3_policy venv (numpy) and the explainer FK:

```bash
cd /Users/andywang/Projects/control-workspace
PYTHONPATH=investigation/explainer/tools m3_policy/.venv/bin/python - <<'PY'
import csv, glob
import numpy as np
from panda_fk import flange_position

DATA = 'investigation/next-session-data/runs'
JOINT = [f'joint_{i}' for i in range(7)]

def load(path):
    with open(path, newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    return np.array([[float(r[c]) for c in JOINT] for r in rows])

for tag in ('a1', 'b1'):
    for path in sorted(glob.glob(f'{DATA}/{tag}/*/steps.csv')):
        q = load(path)
        p = np.array([flange_position(row) for row in q])
        print(f'{tag} {path.split("/")[-2]}: start {p[0, 2] * 100:6.1f} cm  '
              f'min {p[:, 2].min() * 100:6.1f} cm  final {p[-1, 2] * 100:6.1f} cm  steps {len(q)}')
PY
```

This is the number the pre-registered reach/hover threshold is applied to.
Report both stacks and the difference; a hover claim without these numbers is
not evidence.

### 7.5 Replay comparisons (C1, D1, E1, E2) and the D1 reduction

On the laptop. `replay.json.source` is authoritative, so E1/E2 (whose sent
actions differ from the source) pair correctly without action matching.
D2 is recomputed from the old replays in `m3_policy/runs/`.

```bash
cd /Users/andywang/Projects/control-workspace
PYTHONPATH=investigation/explainer/tools m3_policy/.venv/bin/python - <<'PY'
import csv, glob, json, os
import numpy as np
from panda_fk import flange_position

DATA = 'investigation/next-session-data'
OLD = '/Users/andywang/Projects/control-workspace/m3_policy'
JOINT = [f'joint_{i}' for i in range(7)]

def load(path):
    with open(path, newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    return np.array([[float(r[c]) for c in JOINT] for r in rows])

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
    return joint_rms, float(np.abs(dz).mean()), float(dz.mean()), float(dz[-1])

print('== C1, E1, E2 versus source ==')
for tag in ('c1', 'e1', 'e2'):
    for meta_path in sorted(glob.glob(f'{DATA}/runs/{tag}/replay-neodroid-*/replay.json')):
        meta = json.load(open(meta_path, encoding='utf-8'))
        if meta.get('error') is not None:
            print(f'{tag} {meta_path}: skipped, error={meta["error"]}')
            continue
        replay = meta_path.replace('replay.json', 'replay_steps.csv')
        source = resolve(meta['source'])
        joint_rms, mean_abs, mean, final = compare(source, replay)
        print(f'{tag} {os.path.basename(os.path.dirname(replay))} '
              f'(source {os.path.basename(os.path.dirname(source))}): '
              f'pace={meta.get("pace")} target={meta.get("track_target")} '
              f'jointRMS={joint_rms:.4f} rad mean|dz|={mean_abs:.2f} cm '
              f'mean dz={mean:+.2f} cm final dz={final:+.2f} cm')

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
    print(f'd1 {name}: pace={meta.get("pace")} '
          f'mean|dz| {new[1]:.2f} -> {old[1]:.2f} cm '
          f'(reduction {reduction * 100:.0f}%), final dz {new[3]:+.2f} -> {old[3]:+.2f} cm')
PY
```

Read it against the criteria in §1. The D2 numbers are the row labeled
`replay-neodroid-20261209T00*`, all at the old 15 Hz clock. Skip any replay
whose `replay.json.error` is not `null`; a partial trace makes the comparison
meaningless.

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
- No protocol break: `observation/joint_target` is an additive manifest value;
  the API version stays 1.0.
- Do not run the old fixed 15 Hz replay and present it as C1 or D1. It is D2,
  the control.
- Do not start `artoo` while `droid-nuc` or the camera bridge is up, and do
  not start the official stack while `artoo` is up.
- Do not delete the old A0 or D2 runs. They are the comparison.
- Do not edit, merge, or push on the bench checkouts. If a fix is needed there,
  stop and report it.
- Do not call A1/B1 "reach" or "hover" without the flange numbers from §7.4.

## Appendix: places where the design was ambiguous, and how this runbook resolves them

1. **C1/E2 pace mode.** The frozen CLI table allows `--pace fixed`; the
   experiment matrix was corrected to `--pace source` for C1/E2 because A1's
   command intervals are not uniform (66.7 / 126.7 / 27 ms) and only `source`
   replays them. `--pace fixed` is kept as a labelled optional control.
2. **"joint RMS against the commanded target" (E1/E2).** This runbook uses
   the M2b comparator: RMS of `q_replay - q_source` over paired steps. If the
   intent was `q_realized - q_d_ref`, the threshold is physically different
   (the soft impedance does not reach a step target in one tick), and the
   metric should be stated before the session.
3. **B1 vs A1 reach threshold.** The design requires a stated threshold but
   fixes none. This runbook pre-registers one in §1 before A1 and applies it
   to the FK numbers from §7.4.
4. **`--pace source` for new recordings.** The frozen reconstruction is
   `t_wall_s + policy_infer_ms`. New A1 recordings also carry `t_apply_s` and
   `hold_prev_ms`; if the implementation prefers those for new sources, the
   reconstructed C1/E2 intervals should agree to within observe-time jitter.
   `replay.json`'s source-hold median/min/max is the check.
5. **`hold_prev_ms` and inference.** `hold_prev_ms` is the hold of the
   *previous* command, so the ~126.7 ms hold appears on the `inferred=1` row
   (its cycle contains the inference) and the ~27 ms hold on the next row.
   Compare like with like when reading the histogram.
