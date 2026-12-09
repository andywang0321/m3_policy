# Official DROID stack runbook

Run π0.5-DROID through the **official DROID application** and the same openpi
server used by the neodroid runbook.

Topology: DROID NUC server on `bb8` (owns the arm), temporary camera bridge on
`bb8` (owns the ZEDs), openpi server on `chopper`, and the DROID client
container on `chopper` (runs `RobotEnv` and `m3_policy`). The client container
does not need a GPU; the policy server does.

Prerequisites: arm in Desk FCI mode, Robotiq powered, both ZEDs connected,
`/home/andy/droid` is the DROID checkout on `bb8` and `chopper`, and the two
images exist. `bb8` is `10.42.0.1`; `chopper` is `10.42.0.2`.

Only one process may own the arm. **Stop `artoo` before starting this.**

---

## 0. Make sure the DROID images exist (do this first)

`droid-standard-nuc:panda` and `droid-standard-client:panda` are **lab-local
tags**, not Docker Hub images. A `docker run` that says
`pull access denied for droid-standard-client` means the tag is missing, not
that the image needs a Docker Hub login.

Check both machines:

```bash
docker images --format '{{.Repository}}:{{.Tag}}' | grep -Ei 'droid'
```

If either tag is missing, create it in this order:

1. **Check the other machine first** — the image may still be on `bb8` or an
   old image cache:
   ```bash
   ssh bb8 'docker images --format "{{.Repository}}:{{.Tag}}" | grep -Ei droid'
   # if present and needed on chopper:
   ssh bb8 'docker save droid-standard-client:panda' | ssh chopper 'docker load'
   ```
2. **Pull and retag the official GHCR image** on `chopper`:
   ```bash
   docker pull ghcr.io/droid-dataset/droid_laptop:panda
   docker tag ghcr.io/droid-dataset/droid_laptop:panda droid-standard-client:panda
   ```
   If GHCR denies the pull, log in with a GitHub token that can read packages,
   or build locally (next step).
3. **Build the client image from the re-cloned DROID repo** on `chopper`:
   ```bash
   cd ~/droid
   git submodule update --init --recursive

   # New Miniconda installers require accepting Anaconda's channel Terms of
   # Service before `conda create`; the DROID Dockerfiles predate that rule.
   python3 - <<'PY'
   from pathlib import Path
   tos = (
       "RUN conda tos accept --override-channels --channel "
       "https://repo.anaconda.com/pkgs/main\n"
       "RUN conda tos accept --override-channels --channel "
       "https://repo.anaconda.com/pkgs/r\n\n"
   )
   for name in (".docker/laptop/Dockerfile.laptop_panda",
                ".docker/laptop/Dockerfile.laptop"):
       path = Path(name)
       text = path.read_text()
       needle = 'RUN conda create -n "robot" python=3.7'
       if "conda tos accept" not in text:
           path.write_text(text.replace(needle, tos + needle))
   PY

   docker build -f .docker/laptop/Dockerfile.laptop_panda \
     -t droid-standard-client:panda .
   ```
   This needs several GB of disk, network access to the CUDA/Conda/ZED
   downloads, and 20-60+ minutes. It is the same image the M3 setup used.
   The NUC equivalent is `.docker/nuc/Dockerfile.nuc_panda` on `bb8`.
   If the build fails at `conda create` with `CondaToSNonInteractiveError`,
   apply the `conda tos accept` patch above and rebuild; the earlier layers are
   cached and the build resumes at that step.

If you cannot build or pull the image, the host fallback is the `robot` conda
environment on `chopper` (if it survived): `conda activate robot`,
`python -c "from droid.robot_env import RobotEnv"`, and run the official
adapter on the host with `DROID_ROOT=/home/andy/droid` instead of in Docker.

---

## 1. Start the DROID NUC server on `bb8`

Terminal 1 (on `bb8`). Use the DROID checkout's already-configured
parameters file; the m3_policy repo itself stays on `chopper`.

```bash
grep -E '^(nuc_ip|robot_ip|laptop_ip)' /home/andy/droid/droid/misc/parameters.py
# expected: nuc_ip = "10.42.0.1", robot_ip = "172.16.0.2" (laptop_ip optional)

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
```

Wait for the Polymetis server, then check the port from `bb8`:

```bash
docker logs --tail 40 droid-nuc
ss -ltnp | grep 4242
```

If the image has a different name on this lab's `bb8`, use that image; the NUC
container is the DROID server from the existing M3 setup, not a new build.

## 2. Start the temporary camera bridge on `bb8`

Terminal 2 (on `chopper`; it copies one file and runs it on `bb8`):

```bash
cd ~/m3_policy
scp bb8/camera_bridge.py bb8:/tmp/m3b_camera_bridge.py

ssh bb8 '~/neodroid/.venv/bin/python /tmp/m3b_camera_bridge.py \
  --wrist-serial 14452055 --exterior-serial 23474280 \
  --host 0.0.0.0 --port 8765'
```

Wait for:

```text
camera bridge on http://0.0.0.0:8765/frame
```

From `chopper`:

```bash
curl -s http://10.42.0.1:8765/health
curl -s -o /tmp/frame.npz http://10.42.0.1:8765/frame
ls -l /tmp/frame.npz
```

`/health` must return `{"ok": true, ...}`. The frame contains BGR `wrist` and
`exterior` arrays of shape `(180, 320, 3)`.

## 3. Start the openpi policy server on `chopper`

Terminal 3 (on `chopper`):

```bash
cd /home/andy/openpi
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid
```

Wait for the server to report that it is listening on port 8000. Leave this
running; both stacks use the same server sequentially.

## 4. Start the DROID client container on `chopper`

Terminal 4 (on `chopper`):

```bash
docker rm -f droid-client 2>/dev/null || true
mkdir -p /home/andy/m3_policy/runs

docker run -d --name droid-client --runtime=runc --network=host \
  -e DROID_CAMERA_BRIDGE_URL=http://10.42.0.1:8765/frame \
  -e DROID_ROOT=/app \
  -v /home/andy/m3_policy:/m3_policy:ro \
  -v /home/andy/m3_policy/runs:/m3_policy/runs \
  -v /home/andy/m3_policy/droid_remote/entrypoint.sh:/app/.docker/laptop/entrypoint.sh:ro \
  -v /home/andy/m3_policy/droid_remote/parameters.py:/app/droid/misc/parameters.py:ro \
  -v /home/andy/m3_policy/droid_remote/multi_camera_wrapper.py:/app/droid/camera_utils/wrappers/multi_camera_wrapper.py:ro \
  droid-standard-client:panda sleep infinity
```

The client container deliberately uses `--runtime=runc`: there are no local
ZEDs and no local policy inference, so no NVIDIA runtime is needed. `:ro`
mounts keep the image and the repo untouched. The mounted `entrypoint.sh` is
the fixed version: the stock image's `source ~/miniconda3/bin/activate` forwards
Docker's CMD arguments to `conda activate` on newer conda versions, which fails
with `activate does not accept more than one argument`.

Enter the container and check the DROID environment:

```bash
docker exec -it droid-client bash
source /root/miniconda3/etc/profile.d/conda.sh
conda activate robot
export DROID_ROOT=/app
export PYTHONPATH=/m3_policy/src
python -c "from droid.robot_env import RobotEnv; import openpi_client; print('DROID env ok')"
```

If `openpi_client` is missing, install it once in this environment.

First check the container's Python version:

```bash
python -V
```

The DROID laptop image is Python 3.7. `openpi-client` declares
`numpy>=1.22.4`, which Python 3.7 cannot satisfy, so a normal install fails
with `No matching distribution found for numpy<2.0.0,>=1.22.4`. Install the
package without dependencies and add the runtime dependencies at versions that
support Python 3.7:

```bash
python -m pip install --no-deps openpi-client==0.1.2
python -m pip install \
  "websockets==11.0.3" "pillow==9.5.0" \
  "typing-extensions==4.7.1" "importlib-metadata==6.7.0"
python -c "from openpi_client import image_tools; from openpi_client.websocket_client_policy import WebsocketClientPolicy; print('openpi-client ok')"
```

`dm-tree` is not needed by this runner; only the websocket policy and image
tools are imported. If the container is Python 3.8 or newer, the normal
`python -m pip install openpi-client==0.1.2` is fine.

## 5. Preflight (read-only, no motion)

Inside the same `docker exec` shell:

```bash
python -m m3_policy.preflight \
  --stack official \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --nuc-host 10.42.0.1 --nuc-port 4242 \
  --bridge-url http://10.42.0.1:8765
```

Expected output:

```text
ok   openpi: 127.0.0.1:8000 metadata keys=...
ok   droid-nuc: 10.42.0.1:4242 reachable
ok   camera-bridge: http://10.42.0.1:8765/health cameras=['wrist', 'exterior']
versions: {...}
PREFLIGHT OK
```

Do not run the rollout if any line says `FAIL`.

## What the loop records (fixed openpi loop)

The runner implements openpi's DROID iteration. One cycle is:

1. `t0 = clock()`;
2. `robot.observe()` — a fresh observation at the start of the cycle;
3. build the request and infer when the chunk is spent;
4. `t_apply = clock()`, `robot.step(action)` — the adapter sends the action
   and does not sleep;
5. sleep until `t0 + 1/15 s`; skip the sleep when the iteration overran;
6. record and repeat.

The command-to-command interval is therefore
`max(66.7 ms, observe + infer + apply)`. The observation is inside the paced
period. A normal iteration is ~66.7 ms; an iteration that runs inference
overruns the period. The old adapter observed *after* its paced sleep, which
made every command ~88.8 ms (11.2 Hz); that uniform 88.8 ms was the adapter
artifact, not the openpi cadence [R: `investigation/next-session-design.md` §0].

`steps.csv` keeps the old columns and appends `t_apply_s`, `hold_prev_ms`,
`joint_velocity_0..6`, `joint_target_0..6` after `warnings`:

- `t_wall_s` — cycle start (observation time), monotonic since episode start;
- `t_apply_s` — command send time, same origin;
- `hold_prev_ms` — `t_apply_s[i] - t_apply_s[i-1]`, the measured hold of the
  previous command, `-1` on the first row;
- `step_ms` — the `RobotEnv.step` call duration (the send only, ~ms); it no
  longer contains the pacing sleep or the observation;
- `joint_target_*` — reconstructed `q + 0.2 * v / max(max|v|, 1)` on this
  stack; `run.json.robot.joint_target` says `reconstructed`.

Expected for a healthy fixed-loop run: `hold_prev_ms` median 66.7 ± 2 ms,
normal rows 62–70 ms (p90 < 72 ms), inference rows above 80 ms, and no uniform
88.8 ms; exclude step 0 from the cadence statistics. The observation costs
≈21.5 ms through the camera bridge, so a normal iteration is 66.7 ms and an
inference iteration is ~83–88 ms [R:
`investigation/analysis/next-session-analysis.md` §1, §6]. The long hold
(~127.7 ms) on an `inferred=1` row contains the inference; the following hold
is short (~22 ms) because the overrun shifted the phase. That is the loop
working, not the station truncating an action.

## 6. Rollout

Inside the container:

```bash
python -m m3_policy.official \
  --prompt "put the block in the bowl" \
  --policy-host 127.0.0.1 --policy-port 8000 \
  --max-steps 600 \
  --open-loop-horizon 8 \
  --out /m3_policy/runs
```

Expected output:

```text
official: 600 steps in ... s
wrote /m3_policy/runs/official-.../run.json
wrote /m3_policy/runs/official-.../steps.csv
```

On the host, inspect the run:

```bash
ls /home/andy/m3_policy/runs/official-*/
cat /home/andy/m3_policy/runs/official-*/result.json
head -3 /home/andy/m3_policy/runs/official-*/steps.csv
```

`run.json` records the open-loop horizon (8), prompt, package/git versions,
the openpi server metadata, and `robot.joint_target` (`reconstructed` on this
stack). `steps.csv` is the per-step action and state trace used for the A/B and
for hover diagnosis; it carries the timing columns described above. A healthy
600-step run takes about 40–45 s (600 × 66.7 ms plus the inference overruns),
not the ~53 s of the old uniform 88.8 ms loop. On a cold server the first
inference is slow (the old step 0 took 12.0 s [R]); warm the server with one
throwaway rollout before recording a run, and exclude step 0 from the cadence
statistics.

## Replay diagnostic (pace-controlled)

If a rollout hovers or wiggles, take its `steps.csv` and replay the logged
actions on the other stack. This removes the policy from the loop: same reset
pose, same action stream, different controller. It is a plant diagnostic, not
a policy measurement: the replay is open loop, and DROID's relative action law
integrates any per-tick plant difference.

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

Inside the same `docker exec` shell as the official rollout:

```bash
python -m m3_policy.replay \
  --stack official \
  --steps /m3_policy/runs/neodroid-.../steps.csv \
  --out /m3_policy/runs \
  --bridge-url http://10.42.0.1:8765 \
  --pace source \
  --track-target
```

The replay writes `runs/replay-official-.../replay_steps.csv` and
`replay.json`. `replay.json` records `pace`, `hold_ms`, `track_target`, and
the source-hold min/median/max; check that `pace` is `source` (not the fixed
fallback) before reading the comparison. The old A0 recordings give source
holds clustered at 27.7 / 88.9 / 148.7 ms; the replay clips them to
[1, 500] ms, so the 905 ms camera-bridge stall in `official-20261208T234958Z`
becomes a 500 ms hold. Report that pair separately and never average it into a
comparison [R: `investigation/analysis/next-session-analysis.md` §2].

Replaying a recording on the stack that made it is the pacing control: same
plant, source pace, so the realized trace should match the source to within
FK noise (mean and final |dz| < 1 cm). A nonzero result means the source-hold
reconstruction or the replay tool is wrong, not that the plant differs. The
next-session runbook calls this D0.

If the realized `joint_*` and `gripper_position` columns match the source
trace, the controller is faithful at that rate; if they diverge, the plant or
the state path is implicated.

## 7. Teardown

```bash
docker rm -f droid-client droid-nuc
# Ctrl-C the camera bridge shell on bb8 and the openpi server on chopper.
ssh bb8 'rm -f /tmp/m3b_camera_bridge.py'
```

Never leave the NUC container running when starting `artoo` for the neodroid
runbook.

## Failure modes

| symptom | cause | fix |
|---|---|---|
| `openpi: ... metadata failed` | server not up or wrong port | check terminal 3; `ss -ltnp \| grep 8000` on chopper |
| `droid-nuc: ... unreachable` | NUC container not running / port 4242 not exposed | `docker logs droid-nuc`; `ss -ltnp \| grep 4242` |
| `camera-bridge: ... failed` | bridge not running, wrong IP, or ZEDs failed to open | rerun bridge; `curl /health`; check bridge stderr |
| `ImportError: pyzed` | the mounted wrapper did not replace the image file | verify the two `-v ...:ro` mount paths |
| `libcuda.so.1: cannot open shared object file` during an ad-hoc verification | the stock wrapper imports `pyzed`; the real run mounts the bridge wrapper | mount `droid_remote/multi_camera_wrapper.py` and use `--runtime=runc` |
| `activate does not accept more than one argument` | stock entrypoint sources `activate` with Docker's CMD args | mount `droid_remote/entrypoint.sh` as in step 4 |
| `DROID env import` fails | wrong container environment | this is the `robot` conda env in the client container, not `droid_ref`, not `polymetis-local` |
| client cannot reach 4242 | `nuc_ip` or network mode wrong | `parameters.py` must say `nuc_ip="10.42.0.1"`; use `--network=host` |
| `CDI` / GPU error | client container was started with a GPU runtime | use `--runtime=runc`; the client does not need the GPU |
| wrong path `/home/andy/droid` vs `/app` | container uses `/app` | set `DROID_ROOT=/app` inside the container |
| chunk shape error | policy returned a short chunk | expected `(15, 8)` for pi05; the runner accepts any row count >= horizon and columns >= 8 |
| `RobotEnv` moves the arm unexpectedly at startup | constructor did a reset | this runner passes `do_reset=False`; check the mounted wrapper/parameters if you see otherwise |
| `hold_prev_ms` missing from `steps.csv` | the loop branch is not in the client container | check the host checkout hash and the `-v /home/andy/m3_policy:/m3_policy:ro` mount; recreate `droid-client` |
| `hold_prev_ms` median 88.8 ms and uniform | the old loop is still running (the adapter sleeps and observes after the paced period) | same as above; rerun the rollout, do not compare it with a neodroid run |
| normal rows slower than 72 ms p90, or a run much slower than ~45 s | camera bridge is slow or stalling (the observation is inside the paced period) | `curl /health`; restart the bridge; record the run as a bridge outlier. One of the four old A0 runs was a bridge casualty |
| unknown option `--pace`, `--hold-ms`, or `--track-target` | the replay branch is not on this checkout | stop; check `git rev-parse` and `replay --help`; do not run the old fixed 15 Hz replay as a like-for-like comparison |
