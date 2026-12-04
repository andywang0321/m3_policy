# DROID remote camera bridge (M3 evidence)

The DROID client (`droid-standard-client`) expects the wrist and exterior ZED
cameras on the same machine as the client, and its image includes the ZED SDK
for that path. In this lab the cameras are on `bb8` (the wrist camera is mounted
on the arm), while the DROID client must run on `chopper` because that is where
the GPU is. The bridge moves only the camera frames:

```text
bb8  camera_bridge.py  ── HTTP /frame ──>  chopper  droid-client
     (reads two ZEDs)                       (replacement MultiCameraWrapper)
```

The bridge is read-only and never touches the arm. The DROID NUC server on
`bb8` remains the only arm owner.

## 1. Stop the arm consumers

`artoo` and the DROID NUC server must not both own the arm. For official DROID
trials, `artoo` must be stopped and `droid-nuc` running. The bridge can run
alongside `droid-nuc` because the NUC server does not open the cameras.

## 2. Start the bridge on `bb8`

```bash
/home/andy/neodroid/.venv/bin/python \
  /home/andy/m3_policy/droid_remote/camera_bridge.py \
  --wrist-serial 14452055 --exterior-serial 23474280 \
  --host 0.0.0.0 --port 8765
```

Wait for:

```text
camera bridge on http://0.0.0.0:8765/frame
```

From `chopper`:

```bash
curl http://10.42.0.1:8765/health
curl -o /tmp/frame.npz http://10.42.0.1:8765/frame
ls -l /tmp/frame.npz
```

The frame payload contains `wrist` and `exterior`, `(180, 320, 3)` BGR uint8.

## 3. Copy the client-side files to `chopper`

```bash
scp /home/andy/m3_policy/droid_remote/multi_camera_wrapper.py \
    /home/andy/m3_policy/droid_remote/parameters_client.py \
    10.42.0.2:/home/andy/droid_remote/
```

## 4. Start the DROID client on `chopper`

```bash
docker rm -f droid-client
docker run -d --name droid-client --runtime=runc --network=host \
  -e DROID_CAMERA_BRIDGE_URL=http://10.42.0.1:8765/frame \
  -v /home/andy/droid_remote/multi_camera_wrapper.py:/app/droid/camera_utils/wrappers/multi_camera_wrapper.py:ro \
  -v /home/andy/droid_remote/parameters_client.py:/app/droid/misc/parameters.py:ro \
  droid-standard-client:panda sleep infinity
```

The client does not need the NVIDIA runtime: the policy server is on the
`chopper` host, and the camera bridge replaces the local ZED path.

Verify the import now works without `pyzed`:

```bash
docker exec -it droid-client bash
source /root/miniconda3/etc/profile.d/conda.sh
conda activate robot
python -c "from droid.robot_env import RobotEnv; print('DROID env import ok')"
```

## 5. Install the openpi client and eval runner

On `chopper`, the openpi checkout is `/home/andy/openpi`, so the client package
is at `/home/andy/openpi/packages/openpi-client` — not
`/home/andy/openpi-client`:

```bash
docker cp /home/andy/openpi/packages/openpi-client droid-client:/root/openpi-client
docker cp /home/andy/openpi/examples/droid/main.py droid-client:/app/scripts/openpi_eval.py

docker exec -it droid-client bash
source /root/miniconda3/etc/profile.d/conda.sh
conda activate robot
python -m pip install -e /root/openpi-client
python -c "import openpi_client; print(openpi_client.__file__)"
```

`tyro` is only needed if it is not already in the `robot` env:

```bash
python -m pip install tyro
```

Patch the Python 3.8 compatibility and preview-only right-image fallback:

```bash
python - <<'PY'
p = "/app/scripts/openpi_eval.py"
s = open(p).read()

# DROID's robot env is Python 3.8; the openpi example uses PEP 604 here.
s = s.replace("external_camera: str | None = (", "external_camera: Optional[str] = (")
if "from typing import Optional" not in s:
    s = s.replace("import contextlib\n", "import contextlib\nfrom typing import Optional\n", 1)

# pi05_droid returns a 15-action chunk; do not hardcode the older 10-action size.
s = s.replace(
    "assert pred_action_chunk.shape == (10, 8)",
    "assert pred_action_chunk.ndim == 2 and pred_action_chunk.shape[1] == 8",
)

old = "    # Drop the alpha dimension"
new = "    if right_image is None:\n        right_image = left_image\n\n    # Drop the alpha dimension"
s = s.replace(old, new, 1)

# pandas 2.x removed DataFrame.append; keep the same CSV output.
s = s.replace(
    "df = df.append(\n            {\n                \"success\": success,\n                \"duration\": t_step,\n                \"video_filename\": save_filename,\n            },\n            ignore_index=True,\n        )",
    "df.loc[len(df)] = {\n            \"success\": success,\n            \"duration\": t_step,\n            \"video_filename\": save_filename,\n        }",
)

open(p, "w").write(s)
PY
```

The policy still receives one exterior + one wrist image; the fallback is only
for the saved preview video.

## 6. Run the official DROID trials

The openpi server and client are both local to `chopper`; the NUC server is on
`bb8`:

```bash
cd /app
python scripts/openpi_eval.py \
  --remote_host=127.0.0.1 --remote_port=8000 \
  --left_camera_id=exterior --wrist_camera_id=wrist \
  --right_camera_id=right --external_camera=left
```

Use the same prompt, task, scene, and success criterion as the neodroid trials.
Only one arm owner at a time: stop `droid-nuc` before starting `artoo` for the
neodroid trials.

## Failure table

| symptom | cause | fix |
|---|---|---|
| `camera bridge ... unavailable` | bridge not running / wrong IP | start `camera_bridge.py`; `curl http://10.42.0.1:8765/health` |
| `camera bridge returned an invalid frame` | bridge returned HTTP 503 or truncated body | check bridge stderr for ZED open/read faults |
| `DROID env import` fails on `pyzed` | the mounted wrapper did not replace the image file | verify the `-v ...multi_camera_wrapper.py` mount path |
| client cannot reach `4242` | NUC server not running / wrong `nuc_ip` | check `ss -ltnp \| grep 4242` on bb8; `nuc_ip = "10.42.0.1"` |
| client cannot reach policy server | openpi server not running / port | `curl`/`ss` on chopper; `--remote_port=8000` |
| GPU error for client container | `--gpus`/NVIDIA runtime used unnecessarily | use `--runtime=runc`; only `serve_policy.py` needs GPU |
