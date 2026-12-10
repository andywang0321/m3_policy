"""Run one pi0.5-DROID rollout on the neodroid stack at a chosen control rate.

The command period is ``1 / rate`` seconds: ``--rate 15`` gives 66.7 ms (the
trained DROID cadence), ``--rate 11.25`` gives 88.8 ms (the lab's old official
reference cadence). The station must be client-paced
(``[server] cadence = "client"`` in ``artoo.toml``), otherwise its fixed 15 Hz
grid clamps the period. The achieved interval is in ``steps.csv`` as
``hold_prev_ms``; the requested rate is in ``run.json`` as ``control_hz``.

``--loop rh --execute-steps 8`` with no ``--ensembling`` is the default: openpi's
DROID loop, i.e. block for a new chunk when the current chunk is spent and
execute its first 8 rows. ``--loop rtc`` infers the next chunk in a background
thread two rows before the execute horizon (``lead = min(2, max(1, E - 1))``)
and switches when it is ready; ``--ensembling`` blends overlapping consecutive
chunk predictions with an exponential age weight (``exp(-0.01 * age_steps)``).
The scheme is recorded in ``run.json`` as ``loop``/``execute_steps``/
``ensembling``.

``--view`` shows the exact wrist and exterior images the policy receives,
side by side, in one window. It needs OpenCV and a display; ``q`` or Esc stops
the rollout:

    uv pip install --python .venv/bin/python opencv-python
    ssh -X chopper            # if the window should appear on the Mac
    .venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15 --view

Run on `chopper`, where the venv has the manually installed ``threepio``.
``uv run --no-sync pi05-infer.py ...`` also works; plain ``uv run`` re-syncs
the project and removes ``neodroid-threepio`` (runbook §3.6).
"""

from __future__ import annotations

import argparse
import os
import sys
from typing import Any, List, Optional

import numpy as np

from m3_policy import cli
from m3_policy.neodroid import NeodroidRobot
from m3_policy.policy import OpenpiPolicy
from m3_policy.types import RobotObservation

DEFAULT_RATE_HZ = 15.0
WINDOW = "pi05-infer: wrist | exterior"


class ViewerRobot:
    """Delegate to the real robot; show its two policy images when enabled."""

    def __init__(self, robot: Any, show: bool) -> None:
        self._robot = robot
        self._cv2 = _load_viewer() if show else None

    def reset(self) -> RobotObservation:
        observation = self._robot.reset()
        self._show(observation)
        return observation

    def observe(self) -> RobotObservation:
        observation = self._robot.observe()
        self._show(observation)
        return observation

    def step(self, action: np.ndarray) -> None:
        self._robot.step(action)

    def drain_warnings(self) -> List[str]:
        return self._robot.drain_warnings()

    def details(self) -> dict:
        return self._robot.details()

    def close(self) -> None:
        if self._cv2 is not None:
            self._cv2.destroyAllWindows()
        self._robot.close()

    def _show(self, observation: RobotObservation) -> None:
        if self._cv2 is None:
            return
        cv2 = self._cv2
        wrist = _bgr(observation.wrist_image)
        exterior = _bgr(observation.exterior_image)
        height = min(wrist.shape[0], exterior.shape[0])
        width = wrist.shape[1] + exterior.shape[1] + 4
        canvas = np.full((height, width, 3), 255, dtype=np.uint8)
        canvas[:height, : wrist.shape[1]] = wrist[:height]
        canvas[:height, wrist.shape[1] + 4 :] = exterior[:height]
        cv2.putText(canvas, "wrist", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(
            canvas, "exterior", (wrist.shape[1] + 14, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA
        )
        cv2.imshow(WINDOW, canvas)
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            raise KeyboardInterrupt


def _bgr(image: np.ndarray) -> np.ndarray:
    """RGB uint8 observation to the BGR array ``cv2.imshow`` expects."""
    array = np.asarray(image)
    if array.dtype != np.uint8:
        array = np.clip(array, 0.0, 255.0).astype(np.uint8)
    return np.ascontiguousarray(array[..., :3][..., ::-1])


def _load_viewer() -> Any:
    try:
        import cv2
    except ImportError as exc:
        raise SystemExit(
            "--view needs OpenCV and a GUI: uv pip install --python .venv/bin/python opencv-python "
            "(on Linux also `sudo apt install -y libgl1`), or run on a machine with a screen",
        ) from exc
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        raise SystemExit(
            "--view needs a display: use `ssh -X chopper` (or run on a machine with a screen)",
        )
    return cv2


def main(argv: Optional[List[str]] = None) -> int:
    """Run one neodroid rollout; default the output to a rate-specific directory."""
    raw = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description="one pi0.5-DROID neodroid rollout at --rate HZ")
    cli.add_common_args(parser)
    parser.add_argument("--view", action="store_true", help="show the wrist and exterior images side by side")
    args = parser.parse_args(raw)
    if "--out" not in raw and not any(arg.startswith("--out=") for arg in raw):
        args.out = f"runs/rate-{args.rate:g}"
    if not any(arg in ("-h", "--help") for arg in raw):
        print(
            f"pi05-infer: rate={args.rate:g} Hz ({1000.0 / args.rate:.1f} ms per command), "
            f"loop={args.loop}, execute_steps={args.execute_steps}, ensembling={args.ensembling}",
            flush=True,
        )

    robot = None
    try:
        robot = ViewerRobot(NeodroidRobot(args.robot_host, args.robot_port, args.rate), args.view)
        policy = OpenpiPolicy(args.policy_host, args.policy_port)
        return cli.run(robot, policy, args, "neodroid")
    except KeyboardInterrupt:
        print("interrupted", flush=True)
        return 130
    except Exception as exc:  # expected setup failures should not print a traceback
        print(f"pi05-infer failed: {type(exc).__name__}: {exc}", flush=True)
        return 1
    finally:
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    raise SystemExit(main())
