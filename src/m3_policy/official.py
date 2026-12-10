"""Official DROID stack adapter: ``droid.robot_env.RobotEnv`` + camera bridge."""

from __future__ import annotations

import contextlib
import os
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from .types import JOINT_COUNT, RobotObservation

CONTROL_HZ = 15.0


class OfficialRobot:
    """The DROID app's ``RobotEnv`` behind the shared ``RobotPort``."""

    def __init__(self, control_hz: float = CONTROL_HZ) -> None:
        # Imported here, not at module scope: the module must be importable on
        # hosts that do not have the DROID application environment.
        from droid.robot_env import RobotEnv

        self._control_hz = control_hz
        self._env = RobotEnv(
            action_space="joint_velocity",
            gripper_action_space="position",
            do_reset=False,
        )

    def reset(self) -> RobotObservation:
        """Move to the DROID reset pose and return the first observation."""
        self._env.reset()
        return self._observe()

    def observe(self) -> RobotObservation:
        """Read the fresh DROID state at the start of a cycle."""
        return self._observe()

    def step(self, action: np.ndarray) -> None:
        """Send one joint-velocity action; the shared runner owns the pacing."""
        self._env.step(np.asarray(action, dtype=np.float32))

    def drain_warnings(self) -> List[str]:
        """The official client has no warning channel; failures raise."""
        return []

    def details(self) -> Dict[str, str]:
        """Provenance for ``run.json``."""
        return {
            "stack": "official",
            "robot_env": "droid.robot_env.RobotEnv",
            "action_space": "joint_velocity",
            "gripper_action_space": "position",
            "control_hz": f"{self._control_hz:g}",
            "joint_target": "reconstructed",
            "droid_root": os.environ.get("DROID_ROOT", ""),
            "camera_bridge_url": os.environ.get("DROID_CAMERA_BRIDGE_URL", ""),
        }

    def close(self) -> None:
        """Stop the remote camera reader; the NUC owns the arm."""
        with contextlib.suppress(Exception):
            self._env.camera_reader.disable_cameras()

    def _observe(self) -> RobotObservation:
        raw = self._env.get_observation()
        images = raw["image"]
        wrist = _image(images, ("wrist",))
        exterior = _image(images, ("exterior", "scene", "left"))
        state = raw["robot_state"]
        velocity = state.get("joint_velocities")
        return RobotObservation(
            wrist_image=_rgb(wrist),
            exterior_image=_rgb(exterior),
            joint_position=np.asarray(state["joint_positions"], dtype=np.float32).reshape(JOINT_COUNT),
            gripper_position=float(state["gripper_position"]),
            joint_velocity=None if velocity is None else np.asarray(velocity, dtype=np.float32).reshape(JOINT_COUNT),
        )


def _image(images: Dict[str, np.ndarray], needles: Sequence[str]) -> np.ndarray:
    for needle in needles:
        for key, image in images.items():
            if needle in key and not (needle == "left" and "wrist" in key):
                return np.asarray(image)
    raise KeyError(f"no camera image matching {needles!r}; got {sorted(images)}")


def _rgb(image: np.ndarray) -> np.ndarray:
    # The bridge deliberately serves BGR, matching DROID's ZED convention.
    return np.ascontiguousarray(image[..., :3][..., ::-1])


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the official-stack entry point."""
    from .cli import main as run_main

    def factory(args: Any) -> OfficialRobot:
        if not os.environ.get("DROID_CAMERA_BRIDGE_URL"):
            os.environ["DROID_CAMERA_BRIDGE_URL"] = args.bridge_url.rstrip("/") + "/frame"
        return OfficialRobot(args.rate)

    return run_main(factory, "official", argv)


if __name__ == "__main__":
    raise SystemExit(main())
