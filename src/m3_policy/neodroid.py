"""Neodroid stack adapter: ``threepio.Robot`` from the small chopper venv."""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .types import JOINT_COUNT, RobotObservation

WRIST_KEY = "observation/wrist_image_left"
EXTERIOR_KEY = "observation/exterior_image_1_left"
JOINT_KEY = "observation/joint_position"
GRIPPER_KEY = "observation/gripper_position"
JOINT_VELOCITY_KEY = "observation/joint_velocity"
JOINT_TARGET_KEY = "observation/joint_target"


class NeodroidRobot:
    """The neodroid client behind the shared ``RobotPort``.

    The station owns the 15 Hz cadence and blocks its ``step`` to its grid, so
    the runner's remaining sleep is zero here. The returned observation is
    cached: ``reset`` and ``step`` replace it, ``observe`` returns it without a
    second round trip.
    """

    def __init__(self, host: str, port: int, rate: float = 15.0) -> None:
        # Imported here so shared modules and tests never need the client venv.
        from threepio import Robot

        self._robot = Robot(host=host, port=port, rate=rate)
        self._host = host
        self._port = port
        self._rate = rate
        self._cache: Optional[RobotObservation] = None
        self._joint_target_measured = False

    def reset(self) -> RobotObservation:
        """Reset the station, cache tick-zero, and return it."""
        self._cache = self._cache_observation(self._robot.reset())
        return self._cache

    def observe(self) -> RobotObservation:
        """Return the observation cached by the last ``reset`` or ``step``."""
        if self._cache is None:
            raise RuntimeError("observe called before reset")
        if self._cache.joint_target is not None:
            self._joint_target_measured = True
        return self._cache

    def step(self, action: np.ndarray) -> None:
        """Send one action; the station paces it, and its observation replaces the cache."""
        self._cache = self._cache_observation(self._robot.step(np.asarray(action, dtype=np.float64)))

    def drain_warnings(self) -> List[str]:
        """Return and drain the station's warnings since the last read."""
        return list(self._robot.last_warnings)

    def details(self) -> Dict[str, str]:
        """Provenance for ``run.json``."""
        manifest = self._robot.manifest
        return {
            "stack": "neodroid",
            "host": self._host,
            "port": str(self._port),
            "requested_rate_hz": f"{self._rate:g}",
            "station": str(manifest.station),
            "api_version": str(manifest.api_version),
            "control_rate_hz": f"{manifest.rate_hz:g}",
            "joint_target": "measured" if self._joint_target_measured else "reconstructed",
        }

    def close(self) -> None:
        """Close the WebSocket session."""
        self._robot.close()

    def _cache_observation(self, raw: Mapping[str, Any]) -> RobotObservation:
        observation = _extract(raw)
        self._joint_target_measured = self._joint_target_measured or observation.joint_target is not None
        return observation


def readiness_probe(host: str, port: int, timeout_s: float) -> Tuple[bool, str]:
    """Handshake with the station and wait for the M4 lifecycle; no motion."""
    try:
        from threepio import Robot

        with Robot(host=host, port=port, readiness_timeout=timeout_s) as robot:
            state = robot.wait_ready(timeout_s=timeout_s)
            rate = robot.control_rate
    except Exception as exc:
        return False, f"{host}:{port} not ready: {type(exc).__name__}: {exc}"
    return True, f"{host}:{port} ready state={state} rate={rate:g} Hz"


def _extract(observation: Mapping[str, Any]) -> RobotObservation:
    gripper = np.asarray(observation[GRIPPER_KEY], dtype=np.float32).reshape(-1)
    if gripper.size != 1:
        raise ValueError(f"{GRIPPER_KEY} must have one value, got {gripper.shape}")
    return RobotObservation(
        wrist_image=np.asarray(observation[WRIST_KEY]),
        exterior_image=np.asarray(observation[EXTERIOR_KEY]),
        joint_position=np.asarray(observation[JOINT_KEY], dtype=np.float32).reshape(JOINT_COUNT),
        gripper_position=float(gripper[0]),
        joint_velocity=_optional_vector(observation.get(JOINT_VELOCITY_KEY)),
        joint_target=_optional_vector(observation.get(JOINT_TARGET_KEY)),
    )


def _optional_vector(value: Any) -> Optional[np.ndarray]:
    if value is None:
        return None
    return np.asarray(value, dtype=np.float32).reshape(JOINT_COUNT)


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the neodroid-stack entry point."""
    from .cli import main as run_main

    def factory(args: Any) -> NeodroidRobot:
        return NeodroidRobot(args.robot_host, args.robot_port, args.robot_rate)

    return run_main(factory, "neodroid", argv)


if __name__ == "__main__":
    raise SystemExit(main())
