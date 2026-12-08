"""Neodroid stack adapter: ``threepio.Robot`` from the small chopper venv."""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .types import RobotObservation

WRIST_KEY = "observation/wrist_image_left"
EXTERIOR_KEY = "observation/exterior_image_1_left"
JOINT_KEY = "observation/joint_position"
GRIPPER_KEY = "observation/gripper_position"


class NeodroidRobot:
    """The neodroid client behind the shared ``RobotPort``."""

    def __init__(self, host: str, port: int, rate: float = 15.0) -> None:
        # Imported here so shared modules and tests never need the client venv.
        from threepio import Robot

        self._robot = Robot(host=host, port=port, rate=rate)
        self._host = host
        self._port = port
        self._rate = rate

    def reset(self) -> RobotObservation:
        """Reset the station and return tick-zero."""
        return _extract(self._robot.reset())

    def step(self, action: np.ndarray, cycle_started_s: float) -> RobotObservation:
        """Send one action; the station owns the 15 Hz cadence."""
        del cycle_started_s
        return _extract(self._robot.step(np.asarray(action, dtype=np.float64)))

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
        }

    def close(self) -> None:
        """Close the WebSocket session."""
        self._robot.close()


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
        joint_position=np.asarray(observation[JOINT_KEY], dtype=np.float32).reshape(7),
        gripper_position=float(gripper[0]),
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the neodroid-stack entry point."""
    from .cli import main as run_main

    def factory(args: Any) -> NeodroidRobot:
        return NeodroidRobot(args.robot_host, args.robot_port, args.robot_rate)

    return run_main(factory, "neodroid", argv)


if __name__ == "__main__":
    raise SystemExit(main())
