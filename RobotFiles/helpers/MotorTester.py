from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from types import TracebackType
from typing import Literal, Self

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from RobotFiles.Drivers.MotorDriver import MotorDriver


RotationMode = Literal["speed", "degree", "step"]


class STS3215Motor:
    """Own one STS3215 connection and provide three rotation modes."""

    STEPS_PER_REVOLUTION = 4096
    MIN_SIGNED_VALUE = -0x7FFF
    MAX_SIGNED_VALUE = 0x7FFF

    def __init__(
        self,
        port: str,
        motor_id: int,
        *,
        motor_name: str = "motor",
        motor_model: str = "sts3215",
    ) -> None:
        self.port = port
        self.motor_id = int(motor_id)
        self.motor_name = motor_name
        self.bus = FeetechMotorsBus(
            port=port,
            motors={
                motor_name: Motor(
                    id=self.motor_id,
                    model=motor_model,
                    norm_mode=MotorNormMode.RANGE_M100_100,
                )
            },
        )

    @property
    def is_connected(self) -> bool:
        return self.bus.is_connected

    def connect(self) -> None:
        if not self.bus.is_connected:
            self.bus.connect()

    def disconnect(self) -> None:
        if not self.bus.is_connected:
            return

        try:
            self.stop()
        finally:
            self.bus.disconnect(disable_torque=True)

    def __enter__(self) -> Self:
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.disconnect()

    @classmethod
    def degrees_to_steps(cls, degrees: float) -> int:
        return round(float(degrees) * cls.STEPS_PER_REVOLUTION / 360.0)

    @classmethod
    def steps_to_degrees(cls, steps: int) -> float:
        return float(steps) * 360.0 / cls.STEPS_PER_REVOLUTION

    @classmethod
    def _validate_signed_value(cls, value: int, label: str) -> int:
        value = int(value)
        if not cls.MIN_SIGNED_VALUE <= value <= cls.MAX_SIGNED_VALUE:
            raise ValueError(
                f"{label}={value} is outside the STS3215 signed range "
                f"[{cls.MIN_SIGNED_VALUE}, {cls.MAX_SIGNED_VALUE}]."
            )
        return value

    def _ensure_connected(self) -> None:
        if not self.bus.is_connected:
            self.connect()

    def _set_operating_mode(self, target_mode: OperatingMode) -> None:
        """Change EEPROM mode only when required, then enable torque."""
        self._ensure_connected()
        current_mode = self.bus.read(
            "Operating_Mode",
            self.motor_name,
            normalize=False,
        )

        if current_mode != target_mode.value:
            self.bus.disable_torque(self.motor_name)
            self.bus.write(
                "Operating_Mode",
                self.motor_name,
                target_mode.value,
                normalize=False,
            )

        self.bus.enable_torque(self.motor_name)

    def stop(self) -> None:
        """Stop velocity motion. Safe to call during cleanup."""
        if not self.bus.is_connected:
            return

        try:
            operating_mode = self.bus.read(
                "Operating_Mode",
                self.motor_name,
                normalize=False,
            )
            if operating_mode == OperatingMode.VELOCITY.value:
                self.bus.write(
                    "Goal_Velocity",
                    self.motor_name,
                    0,
                    normalize=False,
                )
        except Exception:
            # Cleanup must still proceed to torque disable/disconnect.
            pass

    def _wait_until_stopped(self, timeout_s: float) -> None:
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive.")

        # Give the servo time to transition from idle to moving.
        time.sleep(0.03)
        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:
            moving = self.bus.read(
                "Moving",
                self.motor_name,
                normalize=False,
            )
            if moving == 0:
                return
            time.sleep(0.02)

        self.bus.disable_torque(self.motor_name)
        raise TimeoutError(
            f"Motor ID {self.motor_id} did not finish within {timeout_s:.2f}s. "
            "Torque was disabled."
        )

    def rotate(
        self,
        mode: RotationMode,
        value: float,
        *,
        duration_s: float = 1.0,
        movement_speed: int = 300,
        timeout_s: float = 10.0,
    ) -> None:
        """Rotate using raw speed, relative degrees, or relative steps.

        Args:
            mode: ``"speed"``, ``"degree"``, or ``"step"``.
            value: Signed raw velocity, relative degrees, or relative steps.
            duration_s: Speed-mode run duration before an automatic stop.
            movement_speed: Positive raw speed for degree/step movements.
            timeout_s: Maximum wait for degree/step completion.
        """
        normalized_mode = str(mode).lower()

        if normalized_mode == "speed":
            raw_speed = self._validate_signed_value(round(value), "speed")
            if duration_s <= 0:
                raise ValueError("duration_s must be positive in speed mode.")

            self._set_operating_mode(OperatingMode.VELOCITY)
            try:
                self.bus.write(
                    "Goal_Velocity",
                    self.motor_name,
                    raw_speed,
                    normalize=False,
                )
                time.sleep(duration_s)
            finally:
                self.bus.write(
                    "Goal_Velocity",
                    self.motor_name,
                    0,
                    normalize=False,
                )
            return

        if normalized_mode == "degree":
            relative_steps = self.degrees_to_steps(value)
        elif normalized_mode == "step":
            relative_steps = round(value)
        else:
            raise ValueError(
                f"Unknown mode {mode!r}; expected 'speed', 'degree', or 'step'."
            )

        relative_steps = self._validate_signed_value(relative_steps, "steps")
        if relative_steps == 0:
            return

        movement_speed = abs(
            self._validate_signed_value(int(movement_speed), "movement_speed")
        )
        if movement_speed == 0:
            raise ValueError("movement_speed must be greater than zero.")

        self._set_operating_mode(OperatingMode.STEP)
        self.bus.write(
            "Goal_Velocity",
            self.motor_name,
            movement_speed,
            normalize=False,
        )
        self.bus.write(
            "Goal_Position",
            self.motor_name,
            relative_steps,
            normalize=False,
        )
        self._wait_until_stopped(timeout_s)

    def rotate_speed(self, speed: int, *, duration_s: float = 1.0) -> None:
        self.rotate("speed", speed, duration_s=duration_s)

    def rotate_degrees(
        self,
        degrees: float,
        *,
        movement_speed: int = 300,
        timeout_s: float = 10.0,
    ) -> None:
        self.rotate(
            "degree",
            degrees,
            movement_speed=movement_speed,
            timeout_s=timeout_s,
        )

    def rotate_steps(
        self,
        steps: int,
        *,
        movement_speed: int = 300,
        timeout_s: float = 10.0,
    ) -> None:
        self.rotate(
            "step",
            steps,
            movement_speed=movement_speed,
            timeout_s=timeout_s,
        )


class STS3215MotorGroup:
    """Move several STS3215 servos using one serial connection."""

    def __init__(self, motor_ids: list[int], *, port: str) -> None:
        if not motor_ids or len(set(motor_ids)) != len(motor_ids):
            raise ValueError("Supply a list of unique motor IDs.")
        if any(not 0 <= motor_id <= 252 for motor_id in motor_ids):
            raise ValueError("Motor IDs must be between 0 and 252.")
        self.motor_names = {motor_id: f"motor_{motor_id}" for motor_id in motor_ids}
        motors = {
            name: Motor(motor_id, "sts3215", MotorNormMode.RANGE_M100_100)
            for motor_id, name in self.motor_names.items()
        }
        self.bus = MotorDriver(port, motors=motors).bus
        self.zero_velocities = dict.fromkeys(motors, 0)
        self._needs_disarm = False

    def __enter__(self) -> Self:
        try:
            if not self.bus.is_connected:
                self.bus.connect()
        except BaseException:
            if self.bus.is_connected:
                self.bus.disconnect(disable_torque=False)
            raise
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        try:
            if self._needs_disarm:
                try:
                    self.bus.disable_torque(num_retry=0)
                except Exception:
                    # A failed motor must not prevent disabling the others.
                    for name in self.motor_names.values():
                        try:
                            self.bus.disable_torque(name, num_retry=0)
                        except Exception:
                            continue
                    raise
        finally:
            self.bus.disconnect(disable_torque=False)
            self._needs_disarm = False

    def _prepare_velocity_mode(self) -> None:
        self._needs_disarm = True
        for name in self.motor_names.values():
            self.bus.disable_torque(name, num_retry=0)
            mode = self.bus.read("Operating_Mode", name, normalize=False)
            if mode != OperatingMode.VELOCITY.value:
                self.bus.write("Operating_Mode", name, OperatingMode.VELOCITY.value, normalize=False)
                if self.bus.read("Operating_Mode", name, normalize=False) != OperatingMode.VELOCITY.value:
                    raise RuntimeError(f"{name} did not enter velocity mode.")
            self.bus.write("Goal_Velocity", name, 0, normalize=False)
        self.bus.enable_torque()
        for motor_id, name in self.motor_names.items():
            if self.bus.read("Torque_Enable", name, normalize=False) != 1:
                raise RuntimeError(f"Motor ID {motor_id} did not enable torque.")

    def _move_relative(
        self, targets: dict[str, int], speeds: dict[str, int], timeout_s: float
    ) -> None:
        steps_per_turn = STS3215Motor.STEPS_PER_REVOLUTION
        half_turn = steps_per_turn // 2
        previous_positions = {
            name: self.bus.read("Present_Position", name, normalize=False)
            for name, target in targets.items()
            if target != 0
        }
        traveled = self.zero_velocities.copy()
        stable_reads = dict.fromkeys(previous_positions, 0)
        velocities = {
            name: speeds[name] * ((target > 0) - (target < 0))
            for name, target in targets.items()
        }
        deadline = time.monotonic() + timeout_s
        self.bus.sync_write("Goal_Velocity", velocities, normalize=False)

        while time.monotonic() < deadline:
            time.sleep(0.02)
            next_velocities = self.zero_velocities.copy()
            for name, count in stable_reads.items():
                if count >= 3:
                    continue
                position = self.bus.read("Present_Position", name, normalize=False)
                delta = position - previous_positions[name]
                traveled[name] += (delta + half_turn) % steps_per_turn - half_turn
                previous_positions[name] = position
                target = targets[name]
                remaining = target - traveled[name]
                tolerance = min(3, abs(target) // 2)
                if abs(remaining) <= tolerance:
                    stable_reads[name] += 1
                else:
                    stable_reads[name] = 0
                    speed = min(speeds[name], max(10, 2 * abs(remaining)))
                    next_velocities[name] = speed if remaining > 0 else -speed

            if all(count >= 3 for count in stable_reads.values()):
                return
            if next_velocities != velocities:
                self.bus.sync_write("Goal_Velocity", next_velocities, normalize=False)
                velocities = next_velocities

        unfinished = ", ".join(
            f"ID {motor_id}: requested {targets[name]} steps, measured {traveled[name]} steps"
            for motor_id, name in self.motor_names.items()
            if name in stable_reads and stable_reads[name] < 3
        )
        raise TimeoutError(f"Group move timed out after {timeout_s:.2f}s. {unfinished}")

    def rotate(
        self,
        mode: RotationMode,
        values: list[float],
        *,
        duration_s: float = 1.0,
        movement_speeds: list[int] | None = None,
        timeout_s: float = 10.0,
    ) -> None:
        names = list(self.motor_names.values())
        if len(values) != len(names):
            raise ValueError("Supply one movement value per motor ID.")
        if mode not in ("speed", "degree", "step"):
            raise ValueError(f"Unknown mode {mode!r}.")
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Motor values must be finite.")
        limit = duration_s if mode == "speed" else timeout_s
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError("The run duration or move timeout must be finite and positive.")

        convert = STS3215Motor.degrees_to_steps if mode == "degree" else round
        targets = {
            name: STS3215Motor._validate_signed_value(convert(value), mode)
            for name, value in zip(names, values, strict=True)
        }
        if mode != "speed":
            if movement_speeds is None:
                movement_speeds = [300] * len(names)
            if len(movement_speeds) != len(names):
                raise ValueError("Supply one movement speed per motor ID.")
            speeds = {
                name: abs(STS3215Motor._validate_signed_value(speed, "movement_speed"))
                for name, speed in zip(names, movement_speeds, strict=True)
            }
            if any(speed == 0 for speed in speeds.values()):
                raise ValueError("Movement speeds must be greater than zero.")
            if not any(targets.values()):
                return

        self._prepare_velocity_mode()
        try:
            if mode == "speed":
                self.bus.sync_write("Goal_Velocity", targets, normalize=False)
                time.sleep(duration_s)
            else:
                self._move_relative(targets, speeds, timeout_s)
        finally:
            self.bus.sync_write("Goal_Velocity", self.zero_velocities, normalize=False)


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Rotate STS3215 motors on one bus using speed, degree, or step mode."
    )
    parser.add_argument("--port", required=True, help="Motor bus port, e.g. COM5")
    parser.add_argument("--id", required=True, type=int, nargs="+", help="STS3215 motor IDs")
    parser.add_argument(
        "--mode",
        required=True,
        choices=("speed", "degree", "step"),
    )
    parser.add_argument(
        "--value", required=True, type=float, nargs="+",
        help="One value for all motors or one per ID in the same order",
    )
    parser.add_argument("--duration", type=float, default=1.0)
    parser.add_argument(
        "--movement-speed", type=int, nargs="+", default=[300],
        help="One relative-move speed for all motors or one per ID",
    )
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    if len(set(args.id)) != len(args.id):
        parser.error("--id must contain unique motor IDs")
    for option, values in (("--value", args.value), ("--movement-speed", args.movement_speed)):
        if len(values) == 1:
            values *= len(args.id)
        elif len(values) != len(args.id):
            parser.error(f"{option} needs one value for all motors or one per ID")
    return args


def main() -> None:
    args = _parse_args()
    if len(args.id) > 1:
        with STS3215MotorGroup(args.id, port=args.port) as group:
            group.rotate(
                args.mode,
                args.value,
                duration_s=args.duration,
                movement_speeds=args.movement_speed,
                timeout_s=args.timeout,
            )
        return

    with STS3215Motor(args.port, args.id[0]) as motor:
        motor.rotate(
            args.mode,
            args.value[0],
            duration_s=args.duration,
            movement_speed=args.movement_speed[0],
            timeout_s=args.timeout,
        )


if __name__ == "__main__":
    main()
