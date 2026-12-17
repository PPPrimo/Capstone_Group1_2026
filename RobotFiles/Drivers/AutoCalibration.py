"""Supervised STS3215 range discovery with the arm centered and supported."""

import time
from tempfile import NamedTemporaryFile
from pathlib import Path

from lerobot.motors import MotorCalibration
from lerobot.motors.feetech import OperatingMode

from .FollowerArm.CollisionGuard import k_currentLimit


POLL_S = 0.02
STALL_S = 0.20
JITTER = 2  # encoder counts
TORQUE_CAP = 150  # 15% of the STS3215 torque limit scale


class CalibrationError(Exception):
    """A powered sweep failed. Never retry it as a serial connection failure."""


def _check_cancel(stop):
    if stop is not None and stop.is_set():
        raise CalibrationError("Calibration cancelled during shutdown")


def _seek(bus, motor, start, target, *, returning=False, stop=None):
    """Advance a bounded position goal. Return (observed endpoint, stalled)."""
    direction = 1 if target > start else -1
    goal = anchor = previous = start
    began = last_motion = last_sample = time.monotonic()
    high_since = None
    limit = k_currentLimit[motor]
    while True:
        _check_cancel(stop)
        position = bus.read("Present_Position", motor, normalize=False)
        current = (bus.read("Present_Current", motor, normalize=False) & 0x7FFF) * 6.5
        now = time.monotonic()
        if now - last_sample > 0.15 or now - began > 45:
            raise TimeoutError(f"{motor}: sweep or feedback timeout")
        last_sample = now
        if not 0 <= position <= 4095 or abs(position - previous) > 80:
            raise RuntimeError(f"{motor}: unexpected position change")
        previous = position
        if current >= limit:
            raise RuntimeError(f"{motor}: current ceiling reached ({current:.0f} mA)")
        if abs(position - target) <= JITTER:
            return position, False
        if (position - anchor) * direction < -8:
            raise RuntimeError(f"{motor}: moved opposite to command")
        if (position - anchor) * direction > JITTER:
            anchor, last_motion = position, now
            high_since = None
        # Require consecutive high-current samples during the same stationary interval.
        if current < limit / 2 or (goal - position) * direction <= JITTER:
            high_since = None
        elif high_since is None:
            high_since = now
        elif now - high_since >= STALL_S:
            if returning or abs(position - start) < 32:
                raise RuntimeError(f"{motor}: blocked before completing travel")
            return position, True
        if now - last_motion > 0.8:
            raise RuntimeError(f"{motor}: no progress without a confirmed stop")
        # Limit the pending travel even if communication is interrupted.
        step = min(4, (target - goal) * direction, 32 - (goal - position) * direction)
        if step > 0 and high_since is None:
            goal += direction * step
            bus.write("Goal_Position", motor, goal, normalize=False)
        time.sleep(POLL_S)


def _measure(bus, motor, stop=None):
    saved = {key: bus.read(key, motor, normalize=False)
             for key in ("Operating_Mode", "Torque_Limit", "Goal_Velocity")}
    if saved["Operating_Mode"] != OperatingMode.POSITION.value:
        raise RuntimeError(f"{motor}: position mode required")
    center = bus.read("Present_Position", motor, normalize=False)
    if abs(center - 2047) > 32:
        raise RuntimeError(f"{motor}: moved after centering")
    cap = min(TORQUE_CAP, saved["Torque_Limit"])
    try:
        bus.write("Goal_Position", motor, center, normalize=False)
        bus.write("Goal_Velocity", motor, 200, normalize=False)
        bus.write("Torque_Limit", motor, cap, normalize=False)
        if cap <= 0 or bus.read("Torque_Limit", motor, normalize=False) != cap:
            raise RuntimeError(f"{motor}: cannot verify torque cap")
        _check_cancel(stop)
        bus.enable_torque(motor)
        low, low_stop = _seek(bus, motor, center, 0, stop=stop)
        high, high_stop = _seek(bus, motor, low, 4095, stop=stop)
        if low_stop != high_stop or not low < center - 32 < center + 32 < high:
            raise RuntimeError(f"{motor}: incomplete range, check centering and obstructions")
        _seek(bus, motor, high, center, returning=True, stop=stop)
        return (low, high) if low_stop else (0, 4095)
    finally:
        bus.disable_torque(motor, num_retry=3)
        bus.write("Goal_Velocity", motor, saved["Goal_Velocity"], normalize=False)
        bus.write("Torque_Limit", motor, saved["Torque_Limit"], normalize=False)


def calibrate_connected(device, stop=None):
    """Sweep on the existing connection before the arm starts accepting commands."""
    bus = device.bus
    try:
        _check_cancel(stop)
        bus.disable_torque()
        original = bus.read_calibration()
        previous = device.calibration
        try:
            offsets = bus.set_half_turn_homings()
            measured = {}
            for name, motor in bus.motors.items():
                print(f"Measuring {name}...", flush=True)
                low, high = _measure(bus, name, stop)
                print(f"{name}: {low} to {high}", flush=True)
                measured[name] = MotorCalibration(
                    id=motor.id, drive_mode=0, homing_offset=offsets[name],
                    range_min=low, range_max=high,
                )
            _check_cancel(stop)
            bus.write_calibration(measured)
            if bus.read_calibration() != measured:
                raise RuntimeError("Calibration readback mismatch")
            device.calibration = measured
            path = Path(device.calibration_fpath)
            with NamedTemporaryFile(dir=path.parent, delete=False) as temp:
                pending = Path(temp.name)
            try:
                device._save_calibration(pending)
                pending.replace(path)
            finally:
                pending.unlink(missing_ok=True)
        except BaseException:
            device.calibration = previous
            bus.disable_torque(num_retry=3)
            bus.write_calibration(original)
            raise
        print(f"Calibration saved to {path}")
    except CalibrationError:
        raise
    except Exception as error:
        raise CalibrationError(f"Automatic calibration failed: {error}") from error


def calibrate_ranges(device):
    """Use a dedicated bus connection, without teleop, guard or reconnect workers."""
    bus = device.bus
    print("Support the arm and secure all idle joints. Clear the full travel and cables.")
    print("Keep the power cutoff accessible. Ctrl+C cancels the sweep.")
    if input("Type START to release torque and prepare powered calibration: ").strip() != "START":
        return
    try:
        bus.connect()
        bus.disable_torque()
        if input("Center all joints, clear the arm and type MOVE to sweep: ").strip() != "MOVE":
            return
        calibrate_connected(device)
    finally:
        if bus.is_connected:
            bus.disconnect()
