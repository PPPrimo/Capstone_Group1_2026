"""Supervised STS3215 range discovery with the arm centered and supported."""

import time
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

from lerobot.motors import MotorCalibration
from lerobot.motors.feetech import OperatingMode

from .FollowerArm.CollisionGuard import CurrentLimit


POLL_S = 0.02
STALL_S = 1.0  # Continuous stillness during sweeps, returns and edge backoff.
SWEEP_SPEED = 150  # signed raw Goal_Velocity
JITTER = 2  # encoder counts
EDGE_BACKOFF = round(10 * 4095 / 360)  # 10 degrees
SWEEP_CAP = 150  # 15% while probing for mechanical stops
RETURN_CAP = 800  # 80% for backoff and return moves


class CalibrationError(Exception):
    """A powered sweep failed. Never retry it as a serial connection failure."""


def _check_cancel(stop):
    if stop is not None and stop.is_set():
        raise CalibrationError("Calibration cancelled during shutdown")


def _set_torque_limit(bus, motor, limit):
    bus.write("Torque_Limit", motor, limit, normalize=False)
    if limit <= 0 or bus.read("Torque_Limit", motor, normalize=False) != limit:
        raise RuntimeError(f"{motor}: cannot verify torque limit {limit}")


def _seek(bus, motor, start, target, *, returning=False, stop=None, monitor=None):
    """Run at signed speed until the target is crossed or encoder progress stops."""
    direction = 1 if target > start else -1
    _check_cancel(stop)
    monitor = monitor or CurrentLimit()
    if returning:
        sweep_limit = bus.read("Torque_Limit", motor, normalize=False)
        maximum = bus.read("Max_Torque_Limit", motor, normalize=False)
        _set_torque_limit(bus, motor, min(RETURN_CAP, maximum))

    # Track position across the 4095/0 transition, including coast after a stop.
    position = previous = anchor = start
    began = last_motion = last_sample = time.monotonic()
    moving = False
    try:
        while True:
            _check_cancel(stop)
            raw = bus.read("Present_Position", motor, normalize=False)
            current = (bus.read("Present_Current", motor, normalize=False) & 0x7FFF) * 6.5
            now = time.monotonic()
            if now - last_sample > 0.15 or now - began > 45:
                raise TimeoutError(f"{motor}: sweep or feedback timeout")
            last_sample = now
            if monitor.tripped(current, now):
                raise RuntimeError(f"{motor}: current ceiling reached ({current:.0f} mA)")

            delta = (raw - previous + 2048) % 4096 - 2048
            if abs(delta) > 80:
                raise RuntimeError(f"{motor}: unexpected position change")
            previous = raw
            position += delta
            if (target - position) * direction <= JITTER:
                return min(4095, max(0, position)), False

            progress = (position - anchor) * direction
            if progress < -8:
                raise RuntimeError(f"{motor}: moved opposite to command")
            if progress > JITTER:
                anchor, last_motion = position, now
            elif now - last_motion >= STALL_S:
                if returning:
                    raise RuntimeError(f"{motor}: blocked before completing travel "
                                       f"(position={position}, target={target})")
                return position, True

            if not moving:
                bus.write("Goal_Velocity", motor, direction * SWEEP_SPEED, normalize=False)
                moving = True
            time.sleep(POLL_S)
    finally:
        bus.write("Goal_Velocity", motor, 0, normalize=False, num_retry=3)
        if returning:
            _set_torque_limit(bus, motor, sweep_limit)


def _sweep_start(motor, center, seek):
    """Probe both directions before committing to a full sweep."""
    for direction in (-1, 1):
        pos, stalled = seek(center, center + direction * 16)
        if stalled:
            target = pos - direction * EDGE_BACKOFF
            print(f"{motor}: starting at {pos}, backing off 10 degrees to {target}", flush=True)
            seek(pos, target, returning=True)
            return target
        seek(pos, center, returning=True)
    return center


def _measure(bus, motor, stop=None, *, offsets=None):
    saved = {key: bus.read(key, motor, normalize=False)
             for key in ("Operating_Mode", "Torque_Limit", "Goal_Velocity")}
    if saved["Operating_Mode"] != OperatingMode.POSITION.value:
        raise RuntimeError(f"{motor}: position mode required")
    center = bus.read("Present_Position", motor, normalize=False)
    if abs(center - 2047) > 32:
        raise RuntimeError(f"{motor}: moved after centering")
    cap = min(SWEEP_CAP, saved["Torque_Limit"], bus.read("Max_Torque_Limit", motor, normalize=False))
    try:
        bus.write("Goal_Velocity", motor, 0, normalize=False)
        bus.write("Operating_Mode", motor, OperatingMode.VELOCITY.value, normalize=False)
        if bus.read("Operating_Mode", motor, normalize=False) != OperatingMode.VELOCITY.value:
            raise CalibrationError(f"{motor}: velocity mode unavailable")
        _set_torque_limit(bus, motor, cap)
        _check_cancel(stop)
        bus.enable_torque(motor)
        seek = partial(_seek, bus, motor, stop=stop, monitor=CurrentLimit())
        center = _sweep_start(motor, center, seek)
        low, low_stop = seek(center, 0)
        print(f"{motor}: minimum {low}, returning to {center}", flush=True)
        seek(low, center, returning=True)
        high, high_stop = seek(center, 4095)
        print(f"{motor}: maximum {high}, returning to {center}", flush=True)
        seek(high, center, returning=True)
        if high - low < 64:
            raise RuntimeError(f"{motor}: blocked before completing travel in either direction")
        if low_stop == high_stop:
            return (low, high) if low_stop else (0, 4095)

        # Only one encoder edge was reached. Recenter inside the measured arc once.
        if offsets is None:
            raise RuntimeError(f"{motor}: incomplete range after centering")
        seek(center, (low + high) // 2, returning=True)
    finally:
        bus.disable_torque(motor, num_retry=3)
        bus.write("Operating_Mode", motor, saved["Operating_Mode"], normalize=False)
        if bus.read("Operating_Mode", motor, normalize=False) != OperatingMode.POSITION.value:
            raise CalibrationError(f"{motor}: position mode not restored")
        position = bus.read("Present_Position", motor, normalize=False)
        bus.write("Goal_Position", motor, position, normalize=False)
        bus.write("Goal_Velocity", motor, saved["Goal_Velocity"], normalize=False)
        bus.write("Torque_Limit", motor, saved["Torque_Limit"], normalize=False)

    _check_cancel(stop)
    offsets[motor] = bus.set_half_turn_homings([motor])[motor]
    return _measure(bus, motor, stop)


def _measure_ranges(bus, stop):
    offsets = bus.set_half_turn_homings()
    measured = {}
    for name, motor in bus.motors.items():
        print(f"Measuring {name}...", flush=True)
        low, high = _measure(bus, name, stop, offsets=offsets)
        print(f"{name}: {low} to {high}", flush=True)
        measured[name] = MotorCalibration(
            id=motor.id, drive_mode=0, homing_offset=offsets[name],
            range_min=low, range_max=high,
        )
    return measured


def calibrate_connected(device, stop=None):
    """Commit measured ranges only after every joint and the readback succeed."""
    _check_cancel(stop)
    try:
        _run_calibration(device, stop)
    except (OSError, RuntimeError) as error:
        # A serial failure during a sweep or rollback must not trigger a retry.
        raise CalibrationError(f"Automatic calibration failed: {error}") from error


def _run_calibration(device, stop):
    bus = device.bus
    bus.disable_torque()
    original = bus.read_calibration()
    previous = device.calibration
    try:
        measured = _measure_ranges(bus, stop)
        _check_cancel(stop)
        bus.write_calibration(measured)
        if bus.read_calibration() != measured:
            raise CalibrationError("Calibration readback mismatch")

        device.calibration = measured
        path = Path(device.calibration_fpath)
        with TemporaryDirectory(dir=path.parent) as folder:
            pending = Path(folder) / path.name
            device._save_calibration(pending)
            pending.replace(path)
    except BaseException:
        device.calibration = previous
        bus.disable_torque(num_retry=3)
        bus.write_calibration(original)
        raise
    print(f"Calibration saved to {path}")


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
