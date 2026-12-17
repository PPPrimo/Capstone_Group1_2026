"""Supervised STS3215 range discovery with the arm centered and supported."""

import time
from collections import deque
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory

from lerobot.motors import MotorCalibration
from lerobot.motors.feetech import OperatingMode

from .FollowerArm.CollisionGuard import CurrentLimit
from .MotorDriver import encoder_position


TURN = 4096
POLL_S = 0.02
STALL_S = 1.0  # Continuous stillness at either end of a sweep.
SWEEP_SPEED = 150  # signed raw Goal_Velocity
JITTER = 2  # encoder counts
SWEEP_CAP = 150  # 15% during sweeps and center holds
MAX_PASSES = 6


class CalibrationError(Exception):
    """A powered sweep failed. Never retry it as a serial connection failure."""


def _check_cancel(stop):
    if stop is not None and stop.is_set():
        raise CalibrationError("Calibration cancelled during shutdown")


def _set_torque_limit(bus, motor, saved_limit):
    limit = min(SWEEP_CAP, saved_limit, bus.read("Max_Torque_Limit", motor, normalize=False))
    bus.write("Torque_Limit", motor, limit, normalize=False)
    if limit <= 0 or bus.read("Torque_Limit", motor, normalize=False) != limit:
        raise RuntimeError(f"{motor}: cannot verify torque limit {limit}")


def _signed_ticks(delta):
    """Shortest signed change across the 4095/0 rollover."""
    return (delta + TURN // 2) % TURN - TURN // 2


def _sweep(bus, motor, start, speed, monitors, stop, target=None):
    """Return the unwrapped endpoint, or None after one continuous revolution."""
    _check_cancel(stop)
    position = previous = start
    low = high = start
    recent = deque(maxlen=6)
    began = last_motion = last_sample = time.monotonic()
    try:
        bus.write("Goal_Velocity", motor, speed, normalize=False)
        while True:
            _check_cancel(stop)
            raw = bus.read("Present_Position", motor, normalize=False)
            currents = bus.sync_read("Present_Current", list(monitors), normalize=False)
            now = time.monotonic()
            if now - last_sample > 0.15 or now - began > 45:
                raise TimeoutError(f"{motor}: sweep or feedback timeout")
            last_sample = now
            for name, monitor in monitors.items():
                current = (currents[name] & 0x7FFF) * 6.5
                if monitor.tripped(current, now):
                    raise RuntimeError(f"{name}: current ceiling reached ({current:.0f} mA)")

            delta = _signed_ticks(raw - previous)
            if abs(delta) > 80:
                raise RuntimeError(f"{motor}: unexpected position change ({previous} to {raw})")
            previous = raw
            position += delta
            recent.append(position)
            if target is not None:
                if (position - target) * speed >= 0:
                    return position
                if (position - start) * speed < -80 * abs(speed):
                    raise RuntimeError(f"{motor}: missed center")
            elif abs(position - start) >= TURN:
                return None

            # Ignore a band of ±2 counts. Motion in either direction restarts the timer.
            low, high = min(low, position), max(high, position)
            if high - low > 2 * JITTER:
                low = high = position
                last_motion = now
            elif now - last_motion >= STALL_S:
                if target is not None:
                    raise RuntimeError(f"{motor}: stalled returning to center")
                return round(median(recent))
            time.sleep(POLL_S)
    finally:
        bus.write("Goal_Velocity", motor, 0, normalize=False, num_retry=3)


def _measure(bus, motor, stop=None, monitors=None):
    if monitors is None:
        monitors = {motor: CurrentLimit()}
    saved = {key: bus.read(key, motor, normalize=False)
             for key in ("Operating_Mode", "Torque_Limit", "Goal_Velocity")}
    if saved["Operating_Mode"] != OperatingMode.POSITION.value:
        raise RuntimeError(f"{motor}: position mode required")
    position_origin = bus.read("Present_Position", motor, normalize=False)
    midpoint = None
    try:
        bus.write("Goal_Velocity", motor, 0, normalize=False)
        bus.write("Operating_Mode", motor, OperatingMode.VELOCITY.value, normalize=False)
        if bus.read("Operating_Mode", motor, normalize=False) != OperatingMode.VELOCITY.value:
            raise CalibrationError(f"{motor}: velocity mode unavailable")
        # Compare stationary readings with torque off. Sweep only in velocity-mode coordinates.
        center = bus.read("Present_Position", motor, normalize=False)
        origin_shift = _signed_ticks(position_origin - center)
        if abs(origin_shift) > JITTER:
            print(f"{motor}: position mode={position_origin}, velocity mode={center}", flush=True)
        _set_torque_limit(bus, motor, saved["Torque_Limit"])
        _check_cancel(stop)
        bus.enable_torque(motor)
        high = _sweep(bus, motor, center, SWEEP_SPEED, monitors, stop)
        low = None
        if high is not None:
            print(f"{motor}: upper stop at {high}, reversing", flush=True)
            low = _sweep(bus, motor, high, -SWEEP_SPEED, monitors, stop)

        # Return along the measured arc before switching to position hold.
        if low is None or high - low >= TURN - 1:
            limits = (0, TURN - 1)
            start = bus.read("Present_Position", motor, normalize=False)
            distance = _signed_ticks(2047 - origin_shift - start)
        else:
            if high - low < 64:
                raise RuntimeError(f"{motor}: blocked before completing travel in either direction")
            limits = (low + origin_shift, high + origin_shift)
            start, distance = low, (high - low) // 2
        if abs(distance) > JITTER:
            speed = SWEEP_SPEED if distance > 0 else -SWEEP_SPEED
            _sweep(bus, motor, start, speed, monitors, stop, target=start + distance)
        midpoint = (sum(limits) // 2) % TURN
        return limits
    finally:
        bus.disable_torque(motor, num_retry=3)
        bus.write("Operating_Mode", motor, saved["Operating_Mode"], normalize=False)
        if bus.read("Operating_Mode", motor, normalize=False) != OperatingMode.POSITION.value:
            raise CalibrationError(f"{motor}: position mode not restored")
        position = bus.read("Present_Position", motor, normalize=False) % TURN
        # Never command a long position-mode correction across encoder rollover.
        if midpoint is not None and abs(midpoint - position) <= 80:
            position = midpoint
        bus.write("Goal_Position", motor, position, normalize=False)
        bus.write("Goal_Velocity", motor, saved["Goal_Velocity"], normalize=False)
        bus.write("Torque_Limit", motor, saved["Torque_Limit"], normalize=False)
        if midpoint is not None and abs(_signed_ticks(midpoint - position)) > 80:
            raise CalibrationError(f"{motor}: failed to return to center")


def _stable(previous, current):
    low, high = previous
    span = high - low
    # Align both endpoints to the same revolution before comparing them.
    low_shift = _signed_ticks(current[0] - low)
    high_shift = low_shift + (current[1] - current[0]) - span
    return 100 * (abs(low_shift) + abs(high_shift)) < span


def _measure_ranges(bus, stop, original):
    pending = sorted(bus.motors, key=lambda name: bus.motors[name].id)
    ranges = {}
    monitors = {}
    limits = {}
    try:
        for attempt in range(1, MAX_PASSES + 1):
            remaining = []
            for name in pending:
                _check_cancel(stop)
                print(f"Pass {attempt}: measuring {name}...", flush=True)
                if name in monitors:
                    bus.disable_torque(name, num_retry=3)
                else:
                    monitors[name] = CurrentLimit()
                    limits[name] = bus.read("Torque_Limit", name, normalize=False)
                previous = ranges.get(name)
                low, high = ranges[name] = _measure(bus, name, stop, monitors)
                _check_cancel(stop)
                _set_torque_limit(bus, name, limits[name])
                bus.enable_torque(name)
                stable = previous is not None and _stable(previous, ranges[name])
                print(f"{name}: limits {low} to {high}, holding center, stable={stable}", flush=True)
                if not stable:
                    remaining.append(name)
            if not remaining:
                break
            pending = remaining
        else:
            raise CalibrationError(f"Limits did not converge after {MAX_PASSES} passes")
    finally:
        bus.disable_torque(num_retry=3)
        for name, limit in limits.items():
            bus.write("Torque_Limit", name, limit, normalize=False)

    measured = {}
    for name, motor in bus.motors.items():
        low, high = ranges[name]
        span = high - low
        # Reported position = physical encoder - existing servo offset.
        offset = _signed_ticks(original[name].homing_offset + low)
        if offset == -2048:  # Sign-magnitude register only accepts ±2047.
            offset += 1
            span -= 1
        print(f"{name}: 0 to {span}", flush=True)
        measured[name] = MotorCalibration(
            id=motor.id, drive_mode=0, homing_offset=offset, range_min=0, range_max=span,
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
    # Measurement leaves calibration registers untouched. Roll back only a failed commit.
    measured = _measure_ranges(bus, stop, original)
    _check_cancel(stop)
    try:
        bus.write_calibration(measured)
        if bus.read_calibration() != measured:
            raise CalibrationError("Calibration readback mismatch")

        # The old position goals are in the previous coordinate system.
        for motor, cal in measured.items():
            raw = bus.read("Present_Position", motor, normalize=False)
            bus.write("Goal_Position", motor, encoder_position(raw, cal), normalize=False)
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
        if input("Clear the arm and type MOVE to sweep: ").strip() != "MOVE":
            return
        calibrate_connected(device)
    finally:
        if bus.is_connected:
            bus.disconnect()
