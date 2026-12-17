"""Supervised STS3215 range discovery with the arm centered and supported."""

import time
from collections import deque
from pathlib import Path
from statistics import mean
from tempfile import TemporaryDirectory

from lerobot.motors import MotorCalibration
from lerobot.motors.feetech import OperatingMode

from .FollowerArm.CollisionGuard import CurrentLimit
from .MotorDriver import encoder_position


HistorySec = 3  # seconds of position history for the mean
NewPoints = 5    # consecutive new samples
StopLimit = 3    # ticks allowed on either side of the mean
Converg = 5   # each endpoint must change by fewer than this many ticks

TURN = 4096
POLL_S = 0.1
SWEEP_SPEED = 150
SWEEP_CAP = 800  # 15% torque


class CalibrationError(Exception):
    """Keep powered calibration failures out of the serial reconnect loop."""


def _check_cancel(stop):
    if stop is not None and stop.is_set():
        raise CalibrationError("Calibration cancelled")


def _signed_ticks(delta):
    return (delta + TURN // 2) % TURN - TURN // 2


class _Stillness:
    def __init__(self):
        self.history = deque()
        self.new = deque()

    def update(self, now, position):
        self.new.append((now, position))
        if len(self.new) <= NewPoints:
            return False
        self.history.append(self.new.popleft())
        cutoff = self.new[0][0] - HistorySec
        if self.history[0][0] > cutoff:
            return False
        while len(self.history) > 1 and self.history[1][0] <= cutoff:
            self.history.popleft()
        average = mean(p for _, p in self.history)
        return all(abs(p - average) <= StopLimit for _, p in self.new)


def _hold(bus, name, target=None):
    position = bus.read("Present_Position", name, normalize=False) % TURN
    # Avoid a long position-mode correction across the encoder seam.
    goal = position if target is None or abs(target - position) > TURN // 2 else target
    bus.write("Goal_Position", name, goal, normalize=False)
    bus.enable_torque(name)
    return position


def _move(bus, name, speed, monitors, stop, distance=None, target=None):
    """Move to a stop or a specified distance, then lock in position mode."""
    _check_cancel(stop)
    still = _Stillness()
    bus.disable_torque(name, num_retry=3)
    try:
        bus.write("Goal_Velocity", name, 0, normalize=False)
        bus.write("Operating_Mode", name, OperatingMode.VELOCITY.value, normalize=False)
        previous = bus.read("Present_Position", name, normalize=False)
        travel = 0
        bus.enable_torque(name)
        bus.write("Goal_Velocity", name, speed, normalize=False)
        while True:
            _check_cancel(stop)
            raw = bus.read("Present_Position", name, normalize=False)
            travel += _signed_ticks(raw - previous)
            previous = raw
            currents = bus.sync_read("Present_Current", list(monitors), normalize=False)
            now = time.monotonic()
            for motor, monitor in monitors.items():
                if monitor.tripped((currents[motor] & 0x7FFF) * 6.5, now):
                    raise CalibrationError(f"{motor}: current limit reached")
            if distance is not None and (travel - distance) * speed >= 0:
                break
            if abs(travel) >= TURN or still.update(now, travel):
                if distance is not None:
                    raise CalibrationError(f"{name}: stalled returning to center")
                break
            time.sleep(POLL_S)
    finally:
        bus.write("Goal_Velocity", name, 0, normalize=False, num_retry=3)
        bus.disable_torque(name, num_retry=3)
        bus.write("Operating_Mode", name, OperatingMode.POSITION.value, normalize=False)
    position = _hold(bus, name, target)
    return position, travel


def _measure(bus, name, monitors, stop):
    high, forward = _move(bus, name, SWEEP_SPEED, monitors, stop)
    low, reverse = _move(bus, name, -SWEEP_SPEED, monitors, stop)
    if max(abs(forward), abs(reverse)) >= TURN:
        limits = (0, TURN - 1)
        distance = _signed_ticks(2047 - low)
    else:
        span = (high - low) % TURN
        if not span:
            raise CalibrationError(f"{name}: no measurable travel")
        limits = (low, low + span)
        distance = span // 2
    if distance:
        speed = SWEEP_SPEED if distance > 0 else -SWEEP_SPEED
        _move(bus, name, speed, monitors, stop, distance, (low + distance) % TURN)
    return limits


def _stable(previous, current):
    return all(abs(_signed_ticks(a - b)) < Converg for a, b in zip(previous, current))


def _measure_ranges(bus, stop, original):
    pending = sorted(bus.motors, key=lambda n: bus.motors[n].id)
    monitors = {name: CurrentLimit() for name in pending}
    ranges = {}
    saved = {}
    try:
        for name in pending:
            _check_cancel(stop)
            limit = bus.read("Torque_Limit", name, normalize=False)
            saved[name] = limit, bus.read("Goal_Velocity", name, normalize=False)
            bus.write("Operating_Mode", name, OperatingMode.POSITION.value, normalize=False)
            bus.write("Torque_Limit", name, min(limit, SWEEP_CAP), normalize=False)
            _hold(bus, name)

        trial = 0
        while pending:
            trial += 1
            remaining = []
            for name in pending:
                print(f"Pass {trial}: measuring {name}...", flush=True)
                previous = ranges.get(name)
                current = ranges[name] = _measure(bus, name, monitors, stop)
                stable = previous is not None and _stable(previous, current)
                print(f"{name}: limits {current}, holding center, stable={stable}", flush=True)
                if not stable:
                    remaining.append(name)
            pending = remaining
    finally:
        bus.disable_torque(num_retry=3)
        for name, (limit, velocity) in saved.items():
            bus.write("Goal_Velocity", name, velocity, normalize=False)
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
    if input("Type START to start powered calibration: ").strip() != "START":
        return
    try:
        bus.connect()
        calibrate_connected(device)
    finally:
        if bus.is_connected:
            bus.disconnect()
