"""One follower role owns either a collision guard or a hand-guided recorder."""
import json
import logging
import secrets
import time
from dataclasses import asdict

from lerobot.motors import MotorCalibration

from .CollisionGuard import CollisionGuard


def ticks(delta):
    return (delta + 2048) % 4096 - 2048


class ManualFollower:
    def __init__(self, device, role, arm, definition, log_dir=None):
        self.arm = arm
        self.bus = arm.bus
        self.definition = definition
        self.path = device.calibration_dir / f"manual_{role}.json"
        self.log_dir = log_dir
        self.guard = None
        self.positions = None
        self.token = secrets.token_hex(8)
        self.request = None
        self.saved = False
        try:
            saved = json.loads(self.path.read_text())
            if saved["definition"] != definition:
                return
            calibration = {j: MotorCalibration(**data) for j, data in saved["ranges"].items()}
        except (FileNotFoundError, ValueError, KeyError, TypeError):
            return
        if calibration.keys() == self.bus.motors.keys() and all(
            c.id == self.bus.motors[j].id and c.homing_offset == self.bus.read("Homing_Offset", j, normalize=False)
            for j, c in calibration.items()
        ):
            self._activate(calibration)

    def _activate(self, calibration):
        self.bus.calibration.update(calibration)
        self.bus.physical.calibration.update({self.bus.names[j]: c for j, c in calibration.items()})
        self.arm.fixed = {j for j, c in calibration.items() if c.range_max == c.range_min}
        self.guard = CollisionGuard(self.arm, log_dir=self.log_dir).start()

    def _read(self):
        return self.bus.sync_read("Present_Position", normalize=False)

    def _start(self):
        self.saved = False
        self.offsets = {j: self.bus.read("Homing_Offset", j, normalize=False) for j in self.bus.motors}
        self.positions = self._read()
        self.low = self.positions.copy()
        self.high = self.positions.copy()
        self.bus.disable_torque(list(self.positions))

    def _sample(self):
        for j, raw in self._read().items():
            self.positions[j] += ticks(raw - self.positions[j])
            self.low[j] = min(self.low[j], self.positions[j])
            self.high[j] = max(self.high[j], self.positions[j])

    def _lock(self):
        self.arm.hold_position()
        self.positions = None
        # Ignore delayed unlock packets from the previous recording.
        self.token = secrets.token_hex(8)
        self.request = None

    def _finish(self):
        calibration = {}
        try:
            self._sample()
            for j, motor in self.bus.motors.items():
                span = min(4095, self.high[j] - self.low[j])
                offset = self.offsets[j]
                if span:
                    # Feetech reports physical position minus its signed 11-bit offset.
                    offset = ticks(offset + self.low[j])
                    if offset == -2048:
                        offset += 1
                        span -= 1
                calibration[j] = MotorCalibration(id=motor.id, drive_mode=0, homing_offset=offset,
                                                   range_min=0, range_max=span)
            # EEPROM is writable only while released. Never program a zero travel limit.
            self.bus.physical.write_calibration({self.bus.names[j]: c for j, c in calibration.items()
                                                 if c.range_max}, cache=False)
        finally:
            self._lock()
        data = {"definition": self.definition, "ranges": {j: asdict(c) for j, c in calibration.items()}}
        pending = self.path.with_suffix(".tmp")
        try:
            pending.write_text(json.dumps(data, indent=2))
            pending.replace(self.path)
        except OSError:
            logging.exception("Arm locked, could not save %s", self.path)
            return
        self._activate(calibration)
        self.saved = True

    def submit_leader_state(self, command, received_at=None):
        if "calibrate" in command:
            if command.get("token") == self.token:
                self.request = (command["calibrate"], received_at or time.monotonic())
        elif self.guard:
            self.guard.submit_leader_state(command, received_at)

    def tick(self):
        enabled, at = self.request or (False, 0)
        expired = time.monotonic() - at >= 1
        if self.guard:
            if not enabled or expired:
                return
            if self.guard.status()["state"] in ("fault", "stopped"):
                return
            self.guard.stop()
            self.guard = None
        with self.arm._lock:
            if enabled and expired:
                if self.positions is not None:
                    self._lock()
            elif enabled:
                if self.positions is None:
                    self._start()
                else:
                    self._sample()
            elif self.positions is not None:
                self._finish()

    def status(self):
        status = self.guard.status() if self.guard else {"state": "holding"}
        if self.positions is not None:
            status["state"] = "calibrating"
        status.update(calibrationRequired=self.guard is None, calibrating=self.positions is not None,
                      calibrationToken=self.token, calibrationSaved=self.saved)
        return status

    def lead_state(self):
        return self.guard.lead_state() if self.guard else None

    def stop(self):
        if self.guard:
            self.guard.stop()
        elif self.positions is not None:
            with self.arm._lock:
                self._lock()
