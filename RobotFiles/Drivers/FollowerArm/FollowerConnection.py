"""Keep serial discovery, connection and cleanup off the WebRTC event loop."""

import logging
import threading
import time

from ..BusDiscovery import bus_roles
from ..MotorDriver import RoleDriver, bus_layout, role_names, select_role_bus
from .ManualCalibration import ManualFollower
from .FollowerArmDriver import Follower

logger = logging.getLogger(__name__)


class FollowerConnection:
    def __init__(self, config, log_dir=None, role=None):
        self.role = role
        self.config = config
        self.log_dir = log_dir
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._command = self._snapshot = None
        self._offline = {"state": "disconnected"}
        self._thread = threading.Thread(target=self._run, name="follower-connection")

    def start(self):
        logger.info("Starting follower arm worker")
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join()

    def exchange(self, leader_state=None):
        """Return telemetry from one session. Never queue commands across sessions."""
        with self._lock:
            if self._snapshot is None:
                return dict(self._offline), None
            if leader_state is not None:
                self._command = (leader_state, time.monotonic())
            return self._snapshot

    def _run(self):
        try:
            self._connect_loop()
        except Exception:
            with self._lock:
                self._offline = {"state": "fault"}
            logger.exception("Follower worker stopped")

    def _connect_loop(self):
        while not self._stop.is_set():
            device = guard = None
            try:
                device = Follower(select_role_bus(self.config, self.role))
                if self._stop.is_set():
                    return
                device.connect()
                if self._stop.is_set():
                    return
                layout = bus_layout()
                roles = bus_roles(layout.get(self.config.bus_config, next(iter(layout.values()))))
                role = next(iter(roles)) if len(roles) == 1 else self.role
                arm = RoleDriver(device, role_names(roles)[role])
                guard = ManualFollower(device, role, arm, roles[role], self.log_dir)
                while not self._stop.wait(0.02):
                    with self._lock:
                        command, self._command = self._command, None
                    if command:
                        guard.submit_leader_state(*command)
                    guard.tick()
                    status = guard.status()
                    if status["state"] == "fault":
                        if status.get("retry_connection"):
                            break
                        with self._lock:
                            self._offline = status
                        return
                    with self._lock:
                        self._snapshot = status, guard.lead_state()
            except (OSError, RuntimeError) as error:
                if guard is not None:
                    raise
                logger.warning("Follower arm unavailable (%s), retrying in 1 s", error)
            finally:
                with self._lock:
                    self._command = self._snapshot = None
                if guard is not None:
                    guard.stop()
                if device is not None and device.is_connected:
                    try:
                        device.disconnect()
                    except Exception:
                        logger.exception("Follower disconnect failed")
                        # An unplugged bus can fail to disable torque before closing.
                        if device.bus.is_connected:
                            device.bus.disconnect(disable_torque=False)
            self._stop.wait(1.0)
