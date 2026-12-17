"""Keep serial discovery, connection and cleanup off the WebRTC event loop."""

import logging
import threading

from .CollisionGuard import CollisionGuard
from .FollowerArmDriver import Follower

logger = logging.getLogger(__name__)


class FollowerConnection:
    def __init__(self, config, log_dir=None):
        self.config = config
        self.log_dir = log_dir
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._guard = None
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
            guard = self._guard
            if guard is None:
                return dict(self._offline), None
            status = guard.status()
            if status["state"] == "fault":
                return status, None
            if leader_state is not None:
                guard.submit_leader_state(leader_state)
            return status, guard.lead_state()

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
                device = Follower(self.config)  # auto port discovery happens here
                if self._stop.is_set():
                    return
                device.connect(stop=self._stop)
                if self._stop.is_set():
                    return
                guard = CollisionGuard(device, log_dir=self.log_dir)
                guard.start()
                logger.info("Waiting for first follower motor reading")
                while not self._stop.wait(0.05):
                    status = guard.status()
                    if status["state"] == "fault":
                        if status.get("retry_connection"):
                            break
                        with self._lock:
                            self._offline = status
                        return
                    # Require a successful motor read before accepting commands.
                    if self._guard is None and guard.lead_state() is not None:
                        with self._lock:
                            self._guard = guard
                        logger.info("Follower arm ready")
            except (OSError, RuntimeError) as error:
                if guard is not None:
                    raise
                logger.warning("Follower arm unavailable (%s), retrying in 1 s", error)
            finally:
                with self._lock:
                    self._guard = None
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
