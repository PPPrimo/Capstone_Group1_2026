"""Shared Feetech motor communication for the leader and follower arms."""

from threading import RLock

from serial.tools import list_ports

from lerobot.motors.feetech import FeetechMotorsBus
from lerobot.robots.utils import ensure_safe_goal_position
from lerobot.utils.decorators import check_if_not_connected


class MotorDriver:

    def __init__(self, port, *, motors, calibration=None, num_read_retries=0, max_relative_target=None):
        """Create a bus using the motor definitions supplied by the arm."""
        if not motors:
            raise ValueError("At least one motor must be defined for the bus")
        if port == "auto":
            port = self.find_port(motors)
        self.bus = FeetechMotorsBus(port=port, motors=motors, calibration=calibration)
        self.num_read_retries = num_read_retries
        self.max_relative_target = max_relative_target
        self._lock = RLock()

    @staticmethod
    def find_port(motors):
        """Find the unique port with exactly the configured motor IDs and models.

        Probing does not change motor settings or disable torque. Identical arms
        cannot be distinguished by their motor IDs/models; specify a port when
        more than one attached bus matches.
        """
        if not motors:
            raise ValueError("At least one motor must be defined for port discovery")

        expected_ids = {motor.id for motor in motors.values()}
        matches = []
        failures = []
        for port in sorted(list_ports.comports(), key=lambda item: item.device):
            bus = FeetechMotorsBus(port=port.device, motors=motors)
            try:
                bus.connect()  # Checks the configured models and firmware.
                # The handshake only pings configured IDs. Discover every responder.
                detected = bus.broadcast_ping(raise_on_error=True)
                if not detected:
                    raise ConnectionError("No motor IDs returned by broadcast ping")
                found_ids = set(detected)
                if found_ids != expected_ids:
                    raise RuntimeError(
                        f"Detected motor IDs {sorted(found_ids)}, "
                        f"unexpected IDs {sorted(found_ids - expected_ids)}, "
                        f"missing IDs {sorted(expected_ids - found_ids)}"
                    )
            except (OSError, RuntimeError) as exc:
                failures.append(f"{port.device}: {exc}")
            else:
                matches.append(port.device)
            finally:
                # A failed handshake can leave the serial port open too.
                if bus.is_connected:
                    bus.disconnect(disable_torque=False)

        if not matches:
            details = "; ".join(failures) or "No serial ports were detected."
            raise ConnectionError(f"No serial port matched the configured motors. {details}")

        if len(matches) > 1:
            raise RuntimeError(f"Multiple matching buses: {', '.join(matches)}. Specify --port.")
        return matches[0]

    @property
    def is_connected(self):
        return self.bus.is_connected

    @property
    def is_calibrated(self):
        return self.bus.is_calibrated

    @property
    def action_features(self):
        return {f"{motor}.pos": float for motor in self.bus.motors}

    def connect(self):
        with self._lock:
            self.bus.connect()

    def _calibrate_if_needed(self, stop=None):
        if self.is_calibrated:
            return
        from .AutoCalibration import calibrate_connected

        print("Missing or mismatched calibration. Starting powered range sweep.", flush=True)
        calibrate_connected(self, stop)

    @check_if_not_connected
    def disconnect(self, disable_torque=True):
        with self._lock:
            self.bus.disconnect(disable_torque)

    @check_if_not_connected
    def _read(self, register):
        with self._lock:
            return self.bus.sync_read(register, num_retry=self.num_read_retries)

    def get_position(self):
        return self._read("Present_Position")

    def _local_positions(self, raw):
        # Use the same degrees/gripper units as LeRobot's normalized sync_read.
        motors = self.bus.motors
        values = self.bus._normalize({motors[name].id: value for name, value in raw.items()})
        return {name: values[motors[name].id] for name in raw}

    @check_if_not_connected
    def position_sample(self):
        """Read once for the local guard and the calibrated percentage packet."""
        with self._lock:
            raw = self.bus.sync_read("Present_Position", normalize=False, num_retry=self.num_read_retries)
        motors = {}
        for name, value in raw.items():
            cal = self.bus.calibration[name]
            span = cal.range_max - cal.range_min
            if span <= 0:
                raise ValueError(f"Invalid calibration range for {name}")
            offset = min(span, max(0, value - cal.range_min))
            # Round to the nearest basis point (0.01%), including half-up ties.
            motors[name] = {"position_bp": (offset * 10000 + span // 2) // span}
        return self._local_positions(raw), {"motors": motors}

    def decode_positions(self, state):
        """Map the leader's basis points onto this arm's calibrated encoder range."""
        raw = {}
        for name in self.bus.motors:
            bp = state["motors"][name]["position_bp"]
            if type(bp) is not int or not 0 <= bp <= 10000:
                raise ValueError(f"Invalid position for {name}")
            cal = self.bus.calibration[name]
            raw[name] = bp / 10000 * (cal.range_max - cal.range_min) + cal.range_min
        return self._local_positions(raw)

    def get_velocity(self):
        """Read every motor's velocity in native Feetech register units."""
        return self._read("Present_Velocity")

    def get_acceleration(self):
        """Read every motor's configured acceleration, not measured acceleration."""
        return self._read("Acceleration")

    def get_current(self):
        """Read each motor's current magnitude in milliamps."""
        raw_current = self._read("Present_Current")
        # Bit 15 encodes direction. The remaining bits count 6.5 mA each.
        return {motor: (int(raw) & 0x7FFF) * 6.5 for motor, raw in raw_current.items()}

    @check_if_not_connected
    def set_position(self, positions):
        """Write targets keyed by motor name; caller applies movement limits."""
        with self._lock:
            self.bus.sync_write("Goal_Position", positions)

    def get_action(self):
        """Read all bus positions using LeRobot's ``<motor>.pos`` keys."""
        return {f"{motor}.pos": value for motor, value in self.get_position().items()}

    @check_if_not_connected
    def send_action(self, action):
        """Send position targets, applying the arm's configured relative limit."""
        positions = {key.removesuffix(".pos"): value for key, value in action.items() if key.endswith(".pos")}
        if positions:
            if self.max_relative_target is not None:
                present = self.get_position()
                positions = ensure_safe_goal_position(
                    {motor: (goal, present[motor]) for motor, goal in positions.items()},
                    self.max_relative_target,
                )
            self.set_position(positions)
        return {f"{motor}.pos": value for motor, value in positions.items()}

    @check_if_not_connected
    def send_velocity(self, velocities):
        """Write targets keyed by motor name in native Feetech velocity units.

        The arm owns operating-mode configuration. In position mode this register
        controls movement speed; constant-speed operation requires velocity mode.
        """
        with self._lock:
            self.bus.sync_write("Goal_Velocity", velocities)
        return dict(velocities)

    def setup_motors(self):
        """Assign the configured IDs with one motor connected at a time."""
        for motor in reversed(self.bus.motors):
            input(f"Connect the controller board to the '{motor}' motor only and press enter.")
            self.bus.setup_motor(motor)
            print(f"'{motor}' motor id set to {self.bus.motors[motor].id}")
