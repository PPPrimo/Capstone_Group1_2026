"""Shared Feetech motor communication for the leader and follower arms."""

import json
import logging
from dataclasses import dataclass, replace
from pathlib import Path
from threading import RLock

from serial.tools import list_ports

from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus as LeRobotFeetechBus, OperatingMode
from lerobot.robots.utils import ensure_safe_goal_position
from lerobot.utils.decorators import check_if_not_connected


from .BusDiscovery import bus_roles, match_ports

logger = logging.getLogger(__name__)


def encoder_position(raw, calibration):
    """Map a reading outside a zero-based arc to its nearest endpoint."""
    if calibration.range_min:
        return raw
    value = raw % 4096
    if value > calibration.range_max:
        return 0 if 4096 - value < value - calibration.range_max else calibration.range_max
    return value


@dataclass
class JointMotor(Motor):
    velocity_only: bool = False


def position_motors(bus):
    return {name: m for name, m in bus.motors.items() if not getattr(m, "velocity_only", False)}


class FeetechMotorsBus(LeRobotFeetechBus):
    """Verify unacknowledged calibration writes without replaying motion commands."""

    def read_calibration(self):
        joints = position_motors(self)
        if len(joints) == len(self.motors):
            return super().read_calibration()
        return {
            name: MotorCalibration(
                id=m.id, drive_mode=0,
                homing_offset=self.read("Homing_Offset", name, normalize=False),
                range_min=self.read("Min_Position_Limit", name, normalize=False),
                range_max=self.read("Max_Position_Limit", name, normalize=False),
            )
            for name, m in joints.items()
        }

    def write(self, data_name, motor, value, *, normalize=True, num_retry=0):
        if data_name not in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit"):
            return super().write(data_name, motor, value, normalize=normalize, num_retry=num_retry)

        for attempt in range(3):
            try:
                return super().write(data_name, motor, value, normalize=normalize, num_retry=num_retry)
            except ConnectionError:
                # A lost status packet doesn't mean the EEPROM write failed.
                if self.read(data_name, motor, normalize=False, num_retry=2) == value:
                    return
                if attempt == 2:
                    raise
                logger.warning("%s: retrying unconfirmed %s write", motor, data_name)


def bus_layout():
    with Path(__file__).with_name("buses.json").open(encoding="utf-8") as file:
        return json.load(file)


def role_names(roles):
    roles = bus_roles(roles)
    # Keep single-role calibration keys unchanged. Multi-role buses can repeat joint names.
    return {role: {joint: f"{role}/{joint}" if len(roles) > 1 else joint for joint in specs}
            for role, specs in roles.items()}


def bus_config(name, active_roles=()):
    layout = bus_layout()
    # TeleopExample and the offline tools still use the old default profile names.
    if name in ("leader", "follower") and name not in layout:
        name = next(iter(layout))
    roles = layout[name]
    return {key: roles[role][joint] for role, names in role_names(roles).items()
            if not active_roles or role in active_roles for joint, key in names.items()}


def probe_ids(port):
    """A read-only broadcast, independent of the expected motor list."""
    bus = FeetechMotorsBus(port=port, motors={})
    try:
        bus.connect(handshake=False)
        return frozenset(bus.broadcast_ping(raise_on_error=True) or ())
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)


def scan_ports(port, busy=()):
    ports = [port] if port != "auto" else [p.device for p in list_ports.comports()]
    found = {}
    for path in ports:
        if path not in busy:
            try:
                found[path] = probe_ids(path)
            except (OSError, RuntimeError):
                continue
    return found


def select_role_bus(config, role):
    """Resolve the single-process launcher against the same role sets as TeleopHardware."""
    layout = bus_layout()
    name = config.bus_config
    if name in ("leader", "follower") and name not in layout:
        name = next(iter(layout))
    if len(bus_roles(layout[name])) == 1:
        return config
    match = match_ports({name: layout[name]}, scan_ports(config.port), role).get(name)
    if not match:
        raise ConnectionError(f"No unique {name} adapter with a complete {role} role")
    port, roles = match
    return replace(config, port=port, active_roles=tuple(roles))


class MotorDriver:
    verify_ids = False
    fixed = frozenset()  # joints left stationary during manual calibration

    def __init__(self, port, *, motors=None, calibration=None, num_read_retries=0, max_relative_target=None):
        """Create a bus using the motor definitions supplied by the arm."""
        if motors is None:
            if self.config.active_roles:
                specs = bus_config(self.config.bus_config, self.config.active_roles)
                self.verify_ids = True
            else:
                specs = bus_config(self.config.bus_config)
            norm = MotorNormMode.DEGREES if self.config.use_degrees else MotorNormMode.RANGE_M100_100
            motors = {
                name: JointMotor(spec["id"], spec["model"],
                                 MotorNormMode.RANGE_0_100 if spec.get("gripper") else norm,
                                 velocity_only=spec.get("velocity_only", False))
                for name, spec in specs.items()
            }
            for name, motor in motors.items():
                if motor.velocity_only and calibration:
                    calibration.pop(name, None)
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
        logger.info("Scanning serial ports for motor IDs %s", sorted(expected_ids))
        for port in sorted(list_ports.comports(), key=lambda item: item.device):
            logger.info("Probing motor bus on %s", port.device)
            bus = FeetechMotorsBus(port=port.device, motors=motors)
            try:
                bus.connect()  # Checks the configured models and firmware.
                # The handshake only pings configured IDs. Discover every responder.
                found_ids = set(bus.broadcast_ping(raise_on_error=True) or ())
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
        return {f"{motor}.pos": float for motor in position_motors(self.bus)}

    def connect(self):
        logger.info("Connecting to motor bus on %s", self.bus.port)
        with self._lock:
            try:
                self.bus.connect()
                if self.verify_ids:
                    # Port assignment can change between the scan and opening the device.
                    ids = set(self.bus.broadcast_ping(raise_on_error=True) or ())
                    if ids != {m.id for m in self.bus.motors.values()}:
                        raise ConnectionError(f"Motor IDs changed on {self.bus.port}: {sorted(ids)}")
            except Exception:
                if self.bus.is_connected:
                    self.bus.disconnect(disable_torque=False)
                raise

    def configure_modes(self):
        """Set modes while torque is disabled. Never restart a stored wheel speed."""
        for name, motor in self.bus.motors.items():
            if getattr(motor, "velocity_only", False):
                self.bus.write("Goal_Velocity", name, 0, normalize=False)
                self.bus.write("Operating_Mode", name, OperatingMode.VELOCITY.value)
            else:
                self.bus.write("Operating_Mode", name, OperatingMode.POSITION.value)

    def hold_position(self):
        joints = list(position_motors(self.bus))
        if joints:
            raw = self._read("Present_Position", motors=joints, normalize=False)
            self.bus.sync_write("Goal_Position", raw, normalize=False)
            self.bus.enable_torque(joints)

    def calibrate(self):
        """LeRobot interface. Calibration is controlled from the live role view."""
        raise RuntimeError("Use the Calibrate toggle in the live role view")

    @check_if_not_connected
    def disconnect(self, disable_torque=True):
        with self._lock:
            self.bus.disconnect(disable_torque)

    @check_if_not_connected
    def _read(self, register, *, normalize=True, motors=None):
        with self._lock:
            return self.bus.sync_read(register, motors, normalize=normalize, num_retry=self.num_read_retries)

    def _encoder_positions(self):
        names = list(position_motors(self.bus))
        if not names:
            return {}
        raw = self._read("Present_Position", normalize=False, motors=names)
        return {name: encoder_position(value, self.bus.calibration[name]) for name, value in raw.items()}

    def get_position(self):
        return self._local_positions(self._encoder_positions())

    def _local_positions(self, raw):
        if not raw:
            return {}
        # Use the same degrees/gripper units as LeRobot's normalized sync_read.
        motors = self.bus.motors
        values = self.bus._normalize({motors[name].id: value for name, value in raw.items()
                                      if name not in self.fixed})
        return {name: values.get(motors[name].id, 0) for name in raw}

    def position_sample(self):
        """Read once for the local guard and the calibrated percentage packet."""
        raw = self._encoder_positions()
        motors = {}
        for name, value in raw.items():
            cal = self.bus.calibration[name]
            span = cal.range_max - cal.range_min
            offset = min(span, max(0, value - cal.range_min))
            # Round to the nearest basis point (0.01%), including half-up ties.
            motors[name] = {"position_bp": (offset * 10000 + span // 2) // span if span else 0}
        return self._local_positions(raw), {"motors": motors}

    def decode_positions(self, state):
        """Map the leader's basis points onto this arm's calibrated encoder range."""
        raw = {}
        for name in position_motors(self.bus):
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
        if not self.bus.motors:
            return {}
        raw_current = self._read("Present_Current")
        # Bit 15 encodes direction. The remaining bits count 6.5 mA each.
        return {motor: (int(raw) & 0x7FFF) * 6.5 for motor, raw in raw_current.items()}

    @check_if_not_connected
    def set_position(self, positions):
        """Write targets keyed by motor name; caller applies movement limits."""
        with self._lock:
            joints = position_motors(self.bus)
            targets = {k: v for k, v in positions.items() if k in joints and k not in self.fixed}
            if targets:
                self.bus.sync_write("Goal_Position", targets)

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


class RoleBus:
    """Translate local joint names on a subset of one connected Feetech bus."""

    def __init__(self, bus, names):
        self.physical = bus
        self.names = names
        self.motors = {joint: bus.motors[key] for joint, key in names.items()}
        self.calibration = {joint: bus.calibration[key] for joint, key in names.items() if key in bus.calibration}
        self._normalize = bus._normalize

    @property
    def is_connected(self):
        return self.physical.is_connected

    def sync_read(self, register, motors=None, **kwargs):
        joints = self.names if motors is None else motors
        values = self.physical.sync_read(register, [self.names[j] for j in joints], **kwargs)
        return {j: values[self.names[j]] for j in joints}

    def sync_write(self, register, values, **kwargs):
        self.physical.sync_write(register, {self.names[j]: v for j, v in values.items()}, **kwargs)

    def read(self, register, joint, **kwargs):
        return self.physical.read(register, self.names[joint], **kwargs)

    def write(self, register, joint, value, **kwargs):
        self.physical.write(register, self.names[joint], value, **kwargs)

    def enable_torque(self, joints):
        self.physical.enable_torque([self.names[j] for j in joints])

    def disable_torque(self, joints):
        if isinstance(joints, str):
            joints = [joints]
        self.physical.disable_torque([self.names[j] for j in joints])


class RoleDriver(MotorDriver):
    def __init__(self, device, names):
        joints = position_motors(device.bus)
        self.bus = RoleBus(device.bus, {j: key for j, key in names.items() if key in joints})
        self._lock = device._lock
        self.num_read_retries = device.num_read_retries
