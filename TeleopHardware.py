"""Standalone USB motor worker and the local shared memory interface."""
import argparse
import hashlib
import json
import logging
import mmap
import os
import signal
import tempfile
import time
import threading
from contextlib import ExitStack, contextmanager
from pathlib import Path

import psutil
from filelock import FileLock, Timeout

from RobotFiles.Drivers.BusDiscovery import bus_roles, expected_ids, match_ports

HARDWARE_HZ = 50
STALE_S = 1.0
SLOT_BYTES = 65536
COMMAND = 0
TELEMETRY = SLOT_BYTES
LOG_DIR = Path(__file__).resolve().parent / "local_logs"


def parse_options(parser):
    parser.add_argument("--type", choices=("Follower", "Leader"), default="Follower")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    return args


@contextmanager
def shared_arm(args, side, role=None):
    """Map the same two slots in independently launched processes, in either order."""
    role = role or args.robot_role
    root = Path("/dev/shm") if Path("/dev/shm").is_dir() else Path(tempfile.gettempdir())
    folder = root / ("teleop-" + str(os.getuid() if hasattr(os, "getuid") else "local"))
    folder.mkdir(mode=0o700, exist_ok=True)
    key = hashlib.sha256(f"{args.type}:{role}".encode()).hexdigest()[:24]
    path = folder / key
    owner = FileLock(str(path) + "." + side)
    try:
        owner.acquire(timeout=0)
    except Timeout:
        raise SystemExit(f"{side} already running for {args.type}/{role}") from None
    try:
        lock = FileLock(str(path) + ".lock")
        with lock, path.open("a+b") as data:
            if not data.tell():
                data.truncate(2 * SLOT_BYTES)
            region = mmap.mmap(data.fileno(), 2 * SLOT_BYTES)
        with region:
            link = SharedArm(region, lock)
            own = COMMAND if side == "rtc" else TELEMETRY
            link.write(own, None)
            logging.info("Shared arm %s/%s (%s)", args.type, role, side)
            try:
                yield link
            finally:
                link.write(own, None)
    finally:
        owner.release()


class SharedArm:
    """Each slot contains the latest timestamped JSON packet, never a queue."""

    def __init__(self, region, lock):
        self.region = region
        self.lock = lock
        self.started = time.monotonic()

    def write(self, offset, value):
        data = json.dumps(value, separators=(",", ":")).encode() if value is not None else b""
        if len(data) > SLOT_BYTES - 4:
            raise ValueError("Shared arm packet too large")
        with self.lock.acquire(poll_interval=0.001):
            self.region[offset:offset+4] = bytes(4)
            self.region[offset+4:offset+4+len(data)] = data
            self.region[offset:offset+4] = len(data).to_bytes(4, "little")

    def read(self, offset):
        with self.lock.acquire(poll_interval=0.001):
            length = int.from_bytes(self.region[offset:offset+4], "little")
            data = self.region[offset+4:offset+4+length]
        if data:
            packet = json.loads(data)
            if packet[0] >= self.started and time.monotonic() - packet[0] < STALE_S:
                return packet
        return None

    def send(self, command):
        self.write(COMMAND, (time.monotonic(), command))

    def publish(self, status, pose, cpu):
        self.write(TELEMETRY, (time.monotonic(), status, pose, cpu))

    def snapshot(self):
        packet = self.read(TELEMETRY)
        return packet[1:] if packet else ({"state": "disconnected"}, None, None)


def make_device(args, name, port, roles):
    if args.type == "Follower":
        from RobotFiles.Drivers.FollowerArm import Follower as device, FollowerRobotConfig as config
    else:
        from RobotFiles.Drivers.LeaderArm import Leader as device, LeaderTeleopConfig as config
    return device(config(
        bus_config=name, port=port, active_roles=tuple(roles),
        id=f"Primo{args.type}" + ("" if name == "bus1" else f"_{name}"),
        calibration_dir=Path("RobotFiles/calibration") / args.type.lower(),
    ))


def serve_bus(args, name, port, roles, links, stop):
    from RobotFiles.Drivers.MotorDriver import RoleDriver, role_names, bus_layout
    from RobotFiles.Drivers.FollowerArm.ManualCalibration import ManualFollower
    from RobotFiles.Drivers.LeaderArm.LeaderLock import LeaderLock

    follower = args.type == "Follower"
    with ExitStack() as cleanup:
        device = make_device(args, name, port, roles)
        try:
            device.connect()
        finally:
            if device.is_connected:
                cleanup.callback(device.disconnect)

        workers = {}
        names = role_names(bus_layout()[name])
        for role in roles:
            arm = RoleDriver(device, names[role])
            if not arm.bus.motors:
                # A wheel-only role has no position controller.
                continue
            if follower:
                log_dir = LOG_DIR / role if args.guard_log else None
                guard = ManualFollower(device, role, arm, roles[role], log_dir)
                cleanup.callback(guard.stop)
            else:
                guard = LeaderLock(arm, torque_pct=args.lock_torque).start()
                cleanup.callback(guard.close)
            workers[role] = (arm, guard)

        logging.info("%s on %s ready for %s", name, port, list(roles))
        last = dict.fromkeys(roles, time.monotonic())
        cpu = psutil.cpu_percent(interval=None)
        cpu_at = time.monotonic()
        while not stop.is_set():
            now = time.monotonic()
            if now - cpu_at >= 0.5:
                cpu = psutil.cpu_percent(interval=None)
                cpu_at = now
            for role, (arm, guard) in workers.items():
                link = links[role]
                at, command = link.read(COMMAND) or (0, None)
                if follower:
                    if at > last[role]:
                        last[role] = at
                        guard.submit_leader_state(command, at)
                    guard.tick()
                    status, pose = guard.status(), guard.lead_state()
                    if status["state"] == "fault":
                        # A sibling role's transport loss must not reset a latched stop.
                        if status.get("retry_connection") and all(
                            g.status()["state"] != "stopped" and g.status().get("retry_connection", True)
                            for _, g in workers.values()
                        ):
                            raise ConnectionError(f"{role} lost the motor bus")
                        raise RuntimeError(f"{role} collision guard fault")
                else:
                    status = command or {}
                    positions, pose = arm.position_sample()
                    guard.update(status, positions, arm.get_current())
                link.publish(status, pose, cpu)
            stop.wait(max(0, 1 / HARDWARE_HZ - (time.monotonic() - now)))


def run_hardware(args):
    from RobotFiles.Drivers.MotorDriver import bus_layout, scan_ports

    layout = bus_layout()
    if args.bus_config:
        layout = {args.bus_config: layout[args.bus_config]}
    if args.robot_role:
        layout = {name: roles for name, roles in layout.items() if args.robot_role in roles}
    if not layout:
        raise SystemExit("No matching bus in buses.json")
    if len({expected_ids(roles) for roles in layout.values()}) != len(layout):
        raise SystemExit("Identical bus ID sets require separate --bus-config and --port selections")

    stop = threading.Event()
    active = {}
    failed = set()
    links = {}

    def worker(name, port, roles):
        try:
            serve_bus(args, name, port, roles, links, stop)
        except OSError as error:
            logging.warning("%s disconnected: %s", name, error)
        except Exception:
            failed.add(name)
            logging.exception("%s stopped", name)
        finally:
            for role in bus_roles(layout[name]):
                links[role].publish({"state": "fault" if name in failed else "disconnected"}, None, None)

    with ExitStack() as cleanup:
        for bus in layout.values():
            for role in bus_roles(bus):
                links[role] = cleanup.enter_context(shared_arm(args, "hardware", role))
        try:
            while True:
                active = {name: pair for name, pair in active.items() if pair[1].is_alive()}
                missing = {n: roles for n, roles in layout.items() if n not in active and n not in failed}
                if missing:
                    busy = {port for port, thread in active.values()}
                    found = scan_ports(args.port, busy)
                    for name, (port, roles) in match_ports(missing, found, args.robot_role).items():
                        logging.info("Matched %s on %s: %s", name, port, list(roles))
                        thread = threading.Thread(target=worker, args=(name, port, roles), name=name)
                        thread.start()
                        active[name] = (port, thread)
                stop.wait(1)
        finally:
            stop.set()
            for port, thread in active.values():
                thread.join()


def main():
    parser = argparse.ArgumentParser(description="Map USB motor buses and serve their RTC roles.")
    parser.add_argument("--bus-config", help="Only scan for this physical bus name")
    parser.add_argument("--robot-role", help="Require this role and serve all complete roles on its bus")
    parser.add_argument("--port", default="auto", help="Restrict discovery to this serial port")
    parser.add_argument("--guard-log", action="store_true", help="Write per-role collision guard logs")
    parser.add_argument("--lock-torque", type=float, default=50, help="Leader holding torque percentage")
    args = parse_options(parser)
    try:
        run_hardware(args)
    except KeyboardInterrupt:
        logging.info("Hardware stopped")


if __name__ == "__main__":
    main()
