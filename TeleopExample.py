from RobotFiles.Drivers.FollowerArm import Follower, FollowerRobotConfig
from RobotFiles.Drivers.FollowerArm.FollowerConnection import FollowerConnection
from RobotFiles.Drivers.LeaderArm import LeaderTeleopConfig, Leader
from RobotFiles.Drivers.LeaderArm.LeaderLock import LeaderLock
from RobotFiles.WebRTC import RobotRTC, CameraSource, SideBySide
from RobotFiles.WebRTC.RtcVideo import CAMERA_BACKEND

from pathlib import Path
import argparse
from getpass import getpass
import os
import time
import json
import uuid
from collections import deque
from urllib.parse import quote

import asyncio
import logging
import aiohttp
import psutil
from aiortc import RTCPeerConnection, RTCSessionDescription, RTCConfiguration, RTCIceServer

SERVER_URL = os.getenv("PUBLISH_URL", "https://teleopdeck.com/").rstrip("/")

## Logger start
from logging.handlers import TimedRotatingFileHandler
WORKSPACE_DIR = Path(__file__).resolve().parent
log_path = WORKSPACE_DIR / "local_logs/robot.log"
log_path.parent.mkdir(parents=True, exist_ok=True)

handler = TimedRotatingFileHandler(
    filename=log_path,
    when="M",
    interval=1,        # New file every minute
    backupCount=179,   # 179 backups + current file ≈ 3 hours
    encoding="utf-8",
)

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    handlers=[handler, logging.StreamHandler()],
    force=True,
)

class IceLogFilter(logging.Filter):
    def filter(self, record):
        message = record.getMessage()
        return not (
            "Check CandidatePair(" in message
            or "Could not bind to" in message
        )
logging.getLogger("aioice.ice").addFilter(IceLogFilter())
logger = logging.getLogger(__name__)
## Logger end

"""Global Variables Start"""
STATUS_PERIOD = 5.0
k_readFreq = 10  # (Hz) Python leader command rate and idle guard status rate
"""Global Variables End"""

_cpu_load = psutil.cpu_percent(interval=None)
_cpu_time = time.monotonic()


def cpu_load():
    """System-wide utilization across all cores, in percent."""
    global _cpu_load, _cpu_time
    now = time.monotonic()
    if now - _cpu_time >= 0.5:
        _cpu_load = psutil.cpu_percent(interval=None)
        _cpu_time = now
    return _cpu_load


async def receive_loop(rtc, arm):
    while True:
        idle = asyncio.timeout(1 / k_readFreq)
        try:
            async with idle:
                raw_control = await rtc.receive_control()
        except TimeoutError:
            if not idle.expired():
                raise
            status, _ = arm.exchange()
            rtc.send_control({"guard": status, "cpuLoad": cpu_load()})
            continue
        try:
            control = json.loads(raw_control)
        except (ValueError, TypeError):
            continue
        if not isinstance(control, dict):
            continue
        command = control if "calibrate" in control else control.get("leadState")
        if not isinstance(command, dict):
            continue

        status, pose = arm.exchange(command or None)
        reply = {"guard": status, "cpuLoad": cpu_load()}
        timestamp = control.get("timestamp")
        if type(timestamp) in (int, float) and 0 <= timestamp < float("inf"):
            reply["echo_timestamp"] = timestamp
            if pose is not None:
                reply["leadState"] = pose
        rtc.send_control(reply)


async def send_leader_commands(send_control, latest, pending_timestamps):
    last_status = time.monotonic()
    while True:
        now = time.monotonic()
        if latest["lead_state"] is not None:
            send_control({"timestamp": now, "leadState": latest["lead_state"], "cpuLoad": cpu_load()})
            pending_timestamps.append(now)
        if now - last_status >= STATUS_PERIOD:
            rtt_ms = latest["rtt_ms"] if now - latest["rtt_time"] <= 1 else None
            logger.info("Control RTT: %s", "N/A" if rtt_ms is None else f"{rtt_ms:.1f} ms")
            last_status = now
        await asyncio.sleep(1 / k_readFreq)

async def run_follower(arm, robot_name, robot_role, api_key, sources=None, backend=CAMERA_BACKEND):
    cameras = [CameraSource(source=index, backend=backend) for index in (sources or [0])]

    def set_capture(active):
        for camera in cameras:
            if active:
                camera.start()
            else:
                camera.pause()

    rtc = RobotRTC(
        on_video_active=set_capture,
        video_source = cameras[0] if len(cameras) == 1 else SideBySide(*cameras),
        SERVER_URL = SERVER_URL, 
        ROBOT_NAME = robot_name,
        ROBOT_ROLE = robot_role,
        API_KEY = api_key)

    try:
        await rtc.connect()
        await receive_loop(rtc, arm)
    finally:
        await rtc.close()
        for camera in cameras:
            await camera.close()

k_guardStatusTimeout = 1.0  # (s) without robot telemetry before the leader unlocks; the robot still holds its stop

async def lock_loop(teleop_device, lock, latest):
    # Mirror the robot's collision stop on this leader, using the guard status from its telemetry
    while True:
        # Use the robot's last guard status, unless it is too old (then act as if not stopped).
        if time.monotonic() - latest["time"] <= k_guardStatusTimeout:
            status = latest["guard"]
        else:
            status = {}
        latest["lead_state"] = None
        try:
            positions, latest["lead_state"] = teleop_device.position_sample()
            lock.update(status, positions, teleop_device.get_current())
        except Exception as error:  # a bus hiccup must not stop teleop
            logger.warning("Leader lock update failed: %s", error)
        await asyncio.sleep(0.02)

async def run_leader(teleop_device, lock, robot_name, robot_role, api_key):
    # Act as the direct client; name/role identify the follower to control
    base = SERVER_URL.replace("wss://", "https://", 1).replace("ws://", "http://", 1)
    path = f"/api/webrtc/client/offer/{quote(robot_name, safe='')}/{quote(robot_role, safe='')}"
    delay = 0.5
    while True:
        pc = None
        locker = None
        try:
            async with aiohttp.ClientSession(headers={"X-API-Key": api_key}, timeout=aiohttp.ClientTimeout(total=40)) as http:
                async with http.get(f"{base}/api/webrtc/ice-servers") as response:
                    if response.status in (401, 403):
                        raise PermissionError("API key was rejected")
                    response.raise_for_status()
                    settings = await response.json()
                pc = RTCPeerConnection(RTCConfiguration(iceServers=[RTCIceServer(**item) for item in settings["iceServers"]]))
                channel = pc.createDataChannel("teleop", ordered=False, maxRetransmits=0)
                ready = asyncio.Event()
                channel.on("open", ready.set)
                latest = {
                    "guard": {}, "time": 0.0, "lead_state": None,
                    "rtt_ms": None, "rtt_time": 0.0,
                }
                pending_timestamps = deque(maxlen=128)

                @channel.on("message")
                def on_message(message):
                    # Robot telemetry carries the collision guard's status; keep the newest one
                    try:
                        telemetry = json.loads(message)
                    except (ValueError, AttributeError):
                        return
                    if not isinstance(telemetry, dict):
                        return
                    now = time.monotonic()
                    timestamp = telemetry.get("echo_timestamp")
                    if type(timestamp) in (int, float) and timestamp in pending_timestamps:
                        pending_timestamps.remove(timestamp)
                        latest["rtt_ms"] = (now - timestamp) * 1000
                        latest["rtt_time"] = now
                    guard_status = telemetry.get("guard")
                    if isinstance(guard_status, dict):
                        latest["guard"] = guard_status
                        latest["time"] = now
                await pc.setLocalDescription(await pc.createOffer())
                async with http.ws_connect(f"{base}{path}", params={"api_key": api_key}) as ws:
                    await ws.send_json({
                        "type": "offer", "sdp": pc.localDescription.sdp,
                        "request_id": uuid.uuid4().hex, "direct_control": True,
                    })
                    answer = await ws.receive_json(timeout=40)
                    if answer["type"] == "error":
                        if not answer["retryable"]:
                            raise ValueError(answer["error"])
                        raise ConnectionError(answer["error"])
                    await pc.setRemoteDescription(RTCSessionDescription(sdp=answer["sdp"], type=answer["type"]))
                async with asyncio.timeout(30):
                    await ready.wait()
                delay = 0.5
                logger.info("Direct RTC connected to %s/%s", robot_name, robot_role)

                def send_direct(message):
                    if channel.readyState != "open":
                        raise ConnectionError("Direct control channel closed")
                    channel.send(json.dumps(message))

                locker = asyncio.create_task(lock_loop(teleop_device, lock, latest))
                await send_leader_commands(send_direct, latest, pending_timestamps)
        except (aiohttp.ClientError, ConnectionError, TimeoutError) as error:
            logger.warning("Direct RTC disconnected: %s; retrying", error)
        finally:
            if locker is not None:
                locker.cancel()
                await asyncio.gather(locker, return_exceptions=True)
                lock.release()  # no link to the robot: leave the leader free
            if pc is not None:
                await pc.close()
        await asyncio.sleep(delay)
        delay = min(delay * 2, 4)

def load_api_key():
    key_file = WORKSPACE_DIR / "APIKey.txt"
    api_key = key_file.read_text(encoding="utf-8").strip() if key_file.exists() else ""
    if not api_key:
        while not api_key:
            api_key = getpass("Enter the API key: ").strip()
        key_file.write_text(api_key + "\n", encoding="utf-8")
    return api_key


def inspect_motor(bus, motor):
    """Read raw servo registers without running the arm's connection or calibration code."""
    registers = (
        "Status", "Present_Voltage", "Present_Temperature", "Present_Current",
        "Present_Position", "Goal_Position", "Torque_Enable", "Torque_Limit",
        "Max_Torque_Limit", "Operating_Mode", "P_Coefficient", "CW_Dead_Zone",
        "CCW_Dead_Zone", "Min_Position_Limit", "Max_Position_Limit", "Homing_Offset",
    )
    try:
        bus.connect()
        for key in registers:
            print(f"{key} = {bus.read(key, motor, normalize=False)}")
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)


def main():
    ### Input
    parser = argparse.ArgumentParser(description="Connect a robot arm using automatic serial-port detection.")
    parser.add_argument("--robot-name", help="Robot name used for server routing")
    parser.add_argument("--robot-role", help="Robot role, e.g. Base")
    parser.add_argument("--backend", choices=("opencv", "picamera2"), default=CAMERA_BACKEND,
                        help="Follower camera backend: opencv for USB, picamera2 for CSI.")
    parser.add_argument("--source", type=int, action="append", metavar="INDEX",
                        help="Follower camera index (default 0). Repeat for side-by-side video.")
    parser.add_argument("--inspect-motor", metavar="JOINT", help="Read servo registers offline and exit")
    parser.add_argument("--type", choices=("Follower", "Leader"), required=True, help="Arm type")
    parser.add_argument("--bus-config", help="Entry in RobotFiles/Drivers/buses.json (defaults to arm type)")
    parser.add_argument("--port", default="auto", help="Serial port of the arm, e.g. COM6 or /dev/ttyACM0 (default: auto-detect)")
    parser.add_argument("--guard-log", action="store_true", help="Follower: write a collision-guard CSV to local_logs/")
    parser.add_argument("--lock-torque", type=float, default=50, help="Leader: holding strength while the robot is stopped, %% of max (default 50)")
    args = parser.parse_args()
    if not (args.inspect_motor or (args.robot_name and args.robot_role)):
        parser.error("--robot-name and --robot-role are required for teleoperation")
    teleop_device = None
    arm = None
    lock = None
    try:
        if args.type == "Follower":
            device_class, config_class = Follower, FollowerRobotConfig
        else:
            device_class, config_class = Leader, LeaderTeleopConfig
        profile = args.bus_config or args.type.lower()
        if args.type == "Follower" and not args.bus_config:
            from RobotFiles.Drivers.MotorDriver import bus_layout
            profile = next((name for name, roles in bus_layout().items() if args.robot_role in roles), profile)
        config = config_class(
            bus_config=profile,
            port=args.port,
            id=f"Primo{args.type}" + (f"_{profile}" if profile != args.type.lower() else ""),
            calibration_dir=Path("RobotFiles/calibration") / args.type.lower(),
        )
        if args.inspect_motor:
            inspect_motor(device_class(config).bus, args.inspect_motor)
            return

        api_key = load_api_key()
        if args.type == "Follower":
            guard_log_dir = WORKSPACE_DIR / "local_logs" if args.guard_log else None
            arm = FollowerConnection(config, role=args.robot_role, log_dir=guard_log_dir)
            arm.start()
            asyncio.run(run_follower(arm, args.robot_name, args.robot_role, api_key, args.source, args.backend))
        else:
            from RobotFiles.Drivers.MotorDriver import select_role_bus
            teleop_device = Leader(select_role_bus(config, args.robot_role))
            teleop_device.connect()
            lock = LeaderLock(teleop_device, torque_pct=args.lock_torque).start()
            asyncio.run(run_leader(teleop_device, lock, args.robot_name, args.robot_role, api_key))
        
    except KeyboardInterrupt:
        print("\nStopping...")
    

    finally:
        if arm is not None:
            arm.stop()
        if lock is not None:
            try:
                lock.close()  # leader limp again, torque limits restored
            except Exception as error:
                print(f"Leader lock cleanup failed: {error}")
        if teleop_device is not None and teleop_device.is_connected:
            teleop_device.disconnect()
        print("Shutdown complete")
            

if __name__ == "__main__":
    main()
    
    
