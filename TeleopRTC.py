"""WebRTC, camera capture and network messages. No serial device access."""
import argparse
import asyncio
from getpass import getpass
from pathlib import Path
import json
import logging
import os
import time
import uuid
from collections import deque
from urllib.parse import quote

import aiohttp
from aiortc import RTCPeerConnection, RTCSessionDescription, RTCConfiguration, RTCIceServer

from TeleopHardware import parse_options, shared_arm
from RobotFiles.WebRTC import RobotRTC, CameraSource, SideBySide
from RobotFiles.WebRTC.RtcVideo import CAMERA_BACKEND
from RobotFiles.WebRTC.Telemetry import cpu_load

logger = logging.getLogger(__name__)
SERVER_URL = os.getenv("PUBLISH_URL", "https://teleopdeck.com/").rstrip("/")

STATUS_PERIOD = 5.0
CONTROL_HZ = 10


async def receive_loop(rtc, link):
    while True:
        idle = asyncio.timeout(1 / CONTROL_HZ)
        try:
            async with idle:
                raw_control = await rtc.receive_control()
        except TimeoutError:
            if not idle.expired():
                raise
            status, _ = link.snapshot()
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

        status, pose = link.snapshot()
        if command and status["state"] != "disconnected":
            link.send(command)
        reply = {"guard": status, "cpuLoad": cpu_load()}
        timestamp = control.get("timestamp")
        if type(timestamp) in (int, float) and 0 <= timestamp < float("inf"):
            reply["echo_timestamp"] = timestamp
            if pose is not None:
                reply["leadState"] = pose
        rtc.send_control(reply)


async def send_leader_commands(link, send_control, latest, pending_timestamps):
    last_status = time.monotonic()
    while True:
        now = time.monotonic()
        _, pose = link.snapshot()
        send_control({"timestamp": now, "leadState": pose or {}, "cpuLoad": cpu_load()})
        pending_timestamps.append(now)
        if now - last_status >= STATUS_PERIOD:
            rtt_ms = latest["rtt_ms"] if now - latest["rtt_time"] <= 1 else None
            logger.info("Control RTT: %s", "N/A" if rtt_ms is None else f"{rtt_ms:.1f} ms")
            last_status = now
        await asyncio.sleep(1 / CONTROL_HZ)


async def run_follower(link, robot_name, robot_role, api_key, sources=None, backend=CAMERA_BACKEND):
    cameras = [CameraSource(source=index, backend=backend) for index in (sources or [0])]

    def set_capture(active):
        for camera in cameras:
            if active:
                camera.start()
            else:
                camera.pause()

    rtc = RobotRTC(
        on_video_active=set_capture,
        video_source=cameras[0] if len(cameras) == 1 else SideBySide(*cameras),
        SERVER_URL=SERVER_URL,
        ROBOT_NAME=robot_name,
        ROBOT_ROLE=robot_role,
        API_KEY=api_key)

    try:
        await rtc.connect()
        await receive_loop(rtc, link)
    finally:
        await rtc.close()
        for camera in cameras:
            await camera.close()


async def run_leader(link, robot_name, robot_role, api_key):
    # Act as the direct client; name/role identify the follower to control
    base = SERVER_URL.replace("wss://", "https://", 1).replace("ws://", "http://", 1)
    path = f"/api/webrtc/client/offer/{quote(robot_name, safe='')}/{quote(robot_role, safe='')}"
    delay = 0.5
    while True:
        pc = None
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
                        link.send(guard_status)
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

                await send_leader_commands(link, send_direct, latest, pending_timestamps)
        except (aiohttp.ClientError, ConnectionError, TimeoutError) as error:
            logger.warning("Direct RTC disconnected: %s; retrying", error)
        finally:
            link.send({})  # Release leader feedback on disconnect.
            if pc is not None:
                await pc.close()
        await asyncio.sleep(delay)
        delay = min(delay * 2, 4)


def load_api_key():
    key_file = Path(__file__).resolve().parent / "APIKey.txt"
    api_key = key_file.read_text(encoding="utf-8").strip() if key_file.exists() else ""
    if not api_key:
        while not api_key:
            api_key = getpass("Enter the API key: ").strip()
        key_file.write_text(api_key + "\n", encoding="utf-8")
    return api_key


def main():
    parser = argparse.ArgumentParser(description="Run WebRTC and video independently of USB motor control.")
    parser.add_argument("--robot-name", default="CapstoneBot")
    parser.add_argument("--robot-role", default="base", help="Role in buses.json")
    parser.add_argument("--backend", choices=("opencv", "picamera2"), default=CAMERA_BACKEND,
                        help="Follower camera backend: opencv for USB, picamera2 for CSI.")
    parser.add_argument("--source", type=int, action="append", metavar="INDEX",
                        help="Follower camera index (default 0). Repeat for side-by-side video.")
    args = parse_options(parser)
    api_key = load_api_key()
    try:
        with shared_arm(args, "rtc") as link:
            if args.type == "Follower":
                asyncio.run(run_follower(link, args.robot_name, args.robot_role, api_key, args.source, args.backend))
            else:
                asyncio.run(run_leader(link, args.robot_name, args.robot_role, api_key))
    except KeyboardInterrupt:
        logger.info("RTC stopped")


if __name__ == "__main__":
    main()
