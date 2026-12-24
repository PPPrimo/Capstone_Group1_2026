"""Camera capture and a continuous RTC video track (Python 3.11+).


"""
import asyncio
import logging
import threading
import time
from datetime import datetime
from fractions import Fraction

import cv2
import numpy as np
from aiortc import VideoStreamTrack
from aiortc.contrib.media import MediaRelay
from aiortc.mediastreams import MediaStreamError
from av import CodecContext, VideoFrame
from av.video.frame import PictureType

logger = logging.getLogger(__name__)
CAMERA_SOURCE = 0
CAMERA_BACKEND = "opencv"  # "picamera2" for the Raspberry Pi ribbon camera
VIDEO_WIDTH = 640
VIDEO_HEIGHT = 480
VIDEO_FPS = 30
VIDEO_BITRATE = 500_000
RTP_SPACING_S = 0.001
RTP_WINDOW_S = 0.005
k_videoStale = 1.0  # Seconds before an old frame is treated as missing (frozen video)


def pace_video(pc):
    """Install once after SDP negotiation, when aiortc has selected the bundled transport."""
    for sender in pc.getSenders():
        if sender.kind == "video":
            _pace_sender(sender)


def _pace_sender(sender):
    # aiortc has no public packet pacing hook. Keep this local to the peer.
    transport = sender.transport
    send = transport._send_rtp
    next_frame = sender._next_encoded_frame
    video_task = None
    due = spacing = 0.0

    async def prepare(codec):
        nonlocal video_task, due, spacing
        frame = await next_frame(codec)
        if frame is not None:
            video_task = asyncio.current_task()
            gaps = max(1, len(frame.payloads) - 1)
            spacing = min(RTP_SPACING_S, RTP_WINDOW_S / gaps)
            due = time.monotonic()
        return frame

    async def paced(data):
        nonlocal due
        # RTCP and retransmissions run in other tasks on the same transport.
        if asyncio.current_task() is video_task:
            delay = due - time.monotonic()
            due += spacing
            if delay > 0:
                await asyncio.sleep(delay)
        await send(data)

    sender._next_encoded_frame = prepare
    transport._send_rtp = paced


class CameraSource:

    def __init__(self, source=CAMERA_SOURCE, backend=CAMERA_BACKEND, width=VIDEO_WIDTH, height=VIDEO_HEIGHT, fps=VIDEO_FPS):
        if backend not in ("opencv", "picamera2"):
            raise ValueError("Camera backend must be opencv or picamera2")
        self.source, self.backend = source, backend
        self.width, self.height, self.fps = width, height, fps
        self.name = "ribbon camera" if backend == "picamera2" else f"USB camera {source}"
        self._camera = None
        self._m_scene = None
        self._m_sceneTime = 0.0
        self._lock = threading.Lock()
        self._active = threading.Event()
        self._stop = threading.Event()
        self._thread = None

    def open(self):
        if self.backend == "picamera2":
            from picamera2 import Picamera2  # Only present on Raspberry Pi OS.
            from libcamera import Transform
            self._camera = Picamera2(self.source)
            # The IMX219's native VGA mode crops the center. Scale the binned full field instead.
            imx219 = self._camera.camera_properties["Model"] == "imx219"
            # Picamera2's "RGB888" is stored in BGR order, which is what OpenCV and aiortc expect.
            self._camera.configure(self._camera.create_video_configuration(
                main={"size": (self.width, self.height), "format": "RGB888"},
                sensor={"output_size": (1640, 1232)} if imx219 else {},
                transform=Transform(hflip=imx219, vflip=imx219),
                controls={"FrameRate": self.fps},
            ))
            self._camera.start()
        else:
            self._camera = cv2.VideoCapture(self.source)
            if not self._camera.isOpened():
                self._camera = None
                raise RuntimeError("cannot open device")
            self._camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self._camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self._camera.set(cv2.CAP_PROP_FPS, self.fps)
        logger.info("%s opened", self.name)

    def capture(self):
        """Grab one frame from the open camera; returns a BGR uint8 numpy array, or None on failure."""
        if self.backend == "picamera2":
            return self._camera.capture_array()
        ok, frame = self._camera.read()
        return frame if ok else None

    def release(self):
        if self._camera is None:
            return
        if self.backend == "picamera2":
            self._camera.stop()
            self._camera.close()
        else:
            self._camera.release()
        self._camera = None

    def start(self):
        self._active.set()
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=self.name, daemon=True)
            self._thread.start()
        return self

    def pause(self):
        with self._lock:
            self._active.clear()
            self._m_scene, self._m_sceneTime = None, 0.0

    def latest_frame(self):
        """Return the newest frame, or None if there is no frame from the last k_videoStale seconds."""
        with self._lock:
            if time.monotonic() - self._m_sceneTime > k_videoStale:
                return None
            return self._m_scene

    @property
    def ready(self):
        return self.latest_frame() is not None

    def _run(self):
        while not self._stop.is_set():
            self._active.wait()
            if self._stop.is_set():
                break
            try:
                self.open()
                while self._active.is_set() and not self._stop.is_set():
                    frame = self.capture()
                    if frame is None:
                        raise RuntimeError("read failed")
                    with self._lock:
                        if self._active.is_set():
                            self._m_scene, self._m_sceneTime = frame, time.monotonic()
            except Exception as error:
                logger.warning("%s: %s; retrying in 1 s", self.name, error)
            finally:
                self.release()
            if self._active.is_set():
                self._stop.wait(1.0)

    async def close(self):
        self._stop.set()
        self._active.set()  # Wake an idle worker for shutdown.
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join, 2)
        with self._lock:
            self._m_scene, self._m_sceneTime = None, 0.0


class SideBySide:

    def __init__(self, *cameras):
        self.cameras = cameras

    def latest_frame(self):
        frames = [camera.latest_frame() for camera in self.cameras]
        if all(frame is None for frame in frames):
            return None
        height = self.cameras[0].height
        panels = []
        for camera, frame in zip(self.cameras, frames):
            if frame is None:
                frame = np.zeros((height, camera.width, 3), dtype=np.uint8)
            elif frame.shape[:2] != (height, camera.width):
                frame = cv2.resize(frame, (camera.width, height))
            panels.append(frame)
        return np.hstack(panels)


class SharedVP8(VideoStreamTrack):
    """One camera read and one VP8 encode per tick, shared by all active senders."""

    def __init__(self, source, fps=VIDEO_FPS, width=VIDEO_WIDTH, height=VIDEO_HEIGHT):
        super().__init__()
        self.source = source
        self.fps = fps
        self.blank = np.zeros((height, width, 3), dtype=np.uint8)
        self.tracks = set()
        self.relay = MediaRelay()
        self.demand = asyncio.Event()
        self.codec = None
        self.sequence = 0
        self.origin = time.monotonic()
        self.tick = 0

    def _encode(self, pts, keyframe, blank_keyframe, allow_blank):
        image = self.source.latest_frame() if self.source is not None else None
        real = image is not None
        if not real:
            if not allow_blank:
                return None, False
            keyframe = blank_keyframe
            image = self.blank.copy()
            cv2.putText(image, datetime.now().strftime("%H:%M:%S.%f")[:-3],
                        (20, image.shape[0] // 2), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        frame = VideoFrame.from_ndarray(image, format="bgr24").reformat(format="yuv420p")
        frame.pts = pts
        frame.time_base = Fraction(1, 90000)
        if not self.codec or (self.codec.width, self.codec.height) != (frame.width, frame.height):
            codec = CodecContext.create("libvpx", "w")
            codec.width, codec.height = frame.width, frame.height
            codec.pix_fmt, codec.time_base = "yuv420p", frame.time_base
            codec.framerate = Fraction(self.fps)
            codec.bit_rate = VIDEO_BITRATE
            codec.gop_size = int(self.fps)  # Periodic recovery after packet loss.
            codec.thread_count = 2
            codec.options = {"deadline": "realtime", "cpu-used": "8", "lag-in-frames": "0"}
            self.codec = codec
        if keyframe:
            frame.pict_type = PictureType.I
        packets = self.codec.encode(frame)
        return (packets[0] if packets else None), real

    async def recv(self):
        # MediaRelay continues pulling even when its last subscriber goes away.
        while True:
            await asyncio.sleep(max(0, self.origin + self.tick / self.fps - time.monotonic()))
            if not self.tracks:
                self.codec = None
            await self.demand.wait()
            if self.readyState != "live":
                raise MediaStreamError
            # Skip missed slots without shifting the frame clock or sending a backlog.
            self.tick = max(self.tick, int((time.monotonic() - self.origin) * self.fps))
            pts = round(self.tick * 90000 / self.fps)
            self.tick += 1
            waiting = [t for t in self.tracks if t.need_key]
            try:
                packet, real = await asyncio.to_thread(
                    self._encode, pts, bool(waiting), any(not t.real_only for t in waiting),
                    any(not t.real_only for t in self.tracks))
            except Exception as exc:
                logger.exception("Shared video encoding failed")
                raise MediaStreamError from exc
            if not self.tracks or self.readyState != "live":
                self.codec = None
                continue
            if packet is not None:
                self.sequence += 1
                packet.opaque = self.sequence, real
                return packet

    def stop(self):
        super().stop()
        self.demand.set()


class SwitchableVideoTrack(VideoStreamTrack):
    """Gate an unbuffered MediaRelay subscription without renegotiating the sender."""

    def __init__(self, source=None, width=VIDEO_WIDTH, height=VIDEO_HEIGHT, fps=VIDEO_FPS,
                 *, real_only=False, encoder=None):
        super().__init__()
        self.owns_encoder = encoder is None
        self.encoder = encoder or SharedVP8(source, fps, width, height)
        self.proxy = self.encoder.relay.subscribe(self.encoder, buffered=False)
        self.real_only = real_only
        self.active = asyncio.Event()
        self.need_key = True
        self.last = 0

    def set_active(self, active):
        if self.readyState != "live" or active == self.active.is_set():
            return
        if active:
            self.last = self.encoder.sequence
            self.need_key = True
            self.encoder.tracks.add(self)
            self.encoder.demand.set()
            self.active.set()
        else:
            self.active.clear()
            self.encoder.tracks.discard(self)
            if not self.encoder.tracks:
                self.encoder.demand.clear()

    async def recv(self):
        while True:
            await self.active.wait()
            if self.readyState != "live":
                raise MediaStreamError
            packet = await self.proxy.recv()
            seq, real = packet.opaque
            if not self.active.is_set() or seq <= self.last:
                continue
            # VP8 deltas depend on earlier packets. Resync after a drop or placeholder.
            self.need_key |= seq != self.last + 1
            self.last = seq
            if self.real_only and not real:
                self.need_key = True
                continue
            if self.need_key and not packet.is_keyframe:
                continue
            self.need_key = False
            return packet

    def stop(self):
        self.set_active(False)
        self.proxy.stop()
        if self.owns_encoder:
            self.encoder.stop()
        super().stop()
        self.active.set()
