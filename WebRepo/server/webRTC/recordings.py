"""Per-robot rolling frame archive and the browser's switchable WebRTC track."""

import asyncio
import hashlib
import io
import json
import logging
import os
import sqlite3
import time
from datetime import datetime, timezone
from fractions import Fraction
from pathlib import Path

from aiortc import VideoStreamTrack
from aiortc.mediastreams import MediaStreamError
from av import VideoFrame
from PIL import Image, ImageDraw, ImageFont

logger = logging.getLogger(__name__)
WINDOW = 24 * 60 * 60 * 1_000_000  # microseconds of footage
CLOCK = Fraction(1, 90000)
FONT = ImageFont.load_default(size=18)


def overlay(frame, captured):
    image = frame.to_image()
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, image.width, 26), fill="black")
    draw.text((8, 2), captured.strftime("%Y-%m-%d %H:%M:%S UTC"), font=FONT, fill="white")
    return image


def stamp(frame, captured):
    image = overlay(frame, captured)
    data = io.BytesIO()
    image.save(data, "JPEG", quality=82)
    return data.getvalue()


class Archive:
    """Index independent frames by cumulative media time, never by wall time."""

    def __init__(self, robot_id, role):
        root = Path(os.getenv("TELEOP_RECORDINGS_DIR", Path.home() / ".teleop" / "recordings"))
        key = hashlib.sha256(json.dumps([robot_id, role]).encode()).hexdigest()
        self.path = root / (key + ".sqlite3")
        self.db = None
        self.every = 1
        self.start = self.end = 0
        self.error = ""
        self.previous = None
        self.lock = asyncio.Lock()
        self._reset_clock()

    def _reset_clock(self):
        self.count = 0
        self.last_time = None
        self.media_time = self.end

    def _open(self):
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        db = sqlite3.connect(self.path, check_same_thread=False)
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("PRAGMA synchronous=NORMAL")
        db.executescript("""
            CREATE TABLE IF NOT EXISTS settings (id INTEGER PRIMARY KEY, every_n INTEGER);
            INSERT OR IGNORE INTO settings (id,every_n) VALUES (1,1);
            CREATE TABLE IF NOT EXISTS frames (at INTEGER PRIMARY KEY, until INTEGER, jpeg BLOB);
        """)
        self.every = db.execute("SELECT every_n FROM settings").fetchone()[0]
        self.start = db.execute("SELECT COALESCE(MIN(at),0) FROM frames").fetchone()[0]
        row = db.execute("SELECT until FROM frames ORDER BY at DESC LIMIT 1").fetchone()
        self.end = row[0] if row else 0
        self.db = db
        self._reset_clock()

    async def _work(self, fn, *args):
        # Cancellation must not release the lock while SQLite is still using the connection.
        task = asyncio.create_task(asyncio.to_thread(fn, *args))
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            await task
            raise

    async def load(self):
        async with self.lock:
            if self.db is None and self.path.exists():
                try:
                    await self._work(self._open)
                except (OSError, sqlite3.Error):
                    logger.exception("Cannot open video archive")
                    self.error = "Recordings unavailable. Check server storage."

    def _finish_sample(self):
        if self.count and (self.count - 1) % self.every:
            self.db.execute("UPDATE frames SET until=? WHERE at=?", (self.end, self.previous))

    def _configure(self, every, clear):
        if self.db is None:
            self._open()
        with self.db as db:
            if clear:
                db.execute("DELETE FROM frames")
            else:
                self._finish_sample()
            db.execute("UPDATE settings SET every_n=?", (every,))
        self.every = every
        if clear:
            self.start = self.end = 0
            self._reset_clock()
            self.db.execute("PRAGMA wal_checkpoint(TRUNCATE)")
            self.db.execute("VACUUM")
        else:
            self._reset_clock()
        self.error = ""

    async def configure(self, every, clear=False):
        async with self.lock:
            await self._work(self._configure, every, clear)

    def _append(self, frame, captured, at, end):
        with self.db as db:
            if frame is not None:
                data = stamp(frame, captured)
                if self.count and (self.every != 1 or at != self.end):
                    db.execute("UPDATE frames SET until=? WHERE at=?", (at, self.previous))
                db.execute("INSERT INTO frames VALUES (?,?,?)", (at, end, data))
                self.previous = at
            if end - self.start > WINDOW:
                db.execute("DELETE FROM frames WHERE at < ?", (end - WINDOW,))
                self.start = db.execute("SELECT MIN(at) FROM frames").fetchone()[0]

    async def ingest(self, frame):
        async with self.lock:
            now = frame.time if frame.pts is not None and frame.time_base else time.monotonic()
            # Use media time within a session. Never count wall-clock gaps between sessions.
            if self.last_time is not None:
                delta = now - self.last_time
                self.media_time += (delta if 0 < delta < 1 else 1 / 30) * 1_000_000
            self.last_time = now
            at = round(self.media_time)
            end = round(self.media_time + 1_000_000 / 30)
            sample = self.count % self.every == 0
            if sample or end - self.start > WINDOW:
                await self._work(self._append, frame if sample else None, datetime.now(timezone.utc), at, end)
            self.count += 1
            self.end = end

    def _read(self, at):
        row = self.db.execute(
            "SELECT at, until, jpeg FROM frames WHERE at<=? ORDER BY at DESC LIMIT 1", (at,)
        ).fetchone()
        if row is None:
            return None
        with Image.open(io.BytesIO(row[2])) as image:
            until = self.end if row[0] == self.previous else row[1]
            return row[0], until, VideoFrame.from_image(image)

    async def read(self, at):
        async with self.lock:
            if not self.end:
                return None
            return await self._work(self._read, max(self.start, min(at, self.end)))

    def _close(self):
        try:
            with self.db:
                self._finish_sample()
        finally:
            self.db.close()

    async def close(self):
        async with self.lock:
            if self.db is not None:
                await self._work(self._close)
                self.db = None


class PlaybackTrack(VideoStreamTrack):
    """Keep a single monotonically timestamped sender across live/seek transitions."""

    def __init__(self, live, archive):
        super().__init__()
        self.live = live
        self.recording = False
        self.archive = archive
        self.position = None
        self.playing = False
        self.changed = asyncio.Event()
        self.origin = time.monotonic()
        self.last_pts = -1
        self.cached = None
        self._next = 0

    def select(self, position=None, playing=False):
        self.position, self.playing = position, playing
        self._next = 0
        self.anchor = time.monotonic()
        self.cached = None
        self.changed.set()

    def cursor(self):
        if self.position is None:
            return None
        elapsed = round((time.monotonic() - self.anchor) * 1_000_000) if self.playing else 0
        return min(self.archive.end, max(self.archive.start, self.position + elapsed))

    async def recv(self):
        while self.readyState == "live":
            self.changed.clear()
            if self._next > time.monotonic():
                try:
                    await asyncio.wait_for(self.changed.wait(), self._next - time.monotonic())
                    continue
                except TimeoutError:
                    pass
            if self.position is None:
                # A seek must wake the sender even if the live camera has stalled.
                try:
                    frame = await asyncio.wait_for(self.live.recv(), .15)
                except TimeoutError:
                    continue
                if self.changed.is_set():
                    continue
                # The live frame is shared with the archive and other subscribers.
                if self.recording:
                    image = await asyncio.to_thread(overlay, frame, datetime.now(timezone.utc))
                    frame = VideoFrame.from_image(image)
                else:
                    frame = VideoFrame.from_ndarray(frame.to_ndarray(format="yuv420p"), format="yuv420p")
            else:
                at = self.cursor()
                if self.playing and at >= self.archive.end:
                    self.select(at)
                    continue
                if self.cached is None or not self.cached[0] <= at < self.cached[1]:
                    sample = await self.archive.read(at)
                    if self.changed.is_set():
                        continue
                    if sample is None:
                        self.select()
                        continue
                    self.cached = sample
                _, until, frame = self.cached
                # Periodic paused frames let a late decoder obtain a keyframe.
                delay = min(.5, max(1 / 30, (until - at) / 1_000_000)) if self.playing else .5
                self._next = time.monotonic() + delay
            if self.changed.is_set():
                continue
            self.last_pts = max(self.last_pts + 1, round((time.monotonic() - self.origin) * 90000))
            frame.pts, frame.time_base = self.last_pts, CLOCK
            return frame
        raise MediaStreamError

    def stop(self):
        self.changed.set()
        self.live.stop()
        super().stop()
