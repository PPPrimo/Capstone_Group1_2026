"""Per-robot rolling frame archive and independent archive playback."""

import asyncio
import hashlib
import io
import json
import logging
import os
import sqlite3
import time
import struct
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

from aiortc import VideoStreamTrack
from av import VideoFrame
from PIL import Image, ImageDraw, ImageFont

logger = logging.getLogger(__name__)
WINDOW = 24 * 60 * 60 * 1_000_000  # microseconds of footage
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


def storage():
    return Path(os.getenv("TELEOP_RECORDINGS_DIR", Path.home() / ".teleop" / "recordings"))


def catalog(user_id):
    items = []
    for path in storage().glob("*.sqlite3"):
        try:
            with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
                if not db.execute("SELECT 1 FROM frames LIMIT 1").fetchone():
                    continue
                if db.execute("SELECT 1 FROM sqlite_master WHERE name='archive_info'").fetchone():
                    row = db.execute("SELECT robot, role FROM archive_info WHERE owner=?", (str(user_id),)).fetchone()
                    if row:
                        items.append(list(row))
                else:
                    # Older archives kept their labels in a separate JSON file.
                    index = path.with_name(f"{user_id}_{path.stem}.json")
                    if index.exists():
                        items.append(json.loads(index.read_text()))
        except (OSError, sqlite3.Error, ValueError):
            logger.warning("Cannot list recording %s", path, exc_info=True)
    return sorted(items)


class Archive:
    """Index independent frames by cumulative media time, never by wall time."""

    def __init__(self, robot_id, role):
        root = storage()
        key = hashlib.sha256(json.dumps([robot_id, role]).encode()).hexdigest()
        self.path = root / (key + ".sqlite3")
        owner, _, name = robot_id.partition("_")
        self.identity = (owner, name, role)
        self.db = None
        self.every = 1
        self.start = self.end = 0
        self.error = ""
        # One worker serializes reads, writes and shutdown, including cancelled calls.
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.new_session = False
        self._reset_clock()

    def _reset_clock(self):
        self.last_time = None
        self.media_time = self.end

    def _open(self):
        if self.db is not None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        db = sqlite3.connect(self.path, check_same_thread=False)
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("PRAGMA synchronous=NORMAL")
        db.executescript("""
            CREATE TABLE IF NOT EXISTS archive_info (owner TEXT, robot TEXT, role TEXT, PRIMARY KEY(owner, robot, role));
            CREATE TABLE IF NOT EXISTS settings (id INTEGER PRIMARY KEY, every_n INTEGER);
            INSERT OR IGNORE INTO settings (id,every_n) VALUES (1,1);
            CREATE TABLE IF NOT EXISTS frames (at INTEGER PRIMARY KEY, until INTEGER, jpeg BLOB);
        """)
        self.every = db.execute("SELECT every_n FROM settings").fetchone()[0]
        self.start = db.execute("SELECT COALESCE(MIN(at),0) FROM frames").fetchone()[0]
        row = db.execute("SELECT until FROM frames ORDER BY at DESC LIMIT 1").fetchone()
        self.end = row[0] if row else 0
        with db:
            db.execute("INSERT OR IGNORE INTO archive_info VALUES (?, ?, ?)", self.identity)
        self.db = db
        self._reset_clock()

    async def _work(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self.worker, fn, *args)

    async def load(self):
        if self.db is None and self.path.exists():
            try:
                await self._work(self._open)
            except (OSError, sqlite3.Error):
                logger.exception("Cannot open video archive")
                self.error = "Recordings unavailable. Check server storage."

    def _configure(self, every=None, clear=False):
        self._open()
        with self.db as db:
            if clear:
                db.execute("DELETE FROM frames")
            if every is not None:
                db.execute("UPDATE settings SET every_n=?", (every,))
                self.every = every
        if clear:
            self.start = self.end = 0
            self.db.execute("VACUUM")
        self._reset_clock()
        self.error = ""

    async def configure(self, every, clear=False):
        await self._work(self._configure, every, clear)

    async def ingest(self, frame):
        await self._work(self._ingest, frame, datetime.now(timezone.utc))

    def _ingest(self, frame, captured):
        if self.new_session or self.db is None:
            self.new_session = False
            self._open()
            self._reset_clock()
        now = frame.time if frame.pts is not None and frame.time_base else time.monotonic()
        if self.last_time is not None:
            delta = now - self.last_time
            self.media_time += (delta if 0 < delta < 1 else 1 / 30) * 1_000_000
        self.last_time = now
        at = round(self.media_time)
        end = round(self.media_time + 1_000_000 / 30)
        jpeg = stamp(frame, captured)
        with self.db as db:
            # A separate playback worker may have cleared the archive.
            db.execute("BEGIN IMMEDIATE")
            if self.end and not db.execute("SELECT 1 FROM frames LIMIT 1").fetchone():
                self.start = self.end = self.media_time = at = 0
                end = round(1_000_000 / 30)
            db.execute("INSERT INTO frames VALUES (?,?,?)", (at, end, jpeg))
            if end - self.start > WINDOW:
                db.execute("DELETE FROM frames WHERE at < ?", (end - WINDOW,))
                self.start = db.execute("SELECT MIN(at) FROM frames").fetchone()[0]
        self.end = end

    def _sample(self, at, stride):
        # Read only the chosen JPEG. Use the primary key index to skip frames.
        row = self.db.execute(
            "SELECT at, jpeg FROM frames WHERE at<=? ORDER BY at DESC LIMIT 1", (at,)
        ).fetchone()
        if not row:
            return None
        following = self.db.execute(
            "SELECT at FROM frames WHERE at>? AND at<? ORDER BY at LIMIT 1 OFFSET ?",
            (row[0], self.end, stride - 1),
        ).fetchone()
        return row[0], row[1], following and following[0]

    def _close(self):
        if self.db is not None:
            self.db.close()
            self.db = None

    async def close(self):
        if self.worker is not None:
            await self._work(self._close)
            self.worker.shutdown(wait=False)
            self.worker = None


async def playback(socket, archive):
    """Play a fixed archive window. Each seek supersedes earlier frames."""
    await archive.load()

    async def metadata():
        await socket.send_json({"duration": archive.end - archive.start,
                                "every": archive.every, "error": archive.error})

    await metadata()
    pending = asyncio.create_task(socket.receive_json())
    try:
        next_at = None
        while True:
            timeout = None if next_at is None else max(0, deadline - time.monotonic())
            await asyncio.wait([pending], timeout=timeout)
            if pending.done():
                command = pending.result()
                pending = asyncio.create_task(socket.receive_json())
                next_at = None
                if not archive.end:
                    continue
                if command.get("action") == "clear":
                    await archive.configure(archive.every, clear=True)
                    await metadata()
                    continue
                if command.get("action") == "stride":
                    every = command.get("every")
                    if type(every) is int and 1 <= every <= 300:
                        await archive.configure(every)
                        await metadata()
                    continue
                if command.get("action") != "seek":
                    continue
                serial = int(command["serial"])
                playing = command.get("play") is True
                at = min(archive.end - 1, archive.start + max(0, int(command["offset"])))
                deadline = time.monotonic()
            else:
                at = next_at
            sample = await archive._work(archive._sample, at, archive.every)
            if sample is None:
                await socket.send_json({"error": "Archive changed. Reopen the recording."})
                await socket.close()
                return
            position, jpeg, following = sample
            next_at = following if playing else None
            # Request number, microseconds from the start, playback continues.
            await socket.send_bytes(struct.pack("!IQ?", serial, position - archive.start, next_at is not None) + jpeg)
            if next_at is not None:
                deadline += (next_at - at) / 1e6
    finally:
        pending.cancel()
        await asyncio.gather(pending, return_exceptions=True)


class LiveTrack(VideoStreamTrack):
    def __init__(self, live):
        super().__init__()
        self.live = live
        self.recording = False

    async def recv(self):
        frame = await self.live.recv()
        if not self.recording:
            return frame
        image = await asyncio.to_thread(overlay, frame, datetime.now(timezone.utc))
        stamped = VideoFrame.from_image(image)
        stamped.pts, stamped.time_base = frame.pts, frame.time_base
        return stamped

    def stop(self):
        self.live.stop()
        super().stop()
