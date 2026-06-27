#!/usr/bin/env python3
"""Export a ROS2 rosbag2 CompressedImage topic to MP4.

This intentionally avoids ROS/OpenCV Python dependencies. It reads rosbag2
sqlite3 storage directly, extracts sensor_msgs/msg/CompressedImage payloads
from serialized CDR messages, and pipes the compressed images to ffmpeg.
"""

from __future__ import annotations

import argparse
import glob
import shutil
import sqlite3
import struct
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator


DEFAULT_TOPIC = "/locobot/camera/camera/color/image_raw/compressed"
DEFAULT_SUFFIX = "_color_image_raw_compressed.mp4"


class CdrError(ValueError):
    pass


class CdrReader:
    def __init__(self, data: bytes) -> None:
        if len(data) < 4:
            raise CdrError("CDR message is shorter than the encapsulation header")

        # Common rosbag2/Fast-CDR encapsulation bytes are:
        #   00 01 00 00 -> little-endian CDR
        #   00 00 00 00 -> big-endian CDR
        if data[1] in (1, 3):
            self.endian = "<"
        elif data[1] in (0, 2):
            self.endian = ">"
        else:
            raise CdrError(f"Unsupported CDR encapsulation header: {data[:4].hex()}")

        self.data = data
        self.offset = 4

    def align(self, alignment: int) -> None:
        padding = (-self.offset) % alignment
        self.offset += padding

    def require(self, size: int) -> None:
        if self.offset + size > len(self.data):
            raise CdrError("CDR message ended before expected field")

    def read_int32(self) -> int:
        self.align(4)
        self.require(4)
        value = struct.unpack_from(self.endian + "i", self.data, self.offset)[0]
        self.offset += 4
        return value

    def read_uint32(self) -> int:
        self.align(4)
        self.require(4)
        value = struct.unpack_from(self.endian + "I", self.data, self.offset)[0]
        self.offset += 4
        return value

    def read_string(self) -> str:
        length = self.read_uint32()
        self.require(length)
        raw = self.data[self.offset : self.offset + length]
        self.offset += length
        self.align(4)
        if raw.endswith(b"\x00"):
            raw = raw[:-1]
        return raw.decode("utf-8", errors="replace")

    def read_uint8_sequence(self) -> bytes:
        length = self.read_uint32()
        self.require(length)
        raw = self.data[self.offset : self.offset + length]
        self.offset += length
        return raw


@dataclass(frozen=True)
class CompressedImage:
    stamp_nsec: int
    frame_id: str
    fmt: str
    data: bytes


@dataclass(frozen=True)
class BagStats:
    frame_count: int
    first_timestamp: int
    last_timestamp: int
    first_image: bytes
    first_format: str


def parse_compressed_image(blob: bytes) -> CompressedImage:
    reader = CdrReader(blob)
    sec = reader.read_int32()
    nsec = reader.read_uint32()
    frame_id = reader.read_string()
    fmt = reader.read_string()
    image = reader.read_uint8_sequence()
    return CompressedImage(
        stamp_nsec=sec * 1_000_000_000 + nsec,
        frame_id=frame_id,
        fmt=fmt,
        data=image,
    )


def find_db3_files(bag_path: Path) -> list[Path]:
    if bag_path.is_file() and bag_path.suffix == ".db3":
        return [bag_path]
    if not bag_path.is_dir():
        raise FileNotFoundError(f"Bag path does not exist or is not a rosbag2 directory: {bag_path}")

    db3_files = sorted(Path(p) for p in glob.glob(str(bag_path / "*.db3")))
    if not db3_files:
        raise FileNotFoundError(f"No .db3 files found in rosbag2 directory: {bag_path}")
    return db3_files


def topic_id(conn: sqlite3.Connection, topic: str) -> int:
    row = conn.execute(
        "SELECT id, type FROM topics WHERE name = ?",
        (topic,),
    ).fetchone()
    if row is None:
        available = conn.execute("SELECT name FROM topics ORDER BY name").fetchall()
        topics = ", ".join(name for (name,) in available)
        raise ValueError(f"Topic not found: {topic}. Available topics: {topics}")

    topic_type = row[1]
    if topic_type != "sensor_msgs/msg/CompressedImage":
        raise ValueError(f"Topic {topic} has type {topic_type}, expected sensor_msgs/msg/CompressedImage")
    return int(row[0])


def iter_message_rows(db3_files: Iterable[Path], topic: str) -> Iterator[tuple[int, bytes]]:
    for db3_file in db3_files:
        conn = sqlite3.connect(f"file:{db3_file}?mode=ro", uri=True)
        try:
            tid = topic_id(conn, topic)
            query = (
                "SELECT timestamp, data FROM messages "
                "WHERE topic_id = ? ORDER BY timestamp ASC"
            )
            for timestamp, blob in conn.execute(query, (tid,)):
                yield int(timestamp), bytes(blob)
        finally:
            conn.close()


def collect_stats(db3_files: list[Path], topic: str) -> BagStats:
    count = 0
    first_timestamp: int | None = None
    last_timestamp: int | None = None
    first_image: bytes | None = None
    first_format = ""

    for timestamp, blob in iter_message_rows(db3_files, topic):
        if count == 0:
            msg = parse_compressed_image(blob)
            first_timestamp = timestamp
            first_image = msg.data
            first_format = msg.fmt
        last_timestamp = timestamp
        count += 1

    if count == 0 or first_timestamp is None or last_timestamp is None or first_image is None:
        raise ValueError(f"No messages found for topic: {topic}")

    return BagStats(
        frame_count=count,
        first_timestamp=first_timestamp,
        last_timestamp=last_timestamp,
        first_image=first_image,
        first_format=first_format,
    )


def infer_fps(stats: BagStats, override: float | None) -> float:
    if override is not None:
        if override <= 0:
            raise ValueError("--fps must be positive")
        return override

    duration_sec = (stats.last_timestamp - stats.first_timestamp) / 1_000_000_000
    if stats.frame_count > 1 and duration_sec > 0:
        return (stats.frame_count - 1) / duration_sec
    return 30.0


def infer_ffmpeg_input_codec(first_image: bytes, fmt: str) -> str:
    lower_fmt = fmt.lower()
    if first_image.startswith(b"\xff\xd8") or "jpeg" in lower_fmt or "jpg" in lower_fmt:
        return "mjpeg"
    if first_image.startswith(b"\x89PNG\r\n\x1a\n") or "png" in lower_fmt:
        return "png"
    raise ValueError(f"Cannot infer compressed image codec from format={fmt!r}")


def default_output_path(bag_path: Path) -> Path:
    if bag_path.is_file() and bag_path.suffix == ".db3":
        return bag_path.with_name(bag_path.stem + DEFAULT_SUFFIX)
    return bag_path.parent / f"{bag_path.name}{DEFAULT_SUFFIX}"


def export_bag(
    bag_path: Path,
    output_path: Path,
    topic: str,
    ffmpeg: str,
    fps_override: float | None,
    crf: int,
    preset: str,
    force: bool,
) -> None:
    db3_files = find_db3_files(bag_path)
    stats = collect_stats(db3_files, topic)
    fps = infer_fps(stats, fps_override)
    input_codec = infer_ffmpeg_input_codec(stats.first_image, stats.first_format)

    if output_path.exists() and not force:
        raise FileExistsError(f"Output already exists, pass --force to overwrite: {output_path}")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        ffmpeg,
        "-hide_banner",
        "-loglevel",
        "warning",
        "-y" if force else "-n",
        "-f",
        "image2pipe",
        "-framerate",
        f"{fps:.6f}",
        "-vcodec",
        input_codec,
        "-i",
        "pipe:0",
        "-an",
        "-vcodec",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-preset",
        preset,
        "-crf",
        str(crf),
        str(output_path),
    ]

    print(
        f"[export] {bag_path} -> {output_path} "
        f"({stats.frame_count} frames, fps={fps:.3f}, codec={input_codec})"
    )

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None
    try:
        for _, blob in iter_message_rows(db3_files, topic):
            msg = parse_compressed_image(blob)
            proc.stdin.write(msg.data)
        proc.stdin.close()
    except BrokenPipeError:
        pass

    return_code = proc.wait()
    if return_code != 0:
        raise RuntimeError(f"ffmpeg failed with exit code {return_code}: {' '.join(cmd)}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export a ROS2 rosbag2 sensor_msgs/msg/CompressedImage topic to MP4."
    )
    parser.add_argument("bags", nargs="+", type=Path, help="rosbag2 directories or .db3 files")
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help=f"topic to export (default: {DEFAULT_TOPIC})")
    parser.add_argument("--output", type=Path, help="output MP4 path; only valid with one bag")
    parser.add_argument("--output-dir", type=Path, help="directory for generated MP4 files")
    parser.add_argument("--fps", type=float, help="override output frame rate; default infers from message timestamps")
    parser.add_argument("--ffmpeg", default="ffmpeg", help="ffmpeg executable path")
    parser.add_argument("--crf", type=int, default=18, help="libx264 CRF quality value (default: 18)")
    parser.add_argument("--preset", default="veryfast", help="libx264 preset (default: veryfast)")
    parser.add_argument("--force", action="store_true", help="overwrite existing output files")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.output is not None and len(args.bags) != 1:
        print("--output can only be used with exactly one bag", file=sys.stderr)
        return 2
    if args.output is not None and args.output_dir is not None:
        print("--output and --output-dir are mutually exclusive", file=sys.stderr)
        return 2
    if shutil.which(args.ffmpeg) is None:
        print(f"ffmpeg executable not found: {args.ffmpeg}", file=sys.stderr)
        return 2

    try:
        for bag in args.bags:
            bag_path = bag.expanduser().resolve()
            if args.output is not None:
                output_path = args.output.expanduser().resolve()
            else:
                output_path = default_output_path(bag_path)
                if args.output_dir is not None:
                    output_path = args.output_dir.expanduser().resolve() / output_path.name
            export_bag(
                bag_path=bag_path,
                output_path=output_path,
                topic=args.topic,
                ffmpeg=args.ffmpeg,
                fps_override=args.fps,
                crf=args.crf,
                preset=args.preset,
                force=args.force,
            )
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
