#!/usr/bin/env python3
"""Cross-domain camera RGB/Depth JPEG/PNG & CameraParameters relay (domain 21 CycloneDDS -> domain 0 FastDDS)."""

from __future__ import annotations

import argparse
import fcntl
import os
import struct
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from camera_msgs.msg import CameraParameters

TOPICS = [
    (0, "/observation/cameras/head/color/compressed", CompressedImage, "best_effort", 0.0),
    (1, "/observation/cameras/left_wrist/color/compressed", CompressedImage, "best_effort", 0.0),
    (2, "/observation/cameras/right_wrist/color/compressed", CompressedImage, "best_effort", 0.0),
    (3, "/cameras/eye/param", CameraParameters, "reliable", 0.5),
    (4, "/cameras/Aleft/param", CameraParameters, "reliable", 0.5),
    (5, "/cameras/Aright/param", CameraParameters, "reliable", 0.5),
    (6, "/observation/cameras/head/depth/compressed", CompressedImage, "best_effort", 0.0),
    (7, "/observation/cameras/left_wrist/depth/compressed", CompressedImage, "best_effort", 0.0),
    (8, "/observation/cameras/right_wrist/depth/compressed", CompressedImage, "best_effort", 0.0),
]

HDR_STRUCT = struct.Struct("<II")
F_SETPIPE_SZ = 1031


def _try_enlarge_pipe(fd: int) -> None:
    for size in (4 * 1024 * 1024, 1 * 1024 * 1024):
        try:
            fcntl.fcntl(fd, F_SETPIPE_SZ, size)
            return
        except OSError:
            continue


def _read_exact(stream, size: int) -> bytes | None:
    chunks = []
    remaining = size
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return chunks[0] if len(chunks) == 1 else b"".join(chunks)


class CameraRelayReader(Node):
    def __init__(self, pipe_out) -> None:
        super().__init__("hc_camera_relay_reader")
        self.pipe_out = pipe_out
        self.write_lock = threading.Lock()
        self.last_emit: dict[int, float] = {}
        self.counts: dict[int, int] = {t[0]: 0 for t in TOPICS}
        self._subs = []
        for tid, topic, msg_cls, rel, min_period in TOPICS:
            qos = QoSProfile(
                reliability=(
                    ReliabilityPolicy.BEST_EFFORT
                    if rel == "best_effort"
                    else ReliabilityPolicy.RELIABLE
                ),
                durability=(
                    DurabilityPolicy.VOLATILE
                    if rel == "best_effort"
                    else DurabilityPolicy.TRANSIENT_LOCAL
                ),
                history=HistoryPolicy.KEEP_LAST,
                depth=10 if rel == "best_effort" else 2,
            )
            sub = self.create_subscription(
                msg_cls,
                topic,
                lambda raw, _tid=tid, _mp=min_period: self._on_raw_msg(_tid, _mp, raw),
                qos,
                raw=True,
            )
            self._subs.append(sub)
        print(
            f"[cam-relay-reader] subscribed to {len(TOPICS)} raw CDR topics on domain",
            os.environ.get("ROS_DOMAIN_ID"),
            file=sys.stderr,
            flush=True,
        )

    def _on_raw_msg(self, tid: int, min_period: float, raw: bytes) -> None:
        if min_period > 0.0:
            now = time.monotonic()
            prev = self.last_emit.get(tid, 0.0)
            if now - prev < min_period:
                return
            self.last_emit[tid] = now
        pkt = HDR_STRUCT.pack(tid, len(raw)) + raw
        try:
            with self.write_lock:
                self.pipe_out.write(pkt)
        except BrokenPipeError:
            raise KeyboardInterrupt
        self.counts[tid] += 1
        c = self.counts[tid]
        if c == 1 or c % 600 == 0:
            print(f"[cam-relay-reader] tid={tid} forwarded={c}", file=sys.stderr, flush=True)


class CameraRelayWriter(Node):
    def __init__(self) -> None:
        super().__init__("hc_camera_relay_writer")
        self.pubs = {}
        self.counts: dict[int, int] = {t[0]: 0 for t in TOPICS}
        for tid, topic, msg_cls, rel, _ in TOPICS:
            qos = QoSProfile(
                reliability=(
                    ReliabilityPolicy.BEST_EFFORT
                    if rel == "best_effort"
                    else ReliabilityPolicy.RELIABLE
                ),
                durability=(
                    DurabilityPolicy.VOLATILE
                    if rel == "best_effort"
                    else DurabilityPolicy.TRANSIENT_LOCAL
                ),
                history=HistoryPolicy.KEEP_LAST,
                depth=10 if rel == "best_effort" else 2,
            )
            self.pubs[tid] = self.create_publisher(msg_cls, topic, qos)
        print(
            f"[cam-relay-writer] publishing {len(TOPICS)} raw CDR topics on domain",
            os.environ.get("ROS_DOMAIN_ID"),
            file=sys.stderr,
            flush=True,
        )

    def pump_stdin(self) -> None:
        buf = sys.stdin.buffer
        _try_enlarge_pipe(buf.fileno())
        while True:
            hdr = _read_exact(buf, HDR_STRUCT.size)
            if hdr is None:
                break
            tid, length = HDR_STRUCT.unpack(hdr)
            if length > 32 * 1024 * 1024:
                print(
                    f"[cam-relay-writer] invalid packet length {length} for tid={tid}",
                    file=sys.stderr,
                    flush=True,
                )
                break
            payload = _read_exact(buf, length)
            if payload is None:
                break
            pub = self.pubs.get(tid)
            if pub is None:
                continue
            try:
                pub.publish(payload)
                self.counts[tid] += 1
                c = self.counts[tid]
                if c == 1 or c % 600 == 0:
                    print(f"[cam-relay-writer] tid={tid} published={c}", file=sys.stderr, flush=True)
            except Exception as exc:
                print(
                    f"[cam-relay-writer] publish error tid={tid}: {exc}",
                    file=sys.stderr,
                    flush=True,
                )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("read", "write"), required=True)
    args = parser.parse_args()

    pipe_out = None
    if args.mode == "read":
        # Protect binary stdout pipe from native C/DDS stdout messages.
        pipe_fd = os.dup(1)
        os.dup2(2, 1)
        _try_enlarge_pipe(pipe_fd)
        pipe_out = os.fdopen(pipe_fd, "wb", buffering=0)

    domain_id = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    rclpy.init(domain_id=domain_id)
    node = None
    try:
        if args.mode == "read":
            node = CameraRelayReader(pipe_out)
            rclpy.spin(node)
        else:
            node = CameraRelayWriter()
            t = threading.Thread(target=node.pump_stdin, daemon=True)
            t.start()
            while rclpy.ok() and t.is_alive():
                rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if pipe_out is not None:
            try:
                pipe_out.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
