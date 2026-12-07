#!/usr/bin/env python3
"""Expose the UAV front camera as an HTTP MJPEG stream.

The existing camera process owns /dev/video0. This bridge requests snapshots
through its /save_image ROS 2 service, keeps the temporary image in RAM, and
serves resized JPEG frames without opening the camera device a second time.
"""

from __future__ import annotations

import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from camera.srv import SaveImage


HOST = os.environ.get("FRONT_STREAM_HOST", "0.0.0.0")
PORT = int(os.environ.get("FRONT_STREAM_PORT", "8082"))
WIDTH = int(os.environ.get("FRONT_STREAM_WIDTH", "960"))
HEIGHT = int(os.environ.get("FRONT_STREAM_HEIGHT", "540"))
JPEG_QUALITY = int(os.environ.get("FRONT_STREAM_JPEG_QUALITY", "82"))
CAPTURE_INTERVAL = float(os.environ.get("FRONT_STREAM_INTERVAL", "0.25"))
CAPTURE_PATH = os.environ.get(
    "FRONT_STREAM_CAPTURE_PATH", "/dev/shm/innopilot_front.jpg"
)


class FrameStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._jpeg: bytes | None = None
        self._frames = 0

    def update(self, jpeg: bytes) -> None:
        with self._lock:
            self._jpeg = jpeg
            self._frames += 1

    def snapshot(self) -> tuple[bytes | None, int]:
        with self._lock:
            return self._jpeg, self._frames


FRAMES = FrameStore()
STOP = threading.Event()


def capture_frames(node: rclpy.node.Node) -> None:
    client = node.create_client(SaveImage, "/save_image")
    next_wait_log = 0.0
    while rclpy.ok() and not STOP.is_set():
        if not client.wait_for_service(timeout_sec=1.0):
            now = time.monotonic()
            if now >= next_wait_log:
                node.get_logger().info("Waiting for /save_image service...")
                next_wait_log = now + 30.0
            continue

        request = SaveImage.Request()
        request.file_path = CAPTURE_PATH
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)

        if not future.done():
            future.cancel()
            node.get_logger().warning("Timed out waiting for a front-camera frame")
            STOP.wait(1.0)
            continue

        try:
            response = future.result()
        except Exception as exc:  # ROS transport errors must not stop the service.
            node.get_logger().warning(f"Snapshot service failed: {exc}")
            STOP.wait(1.0)
            continue

        if response is None or not response.success:
            message = response.message if response is not None else "no response"
            node.get_logger().warning(f"Snapshot was not saved: {message}")
            STOP.wait(1.0)
            continue

        frame = cv2.imread(CAPTURE_PATH, cv2.IMREAD_COLOR)
        if frame is not None:
            frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode(
                ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
            )
            if ok:
                FRAMES.update(encoded.tobytes())

        STOP.wait(CAPTURE_INTERVAL)


class MjpegHandler(BaseHTTPRequestHandler):
    def log_message(self, _format: str, *args: object) -> None:
        return

    def do_GET(self) -> None:  # noqa: N802 - required by BaseHTTPRequestHandler
        if self.path == "/health":
            frame, count = FRAMES.snapshot()
            body = ("ok" if frame is not None else "waiting").encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("X-Frames-Captured", str(count))
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/snapshot.jpg":
            frame, _ = FRAMES.snapshot()
            if frame is None:
                self.send_error(503, "Waiting for front camera frame")
                return
            self.send_response(200)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            self.wfile.write(frame)
            return

        if self.path != "/stream.mjpg":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while not STOP.is_set():
                frame, _ = FRAMES.snapshot()
                if frame is not None:
                    self.wfile.write(
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(frame)}\r\n\r\n".encode()
                        + frame
                        + b"\r\n"
                    )
                    self.wfile.flush()
                STOP.wait(CAPTURE_INTERVAL)
        except (BrokenPipeError, ConnectionResetError):
            pass


class MjpegServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("innopilot_front_mjpeg_bridge")
    capture_thread = threading.Thread(
        target=capture_frames, args=(node,), name="front-camera-capture", daemon=True
    )
    capture_thread.start()

    server = MjpegServer((HOST, PORT), MjpegHandler)

    def stop_service(_signum: int, _frame: object) -> None:
        STOP.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop_service)
    signal.signal(signal.SIGINT, stop_service)

    node.get_logger().info(
        f"Front MJPEG stream: http://{HOST}:{PORT}/stream.mjpg"
    )
    try:
        server.serve_forever(poll_interval=0.5)
    finally:
        STOP.set()
        server.server_close()
        capture_thread.join(timeout=4.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
