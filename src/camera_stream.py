"""OpenCV VideoCapture camera client with low-latency frame buffering."""

from __future__ import annotations

import queue
import threading
import time
from typing import Optional

import cv2


class CameraStream:
    """Continuously receive frames from camera server and keep latest samples."""

    def __init__(self, config: dict):
        source = config.get("source")
        if source is None:
            host = str(config.get("host", ""))
            port = str(config.get("port", ""))
            source = f"rtsp://{host}:{port}/"
        if isinstance(source, str) and source.isdigit():
            source = int(source)

        self.source = source
        self.reconnect_delay_s = float(config.get("reconnect_delay_s", 1.0))
        self.channels = int(config.get("channels", 3))
        self.expected_width = int(config.get("expected_width", 640))
        self.expected_height = int(config.get("expected_height", 480))
        self.buffer_size = int(config.get("buffer_size", 1))
        self.capture_fps = float(config.get("capture_fps", 0.0))
        self._queue: queue.Queue[np.ndarray] = queue.Queue(
            maxsize=int(config.get("max_queue_size", 2))
        )
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

    def start(self) -> None:
        """Start background reader thread."""
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop camera thread."""
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def get_latest_frame(self, timeout_s: float = 0.0) -> Optional[np.ndarray]:
        """Return the latest frame; old frames are dropped to preserve control latency."""
        try:
            if timeout_s > 0.0:
                return self._queue.get(timeout=timeout_s)
            return self._queue.get_nowait()
        except queue.Empty:
            return None

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            cap = cv2.VideoCapture(self.source)
            if self.buffer_size > 0:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, float(self.buffer_size))
            if self.expected_width > 0:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.expected_width))
            if self.expected_height > 0:
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.expected_height))
            if self.capture_fps > 0.0:
                cap.set(cv2.CAP_PROP_FPS, float(self.capture_fps))

            if not cap.isOpened():
                print(f"[camera] Failed to open capture source: {self.source}")
                cap.release()
                time.sleep(self.reconnect_delay_s)
                continue

            print(f"[camera] Capture opened: {self.source}")
            logged_size_mismatch = False
            try:
                while not self._stop_event.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        print("[camera] Frame read failed; reconnecting")
                        break

                    height, width = frame.shape[:2]
                    if width != self.expected_width or height != self.expected_height:
                        if not logged_size_mismatch:
                            print(
                                f"[camera] Resizing frame {width}x{height} -> "
                                f"{self.expected_width}x{self.expected_height}"
                            )
                            logged_size_mismatch = True
                        frame = cv2.resize(
                            frame,
                            (self.expected_width, self.expected_height),
                            interpolation=cv2.INTER_AREA,
                        )

                    # Drop stale samples under load so controller always sees latest scene.
                    while self._queue.full():
                        try:
                            self._queue.get_nowait()
                        except queue.Empty:
                            break
                    self._queue.put(frame)
            finally:
                cap.release()

            if not self._stop_event.is_set():
                time.sleep(self.reconnect_delay_s)
