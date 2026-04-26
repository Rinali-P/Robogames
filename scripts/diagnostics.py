"""Lightweight diagnostics for quick preflight verification on the drone."""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import cv2

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.config_loader import load_config


def main() -> None:
    config = load_config("config/defaults.json")
    print("[diagnostics] Loaded configuration:")
    print(json.dumps(config, indent=2))

    source = config["camera"].get("source")
    if source is None:
        host = config["camera"].get("host", "")
        port = config["camera"].get("port", "")
        source = f"rtsp://{host}:{port}/"
    if isinstance(source, str) and source.isdigit():
        source = int(source)

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        print(f"[diagnostics] Failed to open camera source: {source}")
    else:
        started = time.time()
        frame = None
        while time.time() - started < 2.0:
            ok, frame = cap.read()
            if ok and frame is not None:
                break
        if frame is None:
            print("[diagnostics] Camera opened but no frame was read")
        else:
            height, width = frame.shape[:2]
            print(f"[diagnostics] Camera read ok: {width}x{height}")
    cap.release()

    print("[diagnostics] Run scripts/test_mavlink.py for MAVLink heartbeat check")


if __name__ == "__main__":
    main()
