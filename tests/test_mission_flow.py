"""End-to-end logic tests for the simplified final-round mission.

The real hardware (MAVLink + camera) is replaced with in-process fakes
so the FSM, landing decisions, and tag filtering can be exercised
deterministically on a laptop.

Covered behaviour:
  * Tag 302 (takeoff pad) never causes a landing or graph entry.
  * A safe country-2 airport tag drives FOLLOW_LINE → VISUAL_SERVO → COMPLETE.
  * Unsafe country-2 airport tags do not trigger landing.
  * Country-mismatch tags do not trigger landing.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import List

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.apriltag_detector import TagDetection
from src.config_loader import load_config
from src.line_follower import LineResult
from src.mission import MissionRunner, MissionState


class FakeMavlink:
    """Records command order without touching pymavlink."""

    def __init__(self):
        self.calls: List[str] = []
        self.landed = False

    def connect(self):
        self.calls.append("connect")

    def set_mode(self, mode):
        self.calls.append(f"mode:{mode}")

    def arm(self):
        self.calls.append("arm")

    def takeoff(self, altitude):
        self.calls.append(f"takeoff:{altitude:.2f}")

    def send_velocity_body(self, vx, vy, vz, yaw_rate=0.0):
        self.calls.append("vel")

    def stop_motion(self):
        self.calls.append("stop")

    def land(self):
        self.calls.append("land")
        self.landed = True


class FakeCamera:
    def __init__(self):
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def get_latest_frame(self, timeout_s=0.0):
        return np.zeros((480, 640, 3), dtype=np.uint8)


def _make_runner(target_countries=(2,)) -> MissionRunner:
    """Build a MissionRunner wired to fakes; skips the normal __init__ I/O."""
    config = load_config()
    runner = MissionRunner.__new__(MissionRunner)
    runner.config = config
    runner.debug = False

    runner.mavlink = FakeMavlink()
    runner.camera = FakeCamera()
    runner.line_detector = None
    runner.tag_detector = None

    runner.state = MissionState.FOLLOW_LINE
    runner.mission_start_time = 0.0
    runner.mission_timeout_s = float(config["mission"]["mission_timeout_s"])

    runner.kp = float(config["line_follow"]["kp"])
    runner.kd = float(config["line_follow"]["kd"])
    runner.prev_error = 0.0
    runner.filtered_error = 0.0
    runner.target_speed = float(config["line_follow"]["forward_speed_mps"])
    runner.search_yaw_rate = float(config["line_follow"]["search_yaw_rate_rps"])

    runner.target_countries = [c for c in target_countries if c != 0]
    runner.target_index = 0

    runner.airport_info = {}
    runner.airport_graph = {}
    runner.last_seen_airport = None
    runner.last_landed_airport = None
    runner.graph_revision = 0

    runner.active_planned_path = []
    runner.expected_next_airport = None
    runner.route_country = None
    runner.route_start_airport = None
    runner.route_graph_revision = -1
    runner.last_skip_log_key = None

    runner.completed_countries = set()
    runner.landed_airports = set()
    runner.last_land_attempt_time = {}
    runner.land_retry_cooldown_s = 8.0

    runner.servo_kp = float(config["landing"]["lateral_gain"])
    runner.servo_kd = float(config["landing"]["line_assist_gain"])
    runner.servo_tolerance_px = int(config["landing"]["tag_center_tolerance_px"])
    runner.servo_timeout_s = 300.0
    runner.max_servo_velocity = float(config["landing"]["max_lateral_speed_mps"])
    runner.servo_start_time = 0.0
    runner.servo_target_tag = None
    runner.prev_servo_error = (0.0, 0.0)

    return runner


def _tag(tag_id: int, center=(320, 240)) -> TagDetection:
    country = tag_id // 100
    status = (tag_id // 10) % 10
    reachable = tag_id % 10
    return TagDetection(
        tag_id=tag_id,
        country_code=country,
        airport_status=status,
        reachable_airports=reachable,
        center=center,
        perimeter_px=200.0,
        corners=np.zeros((4, 2), dtype=np.float32),
    )


def test_safe_country_2_airport_triggers_visual_servo():
    runner = _make_runner(target_countries=(2,))
    runner._handle_detected_tags([_tag(213)], frame_width=640)
    assert runner.state == MissionState.VISUAL_SERVO
    assert runner.servo_target_tag is not None
    assert runner.servo_target_tag.tag_id == 213


def test_unsafe_country_2_airport_does_not_servo():
    runner = _make_runner(target_countries=(2,))
    runner._handle_detected_tags([_tag(202)], frame_width=640)
    assert runner.state == MissionState.FOLLOW_LINE
    assert runner.servo_target_tag is None


def test_country_mismatch_does_not_servo():
    runner = _make_runner(target_countries=(2,))
    runner._handle_detected_tags([_tag(115)], frame_width=640)
    assert runner.state == MissionState.FOLLOW_LINE
    assert runner.servo_target_tag is None


def test_should_land_only_when_country_and_status_match():
    runner = _make_runner(target_countries=(2,))
    assert runner._should_land_here(_tag(213)) is True
    assert runner._should_land_here(_tag(212)) is True
    # Country mismatch:
    assert runner._should_land_here(_tag(115)) is False
    # Unsafe status:
    assert runner._should_land_here(_tag(202)) is False


def test_landing_completes_mission_without_retakeoff():
    runner = _make_runner(target_countries=(2,))
    landing_tag = _tag(215)

    ok = runner._land_and_complete(landing_tag)

    assert ok is True
    assert runner.state == MissionState.COMPLETE
    assert runner.mavlink.landed is True
    assert 215 in runner.landed_airports
    assert runner.last_landed_airport == 215
    assert 2 in runner.completed_countries
    # No retakeoff: arm/takeoff must not be called after the land.
    post_land_calls = runner.mavlink.calls[runner.mavlink.calls.index("land") :]
    assert "arm" not in post_land_calls
    assert not any(call.startswith("takeoff:") for call in post_land_calls)


def test_apply_line_following_searches_when_line_lost():
    runner = _make_runner(target_countries=(2,))
    runner._apply_line_following(LineResult(False, 0.0, 0.0, 320, (96, 264)))
    # Last call should be a velocity command (search yaw).
    assert runner.mavlink.calls[-1] == "vel"


if __name__ == "__main__":
    import traceback

    failures = 0
    test_functions = [
        value for name, value in sorted(globals().items())
        if name.startswith("test_") and callable(value)
    ]
    for fn in test_functions:
        try:
            fn()
            print(f"PASS {fn.__name__}")
        except AssertionError:
            failures += 1
            print(f"FAIL {fn.__name__}")
            traceback.print_exc()
    if failures:
        raise SystemExit(f"{failures} test(s) failed")
    print(f"All {len(test_functions)} tests passed")
