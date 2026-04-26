"""Tests for AprilTag metadata decoding and ignored-tag filtering.

These tests do not need OpenCV's camera/aruco runtime — they exercise the
pure decode/filter logic that the mission relies on for landing decisions.
"""

from __future__ import annotations

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.apriltag_detector import AprilTagDetector


def test_country_2_safe_airport_decodes():
    metadata = AprilTagDetector.decode_airport_metadata(213)
    assert metadata == {
        "country_code": 2,
        "airport_status": 1,
        "reachable_airports": 3,
    }


def test_country_2_unsafe_airport_decodes():
    metadata = AprilTagDetector.decode_airport_metadata(202)
    assert metadata == {
        "country_code": 2,
        "airport_status": 0,
        "reachable_airports": 2,
    }


def test_invalid_status_digit_returns_none():
    # Tens digit must be 0 or 1; anything else is rejected.
    assert AprilTagDetector.decode_airport_metadata(255) is None
    assert AprilTagDetector.decode_airport_metadata(290) is None


def test_out_of_range_tag_returns_none():
    assert AprilTagDetector.decode_airport_metadata(99) is None
    assert AprilTagDetector.decode_airport_metadata(1000) is None


def test_takeoff_pad_tag_decodes_as_unsafe_country_3():
    # Tag 302 is reserved for the takeoff pad. The raw decoder still
    # returns metadata; the detector layer is what filters it out.
    metadata = AprilTagDetector.decode_airport_metadata(302)
    assert metadata == {
        "country_code": 3,
        "airport_status": 0,
        "reachable_airports": 2,
    }


def test_detector_drops_ignored_tag_ids():
    detector = AprilTagDetector({"ignore_tag_ids": [302, 999]})
    # Internal set should reflect configured ignore list.
    assert detector._ignored_tag_ids == {302, 999}


def test_detector_default_ignores_takeoff_pad_only():
    detector = AprilTagDetector({})
    assert detector._ignored_tag_ids == {302}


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
