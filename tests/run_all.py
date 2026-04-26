"""Run every test_*.py file in this directory and exit non-zero on failure.

Usage from the project root:
    python3 tests/run_all.py
"""

from __future__ import annotations

import runpy
import sys
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = TESTS_DIR.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


def main() -> None:
    test_files = sorted(p for p in TESTS_DIR.glob("test_*.py"))
    if not test_files:
        raise SystemExit("No test files found in tests/")

    failed: list[str] = []
    for test_file in test_files:
        print(f"\n=== {test_file.name} ===")
        try:
            runpy.run_path(str(test_file), run_name="__main__")
        except SystemExit as exc:
            if exc.code:
                failed.append(test_file.name)

    if failed:
        joined = ", ".join(failed)
        raise SystemExit(f"\nFAILED test files: {joined}")
    print(f"\nAll test files passed ({len(test_files)} files).")


if __name__ == "__main__":
    main()
