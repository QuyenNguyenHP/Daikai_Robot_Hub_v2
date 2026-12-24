"""Compatibility entry point for tools/diagnostics/test_stereo_obstacle_loop.py."""
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from tools.diagnostics.test_stereo_obstacle_loop import main

    raise SystemExit(main())
