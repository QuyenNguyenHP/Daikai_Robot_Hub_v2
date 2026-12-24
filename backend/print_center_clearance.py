"""Compatibility entry point for tools/diagnostics/print_center_clearance.py."""
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from tools.diagnostics.print_center_clearance import main

    raise SystemExit(main())
