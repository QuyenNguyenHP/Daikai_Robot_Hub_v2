"""Compatibility entry point for tools/models/download_models.py."""
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from tools.models.download_models import main

    raise SystemExit(main())
