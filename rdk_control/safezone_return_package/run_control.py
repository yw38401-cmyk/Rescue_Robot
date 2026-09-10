#!/usr/bin/env python3
"""Run the packaged safe-zone controller through the existing robot gateway."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "control"))
sys.path.insert(0, str(ROOT / "control" / "modes"))

from safe_zone_return import main

if __name__ == "__main__":
    raise SystemExit(main())
