#!/usr/bin/env python3
"""Run directly from the source tree, or use ros2 run voice_client voice_selftest."""
from pathlib import Path
import sys

source_root = Path(__file__).resolve().parents[1]
if (source_root / 'voice_client').is_dir():
    sys.path.insert(0, str(source_root))

from voice_client.selftest import main

if __name__ == '__main__':
    sys.exit(main())
