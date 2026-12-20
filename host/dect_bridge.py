#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Voice bridge for the ESP32-S3 DECT base; the code is in host/dectbridge/. --help for use."""
import os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dectbridge.cli import main  # noqa: E402

if __name__ == "__main__":
    main()
