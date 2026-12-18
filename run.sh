#!/usr/bin/env bash
# Start the String of Pearls GUI on http://127.0.0.1:7352
cd "$(dirname "$0")" && exec python3 -m pearls.gui
