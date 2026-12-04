#!/usr/bin/env bash
set -euo pipefail

# Run vision and system resource benchmark directly on the Raspberry Pi 4.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"

echo "Running Pi 4 benchmark on sample fixture..."
python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png
