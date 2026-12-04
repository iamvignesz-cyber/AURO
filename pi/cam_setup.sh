#!/usr/bin/env bash
set -euo pipefail

# Lock manual webcam exposure for steady ~30 fps HSV tracking (default: Logitech C270 or first V4L2 device)
DEV="${1:-}"
if [ -z "$DEV" ]; then
  DEV=$(ls /dev/v4l/by-id/*video-index0 2>/dev/null | head -n 1 || true)
fi
if [ -z "$DEV" ]; then
  DEV="/dev/video0"
fi

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "Error: v4l2-ctl not found. Install v4l-utils (sudo apt install v4l-utils)." >&2
  exit 1
fi

if [ ! -e "$DEV" ]; then
  echo "Error: camera device not found at $DEV" >&2
  exit 1
fi

echo "Configuring manual exposure on $DEV ..."
v4l2-ctl -d "$DEV" --set-ctrl=exposure_dynamic_framerate=0
v4l2-ctl -d "$DEV" --set-ctrl=auto_exposure=1
v4l2-ctl -d "$DEV" --set-ctrl=exposure_time_absolute=120
echo "Done."
