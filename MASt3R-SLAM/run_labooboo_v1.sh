#!/bin/bash
set -euo pipefail

# Run MASt3R-SLAM on .mp4 from project root.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

DATASET="datasets/fusion_1600x480_30fps.mp4"
CONFIG="config/base.yaml"
CALIB=""
NO_VIZ=""
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dataset)
      DATASET="$2"
      shift 2
      ;;
    --config)
      CONFIG="$2"
      shift 2
      ;;
    --calib)
      CALIB="$2"
      shift 2
      ;;
    --viz)
      shift
      ;;
    --no-viz)
      NO_VIZ="--no-viz"
      shift
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

if [ ! -f "$DATASET" ]; then
  echo "Error: dataset file not found: $DATASET"
  exit 1
fi

if [ -n "$CALIB" ] && [ ! -f "$CALIB" ]; then
  echo "Error: calibration file not found: $CALIB"
  exit 1
fi

# Ensure local MASt3R source is discoverable.
export PYTHONPATH="$SCRIPT_DIR/thirdparty/mast3r:$SCRIPT_DIR:${PYTHONPATH:-}"

CMD=(python main.py --dataset "$DATASET" --config "$CONFIG")
if [ -n "$CALIB" ]; then
  CMD+=(--calib "$CALIB")
fi
if [ -n "$NO_VIZ" ]; then
  CMD+=("$NO_VIZ")
fi
CMD+=("${EXTRA_ARGS[@]}")

exec "${CMD[@]}"
