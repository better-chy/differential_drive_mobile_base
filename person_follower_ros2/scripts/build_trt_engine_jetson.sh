#!/usr/bin/env bash
# Compile YOLO11 static ONNX into FP16 TensorRT engine directly on Jetson AGX Xavier.
# Uses trtexec (TensorRT 8.5, from the libnvinfer-bin package) - no PyTorch needed on Jetson!
# NOTE: trtexec is NOT always preinstalled with JetPack. If missing:
#   sudo apt-get install -y libnvinfer-bin
# (nvidia-tensorrt / tensorrt-libs are meta-packages only and do NOT ship the trtexec binary)
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "Usage: $0 <input.onnx> [output.engine]"
  echo "Example: $0 ~/models/yolo11n.onnx ~/models/yolo11n_fp16.engine"
  exit 1
fi

ONNX_PATH="$1"
ENGINE_PATH="${2:-${ONNX_PATH%.onnx}_fp16.engine}"
TRTEXEC="${TRTEXEC:-/usr/src/tensorrt/bin/trtexec}"

if [ ! -f "$ONNX_PATH" ]; then
  echo "ERROR: ONNX file not found: $ONNX_PATH"
  exit 1
fi

if [ ! -x "$TRTEXEC" ]; then
  if command -v trtexec >/dev/null 2>&1; then
    TRTEXEC="$(command -v trtexec)"
  else
    echo "ERROR: trtexec not found at /usr/src/tensorrt/bin/trtexec"
    echo "  trtexec ships in the libnvinfer-bin package (not always preinstalled):"
    echo "    sudo apt-get install -y libnvinfer-bin"
    echo "  NOTE: nvidia-tensorrt / tensorrt-libs are meta-packages without the binary."
    echo "  Offline (no internet on Jetson): download the .deb on a PC, copy it over,"
    echo "    then run 'sudo dpkg -i libnvinfer-bin*.deb'."
    exit 1
  fi
fi

mkdir -p "$(dirname "$ENGINE_PATH")"

echo "=== Building FP16 TensorRT engine on Jetson ==="
echo "  Input : $ONNX_PATH"
echo "  Output: $ENGINE_PATH"
echo "  Tool  : $TRTEXEC"

"$TRTEXEC" \
  --onnx="$ONNX_PATH" \
  --saveEngine="$ENGINE_PATH" \
  --fp16 \
  --workspace=2048

echo "=== Build complete: $ENGINE_PATH ==="
echo "Verify JetPack TensorRT python binding with:"
echo "  python3 -c 'import tensorrt; print(tensorrt.__version__)'"
