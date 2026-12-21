#!/usr/bin/env bash
# Installs VGGT-SLAM 2.0 and its CUDA PyTorch stack into the repo's uv venv (.venv),
# for slam.py and viewer.py --slam. Needs an NVIDIA GPU, its driver, git and uv.
#
#   firmware/receiver/setup_vggt_slam.sh
#
# Sources are cloned into third_party/ at pinned commits. VGGT-SLAM's optional
# open-set object detection (SAM 3, Perception Encoder) is not installed.
# The model weights (VGGT-1B ~5 GB, SALAD, DINOv2) download on first run into
# the torch hub cache (~/.cache/torch/hub).
#
# Override the PyTorch build for GPUs that the default CUDA 12.1 build doesn't
# support (e.g. RTX 50-series needs CUDA 12.8):
#   TORCH_PKGS="torch==2.7.1 torchvision==0.22.1" \
#   TORCH_INDEX=https://download.pytorch.org/whl/cu128 firmware/receiver/setup_vggt_slam.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TP="$ROOT/third_party"

VGGT_SLAM_REV=35327ac28b7d193df9ccc39ba6346052bb6f1207   # MIT-SPARK/VGGT-SLAM (2.0), 2026-06-29
VGGT_REV=13b2c09d36e2d47b7d61f37dd0d61252e6b80aae        # MIT-SPARK/VGGT_SPARK (their VGGT fork)
SALAD_REV=33ca9c0ca1e10cbb21efc0d6a5fcb6d45688e42d       # Dominic101/salad (loop-closure retrieval)

TORCH_PKGS=${TORCH_PKGS:-"torch==2.3.1 torchvision==0.18.1"}   # VGGT-SLAM's tested versions
TORCH_INDEX=${TORCH_INDEX:-https://download.pytorch.org/whl/cu121}

clone() {  # clone DIR URL REV
  if [ ! -d "$TP/$1/.git" ]; then
    git clone -q "$2" "$TP/$1"
  fi
  git -C "$TP/$1" fetch -q origin
  git -C "$TP/$1" checkout -q "$3"
}

cd "$ROOT"
mkdir -p "$TP"
command -v nvidia-smi >/dev/null || echo "warning: nvidia-smi not found; VGGT-SLAM needs an NVIDIA GPU" >&2
if [ ! -d .venv ]; then
  # The system Python, not one uv downloads: uv's Python builds lack Bluetooth
  # sockets (socket.AF_BLUETOOTH), which the receiver needs.
  uv venv --python-preference only-system --python 3.12
fi
PY=(--python "$ROOT/.venv")

echo "== cloning sources into third_party/"
clone VGGT-SLAM https://github.com/MIT-SPARK/VGGT-SLAM.git "$VGGT_SLAM_REV"
clone vggt https://github.com/MIT-SPARK/VGGT_SPARK.git "$VGGT_REV"
clone salad https://github.com/Dominic101/salad.git "$SALAD_REV"

echo "== installing PyTorch ($TORCH_PKGS) from $TORCH_INDEX"
# shellcheck disable=SC2086
uv pip install "${PY[@]}" $TORCH_PKGS --index-url "$TORCH_INDEX"

echo "== installing VGGT-SLAM and the receiver requirements"
# Keep the PyTorch build installed above: VGGT-SLAM's own torch pins are left out
# and the installed versions are held as constraints.
REQS="$(mktemp)"; CONS="$(mktemp)"
trap 'rm -f "$REQS" "$CONS"' EXIT
grep -v -E '^\s*(torch|torchvision)\s*(==|$)' "$TP/VGGT-SLAM/requirements.txt" > "$REQS"
uv pip freeze "${PY[@]}" | grep -E '^(torch|torchvision)==' > "$CONS"
uv pip install "${PY[@]}" -c "$CONS" \
  -r "$REQS" -r "$ROOT/firmware/receiver/requirements.txt" \
  -e "$TP/salad" -e "$TP/vggt" -e "$TP/VGGT-SLAM"

echo "== checking the GPU"
"$ROOT/.venv/bin/python" - <<'EOF'
import socket
import torch
if not hasattr(socket, "AF_BLUETOOTH"):
    print("warning: this Python has no Bluetooth sockets, so viewer.py can only replay recordings. "
          "Delete .venv and run this script again to rebuild it from the system Python.")
if not torch.cuda.is_available():
    raise SystemExit("PyTorch cannot see a CUDA GPU: check the NVIDIA driver, or set TORCH_INDEX/TORCH_PKGS")
for i in range(torch.cuda.device_count()):
    p = torch.cuda.get_device_properties(i)
    print(f"cuda:{i} {p.name}, {p.total_memory / 2**30:.0f} GiB, compute {p.major}.{p.minor}")
import vggt_slam.solver, vggt.models.vggt  # noqa: F401  (imports resolve)
print("VGGT-SLAM installed")
EOF
