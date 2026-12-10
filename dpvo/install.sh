#!/usr/bin/env bash
# Install DPV-SLAM (github.com/princeton-vl/DPVO) for dpvo/dpvo_node.py: PyTorch with CUDA, DPVO's
# CUDA extensions and its trained network, into the system Python, where rclpy is. Used by
# Dockerfile.robots; runs as root. Builds without a GPU, for the GPU named by CUDA_ARCH.
set -euo pipefail
PREFIX=${PREFIX:-/opt/dpvo}
JOBS=${JOBS:-4}
CUDA_ARCH=${CUDA_ARCH:-8.9}  # compute capability: nvidia-smi --query-gpu=compute_cap --format=csv
DPVO=0ac95b656d1fda91c271d2a106460d19ad966fc7   # main, 2026-09-20
CUDA=12.6                    # nvcc for the extensions: CUDA 12, like PyTorch's build (12.1)
MODELS='https://www.dropbox.com/scl/fo/2g6e134ruh1acmaye5bmy/AK0DY9WLZ25elq-7N7sJcB0/models.zip?rlkey=4j336vcc4h324j4p4ji3ppl0t&dl=1'
MODELS_SHA256=89f43de2c92676ddcf7f49e8ae3f8940b7af73f549a7a5b8308850b67de78479

apt-get update
apt-get install -y --no-install-recommends python3-pip python3-setuptools python3-wheel git \
  unzip wget ca-certificates
wget -qO /tmp/cuda-keyring.deb \
  https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
dpkg -i /tmp/cuda-keyring.deb
rm /tmp/cuda-keyring.deb
apt-get update
apt-get install -y --no-install-recommends cuda-nvcc-${CUDA/./-} cuda-cudart-dev-${CUDA/./-} \
  cuda-cccl-${CUDA/./-}
rm -rf /var/lib/apt/lists/*
export CUDA_HOME=/usr/local/cuda-$CUDA

# PyTorch as DPVO was tested with. numpy and scipy stay the versions ROS was built with.
python3 -c 'import numpy, scipy; print(f"numpy=={numpy.__version__}\nscipy=={scipy.__version__}")' \
  > /tmp/constraints.txt
echo 'torch==2.3.1' >> /tmp/constraints.txt
PIP=(pip3 install --no-cache-dir --break-system-packages --constraint /tmp/constraints.txt)
"${PIP[@]}" torch==2.3.1 --index-url https://download.pytorch.org/whl/cu121
"${PIP[@]}" torch_scatter==2.1.2 --find-links https://data.pyg.org/whl/torch-2.3.0+cu121.html
"${PIP[@]}" einops numba pypose yacs ninja

# DPVO and its CUDA extensions (cuda_corr, cuda_ba, lietorch_backends); Eigen 3.4 from Ubuntu.
git clone https://github.com/princeton-vl/DPVO.git "$PREFIX/DPVO"
git -C "$PREFIX/DPVO" checkout -q $DPVO
mkdir -p "$PREFIX/DPVO/thirdparty"
ln -s /usr/include/eigen3 "$PREFIX/DPVO/thirdparty/eigen-3.4.0"
# Without an __init__.py, setup.py's find_packages() leaves dpvo.loop_closure out, which DPVO
# always imports (it works from the repo's folder, not installed).
touch "$PREFIX/DPVO/dpvo/loop_closure/__init__.py"
cd "$PREFIX/DPVO"
TORCH_CUDA_ARCH_LIST=$CUDA_ARCH MAX_JOBS=$JOBS "${PIP[@]}" --no-build-isolation .
rm -rf build .git /tmp/constraints.txt

# The trained network (models.zip from DPVO's download_models_and_data.sh).
wget -qO /tmp/models.zip "$MODELS"
echo "$MODELS_SHA256  /tmp/models.zip" | sha256sum -c -
unzip -o /tmp/models.zip -d "$PREFIX/models"
rm /tmp/models.zip

python3 -c 'import torch, torch_scatter, cuda_corr, cuda_ba, lietorch_backends, dpvo.config'
echo "DPVO installed: $PREFIX/models/dpvo.pth, torch $(python3 -c 'import torch; print(torch.__version__)')"
