#!/usr/bin/env bash
# Build Pangolin and ORB-SLAM3 (library only) into $PREFIX (default /opt/orbslam3), with the
# fixes they need for Ubuntu 24.04's compilers. Used by Dockerfile.robots; runs as root.
set -euo pipefail
PREFIX=${PREFIX:-/opt/orbslam3}
JOBS=${JOBS:-4}
PANGOLIN=v0.9.1
ORBSLAM3=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4   # master after v1.0, with its bug fixes

apt-get update
apt-get install -y --no-install-recommends libepoxy-dev libglew-dev libboost-serialization-dev \
  libssl-dev libeigen3-dev libopencv-dev cmake g++ git
rm -rf /var/lib/apt/lists/*
mkdir -p "$PREFIX"

# Pangolin: ORB-SLAM3 links it for its viewer (not used here, but required to build).
git clone --depth 1 --branch $PANGOLIN https://github.com/stevenlovegrove/Pangolin.git /tmp/Pangolin
cmake -S /tmp/Pangolin -B /tmp/Pangolin/build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PREFIX" -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_TESTS=OFF \
  -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_FFMPEG=OFF
cmake --build /tmp/Pangolin/build -j"$JOBS"
cmake --install /tmp/Pangolin/build
rm -rf /tmp/Pangolin

# ORB-SLAM3
SRC="$PREFIX/ORB_SLAM3"
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$SRC"
git -C "$SRC" checkout -q $ORBSLAM3
cd "$SRC"
# C++17 (Pangolin 0.9 needs it); any OpenCV 4; std::chrono::monotonic_clock is gone.
sed -i 's/-std=c++11/-std=c++17/g; s/-std=c++0x/-std=c++17/g; s/find_package(OpenCV 4.4)/find_package(OpenCV 4 REQUIRED)/' \
  CMakeLists.txt
grep -rl monotonic_clock --include=*.cc --include=*.h . | xargs sed -i 's/monotonic_clock/steady_clock/g'
# A std::map allocator must allocate pair<const Key, T>: here Key is KeyFrame*, so KeyFrame* const.
sed -i 's/std::pair<const KeyFrame\*, g2o::Sim3>/std::pair<KeyFrame* const, g2o::Sim3>/' include/LoopClosing.h
# A counter declared bool: C++17 forbids ++ on bool.
sed -i 's/bool mnFullBAIdx;/int mnFullBAIdx;/' include/LoopClosing.h
for lib in DBoW2 g2o; do
  cmake -S Thirdparty/$lib -B Thirdparty/$lib/build -DCMAKE_BUILD_TYPE=Release
  cmake --build Thirdparty/$lib/build -j"$JOBS"
done
tar -xzf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PREFIX"
cmake --build build --target ORB_SLAM3 -j"$JOBS"
rm -rf build Thirdparty/*/build .git
# Register the libraries with the loader: a program's RUNPATH covers only its own dependencies, not
# those of the libraries it loads (libpango_display needs libpango_windowing, for one).
printf '%s\n' "$PREFIX/lib" "$SRC/lib" "$SRC/Thirdparty/DBoW2/lib" "$SRC/Thirdparty/g2o/lib" \
  > /etc/ld.so.conf.d/orbslam3.conf
ldconfig
echo "ORB-SLAM3 built: $SRC/lib/libORB_SLAM3.so"
