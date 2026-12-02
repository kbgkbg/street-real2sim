#!/bin/bash
# Ceres(CUDA + cuDSS) -> pycolmap(COLMAP 4.2.1, CUDA) 를 RTX 5090(sm_120)용으로 빌드해서 gs/.venv 에 설치한다.
# pip 의 pycolmap-cuda12 는 Ceres 가 CUDA 없이 빌드돼 번들 조정이 CPU 로만 돈다 (2026-12-02 확인).
# 필요 apt: ninja-build libmetis-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev libcgal-dev
#           libfreeimage-dev libopenimageio-dev libcudss0-dev-cuda-12 (설치됨)
set -euo pipefail
B=$HOME/livox_ws/build_sfm
mkdir -p $B && cd $B
export CUDA_HOME=/usr/local/cuda-12.8 PATH=/usr/local/cuda-12.8/bin:$PATH
CUDSS=$B/cudss_cmake
# NVIDIA 패키지의 cudss-config.cmake 가 헤더 위치를 못 찾아서 직접 알려 준다
CUDSS_ARGS="-Dcudss_DIR=$CUDSS"
CUDSS_LIB=/usr/lib/x86_64-linux-gnu/libcudss/12
mkdir -p $B/install/lib
for f in $CUDSS_LIB/libcudss*.so*; do ln -sf $f $B/install/lib/; done   # cuDSS 폴더가 시스템 검색 경로에 없어서 rpath 폴더에 걸어 둔다
J=$(nproc)
STEP=${STEP:-0}   # STEP=3 이면 pycolmap 만 다시

if [ "$STEP" -lt 3 ]; then
echo "[build] 0/3 abseil (최신 Ceres 가 필요로 함, apt 판 대신 직접)"
[ -d abseil-cpp ] || git clone --depth 1 --branch 20260817.0 https://github.com/abseil/abseil-cpp.git
[ -f $B/install/lib/libabsl_base.so ] || cmake -S abseil-cpp -B absl-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DABSL_PROPAGATE_CXX_STD=ON -DCMAKE_CXX_STANDARD=17 -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX=$B/install
cmake --build absl-build -j $J
cmake --install absl-build

echo "[build] 1/3 Ceres (CUDA + cuDSS)"
rm -rf ceres-build
[ -d ceres-solver ] || git clone --depth 1 https://github.com/ceres-solver/ceres-solver.git
cmake -S ceres-solver -B ceres-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=$B/install \
  -DUSE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=120 $CUDSS_ARGS \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DBUILD_SHARED_LIBS=ON \
  -DCMAKE_INSTALL_PREFIX=$B/install
cmake --build ceres-build -j $J
cmake --install ceres-build
if grep -q "^#define CERES_NO_CUDSS" $B/install/include/ceres/internal/config.h; then
  echo "[build] Ceres 가 cuDSS 를 못 찾음 (cuDSS >= 1.0 필요: sudo apt install libcudss1-dev-cuda-12)"; exit 1
fi
echo "[build] Ceres: CUDA + cuDSS 켜짐"

echo "[build] 2/3 COLMAP 본체 (CUDA)"
[ -d colmap ] || git clone --depth 1 --branch 4.2.1 https://github.com/colmap/colmap.git
cmake -S colmap -B colmap-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=$B/install \
  -DCUDA_ENABLED=ON -DCMAKE_CUDA_ARCHITECTURES=120 -DGUI_ENABLED=OFF -DTESTS_ENABLED=OFF -DONNX_ENABLED=OFF $CUDSS_ARGS \
  -DCMAKE_INSTALL_PREFIX=$B/install -DCMAKE_INSTALL_RPATH=$B/install/lib
cmake --build colmap-build -j $J
cmake --install colmap-build
fi

echo "[build] 3/3 pycolmap"
uv pip uninstall --python $HOME/livox_ws/gs/.venv/bin/python pycolmap-cuda12 || true
LD_LIBRARY_PATH=$B/install/lib:$CUDSS_LIB CMAKE_PREFIX_PATH=$B/install \
CMAKE_ARGS="$CUDSS_ARGS -DONNX_ENABLED=OFF -DCUDA_ENABLED=ON -DCMAKE_CUDA_ARCHITECTURES=120 -DGUI_ENABLED=OFF -DCeres_DIR=$B/install/lib/cmake/Ceres -DCMAKE_BUILD_RPATH=$B/install/lib -DCMAKE_INSTALL_RPATH=$B/install/lib" \
CMAKE_BUILD_PARALLEL_LEVEL=$J \
  uv pip install --python $HOME/livox_ws/gs/.venv/bin/python -v ./colmap
LD_LIBRARY_PATH=$B/install/lib:$CUDSS_LIB $HOME/livox_ws/gs/.venv/bin/python -c "import pycolmap; print('pycolmap', pycolmap.__version__, 'CUDA', pycolmap.has_cuda)"
echo "[build] 끝"
