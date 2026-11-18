#!/bin/bash
# 표준 방식으로 재설치: SDK는 /usr/local, pcl_ros는 apt
set -e
WS=$HOME/livox_ws

echo "== 1. Livox-SDK2 -> /usr/local 설치 =="
cd $WS/Livox-SDK2/build
cmake .. -DCMAKE_INSTALL_PREFIX=/usr/local -DCMAKE_BUILD_TYPE=Release > /dev/null
make -j$(nproc) > /dev/null
sudo make install
sudo ldconfig

echo "== 2. pcl_ros apt 설치 =="
sudo apt-get update
sudo apt-get install -y ros-jazzy-pcl-ros

echo "== 3. 로컬 설치본 정리 =="
rm -rf $WS/sdk_install $WS/src/perception_pcl $WS/build $WS/install $WS/log
cat > $WS/env.sh <<'EOF'
source /opt/ros/jazzy/setup.bash
if [ -f $HOME/livox_ws/install/setup.bash ]; then source $HOME/livox_ws/install/setup.bash; fi
EOF

echo "== 4. 공식 build.sh로 워크스페이스 빌드 =="
source /opt/ros/jazzy/setup.bash
cd $WS/src/livox_ros_driver2
./build.sh jazzy

echo "== 완료 =="
