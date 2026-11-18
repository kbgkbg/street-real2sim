#!/bin/bash
# Mid-360s 드라이버 + FAST-LIO2 매핑 동시 실행. 종료 시 라이다를 대기(IDLE) 모드로 전환
source $HOME/livox_ws/env.sh
cd $HOME/livox_ws/maps
ros2 launch livox_ros_driver2 msg_MID360s_launch.py &
DRV=$!
cleanup() {
  kill -INT $DRV 2>/dev/null; wait $DRV 2>/dev/null
  $HOME/livox_ws/tools/livox_mode sleep
}
trap cleanup EXIT
sleep 2
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=true
