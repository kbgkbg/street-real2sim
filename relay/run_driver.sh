#!/bin/bash
# 중계용 Livox ROS Driver2 실행. 드라이버 코드는 그대로 두고 설정 파일만 바꿔서 띄운다 (호스트 IP 192.168.1.50).
# 파라미터는 launch_ROS2/msg_MID360s_launch.py 와 같다.
source $HOME/livox_ws/env.sh
DIR=$(cd "$(dirname "$0")" && pwd)
exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -r __node:=livox_lidar_publisher \
  -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 -p output_data_type:=0 \
  -p frame_id:=livox_frame -p user_config_path:="${CONFIG:-$DIR/MID360s_relay_config.json}" \
  -p cmdline_input_bd_code:=livox0000000001 "$@"
