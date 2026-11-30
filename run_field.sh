#!/bin/bash
# 원격 매핑 한 번에 실행: 중계 데몬 + Livox 드라이버(중계 설정) + FAST-LIO + 맵 서버 + 원본 rosbag 녹화.
# Ctrl+C 로 전부 끄고 livox0 도 내린다. 끄기 직전에 FAST-LIO 맵을 maps/field_<시각>.pcd 로 저장한다.
# 맵 뷰어의 '새 맵' 버튼: 지금 맵을 저장하고 FAST-LIO 와 rosbag 을 새로 시작한다 (field_<시각>_2, _3 ...).
# '이어 찍기' 버튼: 같은 방식으로 다시 시작하되, 맵 서버가 발산 직전까지의 맵을 남기고 새 구간을 그 맵에 맞춰 이어 붙인다.
#   구간 사이 변환은 logs/field_<시각>/segments.jsonl.
#
#   ./run_field.sh                 아이패드 앱에서 오는 실제 라이다로
#   FAKE=1 ./run_field.sh          녹화본(pcap)을 PC 안에서 재생해서 시험 (아이패드 불필요)
#   FAKE=1 FAKE_JITTER=0.2 ...     셀룰러처럼 최대 0.2초 지연 흔들림을 넣어서 시험
#   RVIZ=1 ./run_field.sh          RViz 도 띄움
#   NO_BAG=1 ./run_field.sh        rosbag 녹화 안 함
WS=$HOME/livox_ws
source $WS/env.sh
set -u   # ROS setup.bash 는 set -u 와 안 맞아서 source 뒤에 켠다
set -m   # 백그라운드 작업마다 자기 프로세스 그룹을 갖게 해서 그룹째로 끈다
STAMP=$(date +%Y%m%d_%H%M%S)
LOG=$WS/logs/field_$STAMP
BAG=$WS/bags/field_$STAMP
mkdir -p "$LOG" $WS/bags
PIDS=()
declare -A PID_OF
TAIL=
SEG=1; SEG_NAME=field_$STAMP
RESET_FILE=$LOG/new_map.request

start() {  # start <이름> <명령...>
  local name=$1; shift
  # stdin 은 /dev/null: 터미널에서 실행하면 ros2 bag record 가 키보드를 읽으려다 멈춘다 (SIGTTIN)
  "$@" < /dev/null >> "$LOG/$name.log" 2>&1 &
  PIDS+=($!); PID_OF[$name]=$!
  echo "  $name (pid $!) -> $LOG/$name.log"
}

stop_group() {  # stop_group <pid...>: INT -> TERM -> KILL. 백그라운드에서 띄우면 INT 가 무시될 수 있다
  local sig p alive
  for sig in INT TERM KILL; do
    for p in "$@"; do kill -$sig -- -$p 2>/dev/null; done
    for _ in $(seq 16); do
      alive=0; for p in "$@"; do kill -0 -- -$p 2>/dev/null && alive=1; done
      [ $alive = 0 ] && return; sleep 0.5
    done
  done
}

save_map() {  # FAST-LIO 는 종료 시그널을 받으면 맵을 못 남기고 죽어서, 끄기 전에 map_save 서비스로 저장한다
  [ "$SLAM" = glim ] && { echo "[field] GLIM 은 끌 때 logs/glim/$SEG_NAME 에 결과를 남긴다"; return; }
  pgrep -x fastlio_mapping > /dev/null || return
  echo "[field] 맵 저장 중 (map_save)..."
  rm -f $WS/maps/map.pcd
  timeout 60 ros2 service call /map_save std_srvs/srv/Trigger >> "$LOG/map_save.log" 2>&1
  if [ -s $WS/maps/map.pcd ]; then
    mv $WS/maps/map.pcd $WS/maps/$SEG_NAME.pcd && echo "[field] 맵: $WS/maps/$SEG_NAME.pcd"
  else
    echo "[field] 맵 저장 실패: $LOG/map_save.log"
  fi
}

SLAM=${SLAM:-glim}   # glim (기본, 2026-12-02 부터) 또는 fastlio
if [ "$SLAM" = glim ]; then
  ODOM_TOPIC=/glim_ros/odom_corrected; CLOUD_TOPIC=/glim_ros/aligned_points_corrected
else
  ODOM_TOPIC=/Odometry; CLOUD_TOPIC=/cloud_registered
fi

start_slam() {  # SLAM + rosbag (구간마다 새로)
  if [ "$SLAM" = glim ]; then
    # GLIM: 곧은 골목에서 FAST-LIO 가 미끄러지던 녹화도 두 바퀴가 cm 로 맞았다. 입력은 PointCloud2 라 중계 노드로 바꿔 준다
    start pc2relay python3 -u $WS/tools/livox_pc2_relay.py
    start fastlio ros2 run glim_ros glim_rosnode --ros-args -p config_path:=$WS/glim_config_live -p dump_path:=$WS/logs/glim/$SEG_NAME
  else
    start fastlio ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=$RVIZ_ARG
  fi
  BAG=$WS/bags/$SEG_NAME
  [ -z "${NO_BAG:-}" ] && start bag ros2 bag record -s mcap --storage-preset-profile zstd_fast -o "$BAG" /livox/lidar /livox/imu $ODOM_TOPIC
  return 0
}

new_map() {  # new_map <new|resume>
  local mode=$1
  if [ "$mode" = resume ]; then
    echo "[field] 이어 찍기 요청: FAST-LIO 다시 시작 후 기존 맵에서 위치 찾기"
  else
    echo "[field] 새 맵 요청: 지금 맵 저장 후 FAST-LIO 다시 시작"
  fi
  save_map
  local p=(${PID_OF[fastlio]}); [ -n "${PID_OF[bag]:-}" ] && p+=(${PID_OF[bag]})
  stop_group "${p[@]}"
  SEG=$((SEG + 1)); SEG_NAME=field_${STAMP}_$SEG
  curl -s -X POST "localhost:8080/clear?mode=$mode&segment=$SEG_NAME" > /dev/null
  echo "--- 구간 $SEG ($mode) ---" | tee -a "$LOG/fastlio.log" "$LOG/bag.log" > /dev/null
  start_slam
  echo "[field] 새 맵 시작 (구간 $SEG)"
}

cleanup() {
  trap - INT TERM EXIT
  echo; echo "[field] 종료 중..."
  [ -n "$TAIL" ] && kill $TAIL 2>/dev/null
  save_map
  local rev=(); for ((i=${#PIDS[@]}-1; i>=0; i--)); do rev+=(${PIDS[i]}); done
  stop_group "${rev[@]}"
  $WS/tools/relay_iface.sh down > /dev/null 2>&1
  echo "[field] 로그: $LOG"
  [ -z "${NO_BAG:-}" ] && echo "[field] rosbag: $WS/bags/field_${STAMP}*"
  return 0
}
trap cleanup INT TERM EXIT

echo "[field] livox0 올리는 중"
$WS/tools/relay_iface.sh up > "$LOG/iface.log" 2>&1 || { echo "livox0 실패: $LOG/iface.log"; exit 1; }

echo "[field] 시작"
start daemon python3 -u $WS/relay/relay_daemon.py
sleep 0.5
[ -n "${FAKE:-}" ] && start fake_ipad python3 -u $WS/relay/fake_ipad.py $WS/captures/startup_low.pcapng --dup-imu --jitter ${FAKE_JITTER:-0}
start driver $WS/relay/run_driver.sh
RVIZ_ARG=false; [ -n "${RVIZ:-}" ] && RVIZ_ARG=true
start map python3 -u $WS/viewer/map_server.py --reset-file "$RESET_FILE" --segment "$SEG_NAME" --odom-topic $ODOM_TOPIC --cloud-topic $CLOUD_TOPIC
start_slam

TS_IP=$(tailscale ip -4 2>/dev/null | head -1)
echo "[field] 맵 뷰어: http://${TS_IP:-localhost}:8080/   (아이패드 앱 맵 탭)"
echo "[field] 데몬 상태 (5초마다). Ctrl+C 로 종료"
tail -n +1 -F "$LOG/daemon.log" &
TAIL=$!
while kill -0 $TAIL 2>/dev/null; do   # 뷰어 '새 맵' 요청을 지켜본다
  if [ -f "$RESET_FILE" ]; then m=$(cat "$RESET_FILE"); rm -f "$RESET_FILE"; new_map "$m"; fi
  sleep 0.5
done
