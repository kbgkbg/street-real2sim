#!/bin/bash
# 중계용 가상 인터페이스 livox0 (dummy) 켜기/끄기.
# 라이다 IP와 호스트(아이패드) IP를 이 PC에 올려서, 중계 데몬이 라이다 행세를 하게 한다.
# 켜져 있는 동안은 직결한 실제 라이다(192.168.1.142)와 통신할 수 없으니, 직결로 쓸 땐 down 할 것.
LIDAR_IP=${LIDAR_IP:-192.168.1.142}
HOST_IP=${HOST_IP:-192.168.1.50}
CON=livox-relay

case "$1" in
  up)
    if ! nmcli -t -f NAME con show | grep -qx "$CON"; then
      nmcli con add type dummy ifname livox0 con-name "$CON" autoconnect no \
        ipv4.method manual ipv4.addresses "$LIDAR_IP/32,$HOST_IP/32" ipv4.never-default yes \
        ipv6.method disabled
    fi
    nmcli con up "$CON"
    ;;
  down)
    nmcli con down "$CON"
    ;;
  *)
    echo "usage: $0 up|down"; exit 1;;
esac
ip -4 -br addr show livox0 2>/dev/null
