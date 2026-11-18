#!/bin/bash
# 라이다용 유선 포트(enp130s0)에 고정 IP 192.168.1.5/24 부여 (NetworkManager 프로필 생성)
IFACE=${1:-enp130s0}
nmcli con add type ethernet ifname "$IFACE" con-name livox ipv4.method manual \
  ipv4.addresses 192.168.1.5/24 ipv4.never-default yes ipv6.method disabled
nmcli con up livox
