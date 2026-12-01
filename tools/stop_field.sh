#!/bin/bash
# 돌고 있는 run_field.sh 를 모두 TERM 으로 끄고 (정리 과정 포함) 끝날 때까지 기다린다.
pids=$(ps -eo pid=,args= | awk '$2 ~ /bash$/ && $3 ~ /run_field\.sh$/ {print $1}')
[ -n "$pids" ] && kill -TERM $pids
for _ in $(seq 60); do
  ps -eo args= | awk '$2 ~ /run_field\.sh$/ || $1 ~ /fastlio_mapping$/' | grep -q . || exit 0
  sleep 1
done
echo "아직 남은 프로세스 있음" >&2; exit 1
