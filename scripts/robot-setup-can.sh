#!/usr/bin/env bash
set -euo pipefail

# 可按需改：等待最多 10 秒
wait_dev() {
  local dev="$1"
  local t=0
  while ! /sbin/ip link show "$dev" >/dev/null 2>&1; do
    sleep 0.2
    t=$((t+1))
    if [ "$t" -ge 100 ]; then
      echo "[setup-can] $dev not found, skip."
      return 1
    fi
  done
  return 0
}

# 尝试加载常见模块（失败不致命）
/sbin/modprobe can 2>/dev/null || true
/sbin/modprobe can_raw 2>/dev/null || true
/sbin/modprobe gs_usb 2>/dev/null || true

cfg_can() {
  local dev="$1" bitrate="$2" qlen="$3"
  if wait_dev "$dev"; then
    /sbin/ip link set "$dev" down || true
    # /sbin/ip link set "$dev" type can bitrate "$bitrate" restart-ms 100
    /sbin/ip link set "$dev" type can bitrate "$bitrate"
    /sbin/ip link set "$dev" txqueuelen "$qlen"
    /sbin/ip link set "$dev" up
    echo "[setup-can] configured $dev bitrate=$bitrate qlen=$qlen"
  fi
}

cfg_can can0 500000 100
cfg_can can1 1000000 1000