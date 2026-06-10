#!/usr/bin/env bash
# 向 tcp_data_node 发送 JSON（默认端口 8888，见 sbus_tcp_process_params.yaml）
#
# 用法:
#   ./scripts/tcp_send_drive.sh                          # 发 reMeasurement=false
#   ./scripts/tcp_send_drive.sh go_back true             # 一键返航
#   ./scripts/tcp_send_drive.sh autoMode true
#   ./scripts/tcp_send_drive.sh raw '{"data":{"pause":true},"timestamp":1,"type":"drive"}'
#   HOST=192.168.1.10 PORT=8888 ./scripts/tcp_send_drive.sh go_back true
#
# 说明:
#   - 外层格式: {"timestamp":<ms>,"type":"drive","data":{...}}
#   - data 内字段须与 robot_control 一致（驼峰）: reMeasurement, go_back, autoMode, pause, Cleanarea 等
#   - 每条消息 data 里建议只放一个键（节点用 if-else 链，一次只处理一个字段）

set -e

HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-8888}"

timestamp_ms() {
  python3 -c 'import time; print(int(time.time() * 1000))'
}

send_json() {
  local payload="$1"
  echo "[tcp] -> ${HOST}:${PORT}"
  echo "[tcp]    ${payload}"
  if command -v nc >/dev/null 2>&1; then
    # -N: 发完后关闭写端，便于服务端返回响应后断开
    printf '%s' "${payload}" | nc -N -w 5 "${HOST}" "${PORT}" || true
  else
    # bash 内置 /dev/tcp
    exec 3<>"/dev/tcp/${HOST}/${PORT}"
    printf '%s' "${payload}" >&3
    timeout 3 cat <&3 || true
    exec 3<&-
    exec 3>&-
  fi
}

build_drive_json() {
  local key="$1"
  local value="$2"
  local ts
  ts="$(timestamp_ms)"
  python3 - <<PY
import json
key, val = "${key}", """${value}"""
# 解析 bool / int / float / string
if val.lower() in ("true", "false"):
    v = val.lower() == "true"
elif val.lstrip("-").isdigit():
    v = int(val)
else:
    try:
        v = float(val)
    except ValueError:
        v = val
print(json.dumps({
    "timestamp": ${ts},
    "type": "drive",
    "data": {key: v}
}, separators=(",", ":")))
PY
}

if [[ "${1:-}" == "raw" ]]; then
  send_json "${2:?raw 模式需要提供完整 JSON 字符串}"
  exit 0
fi

if [[ $# -eq 0 ]]; then
  # 默认: reMeasurement=false（对应你给的示例，字段名已改为服务端识别的 reMeasurement）
  PAYLOAD="$(build_drive_json reMeasurement false)"
elif [[ $# -eq 2 ]]; then
  PAYLOAD="$(build_drive_json "$1" "$2")"
else
  echo "用法: $0 [key value] | raw '<json>'" >&2
  exit 1
fi

send_json "${PAYLOAD}"
