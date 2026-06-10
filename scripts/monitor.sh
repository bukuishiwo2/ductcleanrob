#!/bin/bash

OUT_DIR="/data/ductcleanrob/log/sys"
mkdir -p "$OUT_DIR"
TIME=1

echo "开始收集USB外设运行状态，每${TIME}秒一次，保存在 $OUT_DIR"

ping_log_file="${OUT_DIR}/ping.log"
serial_log_file="${OUT_DIR}/serial.log"

echo "" > ${ping_log_file}
echo "" > ${serial_log_file}

log_serial() {
    local timestamp=$(date +"%Y%m%d_%H%M%S")
    local msg="$1"
    echo "${timestamp} ${msg}" >> "$serial_log_file"
}

log_ping() {
    local timestamp=$(date +"%Y%m%d_%H%M%S")
    local msg="$1"
    echo "${timestamp} ${msg}" >> "$ping_log_file"
}

while true; do
    TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
    log_serial "========== [$TIMESTAMP] USB 设备运行状态 =========="

    log_serial "--- 串口设备列表 (/dev/ttyUSB*) ---"
    ls -l /dev/ttyUSB* 2>/dev/null | while read line; do
        log_serial "$line"
    done

    log_serial "======================================="
    log_serial "--- CAN 状态检查 ---"
    ip -details link show can0 2>/dev/null | while read line; do
        log_serial "$line"
    done || log_serial "can0 不存在"

    log_serial "======================================="
    log_serial "--- USB 设备连接列表 ---"
    lsusb | while read line; do
        log_serial "$line"
    done

    log_serial "======================================="
    log_serial "--- 继电器或485测试: 回写回读串口（示例）---"
    for dev in /dev/ttyUSB*; do
        log_serial "测试 $dev"
        if timeout 1 bash -c "echo -n 'ping' > $dev"; then
            log_serial "写入成功"
        else
            log_serial "写入失败"
        fi
    done

    log_serial "======================================="
    log_serial "--- dmesg 最近连接设备日志 ---"
    dmesg | tail -n 30 | grep -iE "usb|tty|can" | while read line; do
        log_serial "$line"
    done

    
    for ip in 192.168.144.11 192.168.144.12 192.168.144.20; do
        ping -c 1 -W 1 "$ip" | while read line; do
            log_ping "$line"
        done
    done

    sleep ${TIME}
done
