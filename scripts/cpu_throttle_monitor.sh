#!/bin/bash

LOG_FILE="/tmp/cpu_throttle_monitor.log"
DMESG_TMP="/tmp/dmesg_throttle_tmp.log"
touch "$LOG_FILE"
touch "$DMESG_TMP"

echo "开始监控 CPU 频率、温度和是否降频"
echo "日志保存在 $LOG_FILE，按 Ctrl+C 退出"
echo "------------------------------------------"

while true; do
    TIMESTAMP=$(date '+%Y-%m-%d %H:%M:%S')

    # 获取所有核心频率
    FREQS=$(awk -F: '/cpu MHz/ { printf("%.0f ", $2) }' /proc/cpuinfo)

    # 获取温度
    TEMP=$(sensors 2>/dev/null | grep -E 'Tctl|Tdie|Package|Core')

    # 获取 dmesg 中最新 throttle 日志
    NEW_DMESG=$(dmesg --ctime | grep -i -E 'throttle|thermal|cpu.*limit' | tail -n 10)
    DIFF=$(comm -13 <(sort "$DMESG_TMP") <(echo "$NEW_DMESG" | sort))
    echo "$NEW_DMESG" | sort > "$DMESG_TMP"

    # 写入日志
    {
        echo "[$TIMESTAMP]"
        echo "CPU Frequencies (MHz): $FREQS"
        echo "Temperature Sensors:"
        echo "$TEMP"
        echo -n "Throttling log (last 1s): "
        if [ -z "$DIFF" ]; then
            echo "无"
        else
            echo
            echo "$DIFF"
        fi
        echo "------------------------------------------"
    } | tee -a "$LOG_FILE"

    sleep 1
done

