#!/bin/bash

LOGFILE="/tmp/temp.log"

while true; do
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] CPU Temperature:" >> "$LOGFILE"
    sensors>> "$LOGFILE"
    echo "-----------------------------------------------------------" >> "$LOGFILE"

    echo "" >> "$LOGFILE"  # 空行分隔便于阅读
    sleep 1
done
