#!/usr/bin/env bash
set -euo pipefail

LOGDIR="/root/.ros/log"
KEEP_DAYS=7

# 不存在就退出
[ -d "$LOGDIR" ] || exit 0

# 1) 删除 7 天前的“一级子目录”
find "$LOGDIR" -mindepth 1 -maxdepth 1 -type d -mtime +"$KEEP_DAYS" -print -exec rm -rf {} \;

# 2) 删除 7 天前散落在根目录的文件（*.log 等所有文件）
find "$LOGDIR" -maxdepth 1 -type f -mtime +"$KEEP_DAYS" -print -delete

# 3) 递归删除目录树中 7 天前的文件（保险：防止某些日志不在一级目录内）
find "$LOGDIR" -type f -mtime +"$KEEP_DAYS" -print -delete

# 4) 清理空目录
find "$LOGDIR" -type d -empty -delete

LOGDIR=/var/log/ros2_robot_logs

# 不存在就退出
[ -d "$LOGDIR" ] || exit 0

# 1) 删除 7 天前的“一级子目录”
find "$LOGDIR" -mindepth 1 -maxdepth 1 -type d -mtime +"$KEEP_DAYS" -print -exec rm -rf {} \;

# 2) 删除 7 天前散落在根目录的文件（*.log 等所有文件）
find "$LOGDIR" -maxdepth 1 -type f -mtime +"$KEEP_DAYS" -print -delete

# 3) 递归删除目录树中 7 天前的文件（保险：防止某些日志不在一级目录内）
find "$LOGDIR" -type f -mtime +"$KEEP_DAYS" -print -delete

# 4) 清理空目录
find "$LOGDIR" -type d -empty -delete