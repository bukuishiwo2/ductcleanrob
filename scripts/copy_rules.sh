#!/bin/bash

TARGET_DIR="/etc/udev/rules.d"

# 检查是否有写权限
if [ ! -w "$TARGET_DIR" ]; then
  echo "需要root权限，sudo..."
  SUDO=sudo
else
  SUDO=""
fi

# 复制当前目录下所有.rules文件到目标目录
for f in *.rules; do
    if [ -f "$f" ]; then
        $SUDO cp "$f" "$TARGET_DIR/"
        echo "已复制: $f 到 $TARGET_DIR/"
    fi
done

echo ".rules文件已完成复制。"
