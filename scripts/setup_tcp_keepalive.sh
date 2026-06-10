#!/bin/bash

# 配置 TCP Keepalive 参数以快速检测断开的连接
# 这些参数会影响所有 TCP 连接

echo "配置 TCP Keepalive 参数..."

# 开始发送 keepalive 探测前的空闲时间（秒）
# 默认: 7200 (2小时) -> 改为 60 (1分钟)
sudo sysctl -w net.ipv4.tcp_keepalive_time=60

# keepalive 探测包的发送间隔（秒）
# 默认: 75 -> 改为 10
sudo sysctl -w net.ipv4.tcp_keepalive_intvl=10

# 发送多少个 keepalive 探测包后认为连接断开
# 默认: 9 -> 改为 3
sudo sysctl -w net.ipv4.tcp_keepalive_probes=3

echo "TCP Keepalive 配置完成:"
echo "  - 空闲 60 秒后开始探测"
echo "  - 每 10 秒发送一次探测包"
echo "  - 3 次探测失败后断开连接"
echo "  - 总超时时间: 60 + (10 * 3) = 90 秒"

# 持久化配置（重启后生效）
if ! grep -q "tcp_keepalive_time" /etc/sysctl.conf; then
    echo "" | sudo tee -a /etc/sysctl.conf
    echo "# TCP Keepalive 配置 - 用于快速检测断开的 RTSP 连接" | sudo tee -a /etc/sysctl.conf
    echo "net.ipv4.tcp_keepalive_time = 60" | sudo tee -a /etc/sysctl.conf
    echo "net.ipv4.tcp_keepalive_intvl = 10" | sudo tee -a /etc/sysctl.conf
    echo "net.ipv4.tcp_keepalive_probes = 3" | sudo tee -a /etc/sysctl.conf
    echo "配置已写入 /etc/sysctl.conf，重启后自动生效"
fi
