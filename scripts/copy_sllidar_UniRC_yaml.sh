#!/usr/bin/env bash
set -euo pipefail

# 用法: sudo ./install_sllidar_netplan.sh [网口名]
# 例如：sudo ./install_sllidar_netplan.sh eno1
# 不填默认 eno1
IFACE="${1:-eno1}"

ORIG_USER="${SUDO_USER:-$(whoami)}"
HOME_DIR="$(eval echo "~${ORIG_USER}")"
BK_DIR="${HOME_DIR}/netplan_backups"
TS="$(date +%F-%H%M%S)"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_TMPL="${SCRIPT_DIR}/10-sllidar-UniRC.yaml"
DST="/etc/netplan/10-sllidar.yaml"
TMP="/tmp/10-sllidar.yaml.$$"

if [[ $EUID -ne 0 ]]; then
  echo "❌ 请用 sudo 运行：sudo $0 [IFACE]"
  exit 1
fi

# 1) 检查模板是否存在
if [[ ! -f "$SRC_TMPL" ]]; then
  echo "❌ 找不到模板文件: $SRC_TMPL"
  exit 1
fi

# 2) 读取 MAC（如果 IFACE 不存在给出提示）
if ! ip link show "$IFACE" &>/dev/null; then
  echo "❌ 找不到接口 $IFACE"
  echo -n "可用接口: "; ls -1 /sys/class/net | tr '\n' ' '; echo
  exit 1
fi
MAC="$(cat /sys/class/net/$IFACE/address)"

echo "接口: $IFACE"
echo "MAC  : $MAC"
echo "模板: $SRC_TMPL"
echo "目标: $DST"
echo "备份目录： $BK_DIR"

# 3) 用 MAC 替换模板中的占位符 __MAC__
#   - 保留缩进/格式，仅替换占位符
sed "s/__MAC__/${MAC}/g" "$SRC_TMPL" > "$TMP"

# 4) 备份旧文件、安装新文件并设权限（netplan 要求 600）
sudo -u "$ORIG_USER" mkdir -p "$BK_DIR"
if [[ -f "$DST" ]]; then
  BK_FILE="${BK_DIR}/10-sllidar.yaml.${TS}"
  cp -a "$DST" "$BK_FILE"
  chown "${ORIG_USER}:${ORIG_USER}""$BK_FILE"
  echo "✅ 已备份旧文件到: $BK_FILE"
fi

# 5) 安装新文件并设权限（netplan 要求 600）
cp -f "$TMP" "$DST"
chown root:root "$DST"
chmod 600 "$DST"
rm -f "$TMP"

# 6) 生成并应用（NetworkManager 环境下 apply 如果报错就重启 NM）
echo "应用 netplan 配置..."
sudo netplan generate
if ! sudo netplan apply; then
  echo "netplan apply 失败，尝试重启 NetworkManager..."
  sudo systemctl restart NetworkManager
fi

echo "✅ 完成。请检查："
echo "  ip addr show sllidar0"
echo "  nmcli dev show sllidar0 | egrep 'IP4.ADDRESS|GENERAL.STATE'"
