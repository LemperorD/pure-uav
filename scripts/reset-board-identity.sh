#!/usr/bin/env bash
set -euo pipefail

# 在新开发板上以 root 运行：sudo ./reset_board_identity.sh
[[ $EUID -eq 0 ]] || { echo "请以 root 运行（sudo $0）" >&2; exit 1; }

HOSTNAME=$(cat /etc/hostname 2>/dev/null || hostname)
echo "当前 hostname（保持不变）: $HOSTNAME"

# 1. machine-id：清空，首次启动时由 systemd 重新生成
rm -f /etc/machine-id /var/lib/dbus/machine-id
: > /etc/machine-id

# 2. SSH 主机密钥：删掉克隆过来的密钥并重新生成
if command -v ssh-keygen >/dev/null 2>&1; then
  rm -f /etc/ssh/ssh_host_*_key /etc/ssh/ssh_host_*_key.pub
  ssh-keygen -A
  echo "SSH 主机密钥已重新生成"
else
  echo "警告：未找到 ssh-keygen，跳过 SSH 主机密钥重置" >&2
fi

# 3. /etc/hosts：按当前 hostname 重建本机映射，不改 /etc/hostname
if [[ -f /etc/hosts ]]; then
  awk -v h="$HOSTNAME" '
    {
      for (i = 1; i <= NF; i++) {
        if ($i == h) next
      }
      print
    }
  ' /etc/hosts > /etc/hosts.new
  mv /etc/hosts.new /etc/hosts
fi
{
  echo "127.0.0.1 localhost $HOSTNAME"
  echo "::1 localhost ip6-localhost ip6-loopback $HOSTNAME"
} >> /etc/hosts

# 4. 网卡持久化规则 / MAC 绑定
rm -f /etc/udev/rules.d/70-persistent-net.rules \
      /etc/udev/rules.d/75-persistent-net-generator.rules
if [[ -d /etc/systemd/network ]]; then
  while IFS= read -r f; do
    echo "删除 MAC 绑定配置: $f"
    rm -f "$f"
  done < <(grep -rl -i 'MACAddress' /etc/systemd/network --include='*.link' 2>/dev/null || true)
fi

echo
echo "重置完成，请重启。"
