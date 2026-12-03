#!/usr/bin/env bash
# 用法：sudo ./install_can_sudoers.sh [用户名]
# 部署 CAN 配置脚本，并允许指定用户免密执行。

set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source_file="$script_dir/setup_can_auto.sh"
target_file=/usr/local/sbin/setup_can_auto.sh
sudoers_file=/etc/sudoers.d/tele_arm_can
target_user="${1:-${SUDO_USER:-}}"

if (( EUID != 0 )); then
    echo "请使用 sudo 运行此脚本。" >&2
    exit 1
fi

if [[ -z "$target_user" || "$target_user" == root ]] ||
   ! getent passwd "$target_user" >/dev/null; then
    echo "请指定有效的普通用户：sudo $0 <用户名>" >&2
    exit 1
fi

if [[ ! -f "$source_file" ]]; then
    echo "找不到 CAN 配置脚本：$source_file" >&2
    exit 1
fi

tmp_file="$(mktemp)"
trap 'rm -f "$tmp_file"' EXIT
printf '%s ALL=(root) NOPASSWD:SETENV: %s\n' "$target_user" "$target_file" > "$tmp_file"
/usr/sbin/visudo -cf "$tmp_file"

install -o root -g root -m 755 "$source_file" "$target_file"
install -o root -g root -m 440 "$tmp_file" "$sudoers_file"
/usr/sbin/visudo -c

echo "已授权 $target_user 免密运行 $target_file"
