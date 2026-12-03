#!/usr/bin/env bash
# 用法：sudo ./install_supervisor.sh [--autostart] [用户名]
# 安装 Supervisor，并按当前用户与实际工作区路径生成部署 tele_arm_driver 的 conf。
set -euo pipefail

(( EUID == 0 )) || { echo "请使用 sudo 运行此脚本。" >&2; exit 1; }

# 解析参数
AUTOSTART=false
TARGET_USER="${SUDO_USER:-}"
for arg in "$@"; do
    case "$arg" in
        --autostart) AUTOSTART=true ;;
        --no-autostart) AUTOSTART=false ;;
        -h|--help) echo "用法：sudo $0 [--autostart] [用户名]"; exit 0 ;;
        *) TARGET_USER="$arg" ;;
    esac
done

# 与 start_driver.sh 同源推导路径，任何位置 clone 均可用
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace_dir="$(cd -- "$script_dir/../../.." && pwd)"
start_script="$script_dir/start_driver.sh"
conf_template="$script_dir/../config/supervisor/tele_arm_driver.conf"

# 确定运行用户：参数 > sudo 登录用户 > logname
[[ "$TARGET_USER" == root ]] && TARGET_USER=""
TARGET_USER="${TARGET_USER:-$(logname 2>/dev/null || true)}"
getent passwd "$TARGET_USER" >/dev/null 2>&1 || { echo "无法确定运行用户，请指定：sudo $0 <用户名>" >&2; exit 1; }
run_home="$(getent passwd "$TARGET_USER" | cut -d: -f6)"

# 前置校验
[[ -x "$start_script" ]] || { echo "找不到启动脚本：$start_script" >&2; exit 1; }
[[ -f "$conf_template" ]] || { echo "找不到配置模板：$conf_template" >&2; exit 1; }
[[ -f "$workspace_dir/install/setup.bash" ]] || echo "警告：请先 colcon build（缺少 install/setup.bash）" >&2

# 仅支持 Debian/Ubuntu + systemd
# shellcheck source=/dev/null
source /etc/os-release
case "${ID:-} ${ID_LIKE:-}" in *debian*|*ubuntu*) ;; *) echo "仅支持 Debian/Ubuntu 及衍生系统。" >&2; exit 1;; esac
command -v apt-get >/dev/null && command -v systemctl >/dev/null || { echo "需要 apt-get 和 systemd。" >&2; exit 1; }

# 安装 Supervisor
apt-get update && apt-get install -y supervisor

# 生成并部署配置
log_file=/var/log/tele_arm_driver.log
conf_target=/etc/supervisor/conf.d/tele_arm_driver.conf
esc() { printf '%s' "$1" | sed -e 's/[\\&|]/\\&/g'; }
tmp="$(mktemp)"; trap 'rm -f "$tmp"' EXIT
sed \
    -e "s|@SCRIPT@|$(esc "$start_script")|g" \
    -e "s|@WORKSPACE@|$(esc "$workspace_dir")|g" \
    -e "s|@RUN_USER@|$(esc "$TARGET_USER")|g" \
    -e "s|@RUN_HOME@|$(esc "$run_home")|g" \
    -e "s|@LOG_FILE@|$(esc "$log_file")|g" \
    -e "s|@AUTOSTART@|$(esc "$AUTOSTART")|g" \
    "$conf_template" > "$tmp"
install -o root -g root -m 644 "$tmp" "$conf_target"

# 启用并加载
systemctl enable --now supervisor
systemctl is-active --quiet supervisor || { echo "Supervisor 未正常运行。" >&2; exit 1; }
supervisorctl reread && supervisorctl update

echo "完成：用户=$TARGET_USER 工作区=$workspace_dir autostart=$AUTOSTART"
echo "状态：sudo supervisorctl status  手动启动：sudo supervisorctl start tele_arm_driver"
