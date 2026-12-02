#!/usr/bin/env bash
# RK3588（ARM64 端侧）系统级实时性与 DDS 配置一键安装脚本。
# 用法：sudo ./setup_rk3588_system.sh [目标用户名，默认当前 sudo 调用者]
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "请使用 sudo 运行：sudo $0 [username]" >&2
  exit 1
fi

TARGET_USER="${1:-${SUDO_USER:-}}"
if [[ -z "${TARGET_USER}" || "${TARGET_USER}" == "root" ]]; then
  echo "请显式传入普通运行用户名，例如：sudo $0 cat" >&2
  exit 1
fi

TARGET_HOME="$(getent passwd "${TARGET_USER}" | cut -d: -f6)"
if [[ -z "${TARGET_HOME}" || ! -d "${TARGET_HOME}" ]]; then
  echo "未找到用户 ${TARGET_USER} 的主目录" >&2
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -d "${SCRIPT_DIR}/../config/system" ]]; then
  SYS_CFG_DIR="$(cd "${SCRIPT_DIR}/../config/system" && pwd)"
elif [[ -d "${SCRIPT_DIR}/../../share/tele_arm_driver/config/system" ]]; then
  SYS_CFG_DIR="$(cd "${SCRIPT_DIR}/../../share/tele_arm_driver/config/system" && pwd)"
else
  echo "未找到 config/system 配置模板目录" >&2
  exit 1
fi

echo "[1/4] 安装内核网络与 DDS 缓冲区参数 (/etc/sysctl.d/10-cyclone-max.conf)"
install -m 644 "${SYS_CFG_DIR}/10-cyclone-max.conf" /etc/sysctl.d/10-cyclone-max.conf
rm -f /etc/sysctl.d/90-cyclonedds-buffers.conf
sysctl --system >/dev/null || true

echo "[2/4] 安装用户态实时调度权限 (limits.d 与 systemd/user.conf.d，目标用户=${TARGET_USER})"
sed "s/^cat /${TARGET_USER} /" "${SYS_CFG_DIR}/99-tele-arm-rt.conf" > /tmp/99-tele-arm-rt.conf.rendered
install -m 644 /tmp/99-tele-arm-rt.conf.rendered /etc/security/limits.d/99-tele-arm-rt.conf
rm -f /tmp/99-tele-arm-rt.conf.rendered
install -d -m 755 /etc/systemd/user.conf.d
install -m 644 "${SYS_CFG_DIR}/99-tele-arm-rt-systemd.conf" /etc/systemd/user.conf.d/99-tele-arm-rt.conf

echo "[3/4] 安装 CycloneDDS 配置 (${TARGET_HOME}/.ros/cyclonedds.xml)"
install -d -m 755 -o "${TARGET_USER}" -g "${TARGET_USER}" "${TARGET_HOME}/.ros"
if [[ -f "${TARGET_HOME}/.ros/cyclonedds.xml" && ! -f "${TARGET_HOME}/.ros/cyclonedds.xml.bak" ]]; then
  cp -p "${TARGET_HOME}/.ros/cyclonedds.xml" "${TARGET_HOME}/.ros/cyclonedds.xml.bak"
fi
install -m 644 -o "${TARGET_USER}" -g "${TARGET_USER}" "${SYS_CFG_DIR}/cyclonedds.xml" "${TARGET_HOME}/.ros/cyclonedds.xml"

echo "[4/4] 检查 CPU 调频策略与生效值"
for gov in /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor; do
  [[ -f "${gov}" ]] && echo "  $(basename "$(dirname "$(dirname "${gov}")")"): $(cat "${gov}")"
done
sysctl net.core.rmem_max net.core.wmem_max net.ipv4.ipfrag_time net.ipv4.ipfrag_high_thresh

cat <<EOF

安装完成！请继续确认以下两项：
1. 确保 ${TARGET_HOME}/.bashrc 包含（注意 ROS_DOMAIN_ID 与 cyclonedds.xml 中的 Domain Id 一致）：
     export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
     export CYCLONEDDS_URI=file://\$HOME/.ros/cyclonedds.xml
     export ROS_DOMAIN_ID=1
2. 重新登录终端（或执行 su - ${TARGET_USER}）后运行 ulimit -r，确认输出为 80。
EOF
