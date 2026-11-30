#!/bin/bash
# 自动配置CAN总线脚本
#
# 默认：接口已 UP 且参数正确时跳过 down/up，避免电机仍上电时主机 CAN 掉线
# 导致达妙等电机进入错误/bus-off，只能断电才能恢复。
#
# 用法:
#   ./setup_can_auto.sh           # 智能配置（推荐）
#   ./setup_can_auto.sh --force   # 强制 down/up 重配（电机建议先断电）

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
IP_BIN="$(command -v ip)"
if [ -n "${DAMIAO_CONFIG_DIR:-}" ]; then
    CONFIG_FILE="${DAMIAO_CONFIG_DIR}/telearm_params.yaml"
elif [ -f "$SCRIPT_DIR/../config/telearm_params.yaml" ]; then
    # 源码目录：<package>/scripts/../config
    CONFIG_FILE="$SCRIPT_DIR/../config/telearm_params.yaml"
else
    # 安装目录：<prefix>/lib/<package>/../../share/<package>/config
    CONFIG_FILE="$SCRIPT_DIR/../../share/tele_arm_driver/config/telearm_params.yaml"
fi
FORCE_RESET=0

for arg in "$@"; do
    case "$arg" in
        --force|-f) FORCE_RESET=1 ;;
        -h|--help)
            echo "Usage: $0 [--force]"
            echo "  --force  Force ip link down/up even if already configured"
            exit 0
            ;;
    esac
done

echo "============================================================"
echo "  CAN Bus Auto-Configuration"
echo "============================================================"

# 检查ip命令是否存在
if [ -z "$IP_BIN" ]; then
    echo "Error: 'ip' command not found in PATH"
    exit 1
fi

# 检查配置文件是否存在
if [ ! -f "$CONFIG_FILE" ]; then
    echo "Error: Configuration file not found: $CONFIG_FILE"
    exit 1
fi

# 从配置文件中提取启用的总线（只读 enabled_buses 段，遇到下一个顶级 key 停止）
echo "Reading configuration from: $CONFIG_FILE"
enabled_buses=$(awk '
    /^enabled_buses:/ { in_block=1; next }
    in_block && /^[^[:space:]]/ { exit }
    in_block && /^[[:space:]]+[a-zA-Z][a-zA-Z0-9_]+:[[:space:]]*true/ {
        gsub(/^[[:space:]]+/, ""); gsub(/:.*/, ""); print
    }
' "$CONFIG_FILE" | xargs)

if [ -z "$enabled_buses" ]; then
    echo "Warning: No enabled buses found in configuration (none set to true)"
fi

echo "Enabled buses: $enabled_buses"
if [ "$FORCE_RESET" -eq 1 ]; then
    echo "Mode: FORCE reset (will bring interfaces down)"
else
    echo "Mode: safe (skip down/up if already configured correctly)"
fi
echo ""

# 从配置文件中读取总线参数（awk 实现，正确处理空行和注释）
get_bus_value() {
    local bus_name="$1"
    local key="$2"
    awk -v bus="$bus_name" -v k="$key" '
        /^can_buses:/ { in_can=1; in_bus=0; next }
        in_can && /^[^[:space:]]/ { exit }
        in_can && /^[[:space:]]*$/ { next }
        in_can && /^  [a-zA-Z]/ {
            name=$0
            gsub(/^[[:space:]]+/, "", name)
            gsub(/:.*/, "", name)
            in_bus = (name == bus) ? 1 : 0
            next
        }
        in_can && in_bus {
            if ($0 ~ ("^    " k ":")) {
                val=$0
                gsub(/^[^:]*:[[:space:]]*/, "", val)
                gsub(/[[:space:]]*#.*$/, "", val)
                gsub(/^"/, "", val); gsub(/"$/, "", val)
                gsub(/^'"'"'/, "", val); gsub(/'"'"'$/, "", val)
                print val
                exit
            }
        }
    ' "$CONFIG_FILE"
}

# 选择执行前缀（root不需要sudo；非root使用sudo -n
if [ "$(id -u)" -eq 0 ]; then
    SUDO=""
else
    SUDO="sudo -n"
    if ! $SUDO $IP_BIN link show >/dev/null 2>&1; then
        echo "Error: sudo password is required (non-interactive mode)."
        echo "Please run with: sudo ros2 launch tele_arm_driver start_driver.launch.py"
        echo "Or configure NOPASSWD for $IP_BIN in sudoers."
        exit 1
    fi
fi

iface_exists() {
    $IP_BIN link show "$1" >/dev/null 2>&1
}

iface_is_up() {
    # 匹配 FLAGS 中的 UP（避免匹配 LOWER_UP 误判）
    $IP_BIN link show "$1" 2>/dev/null | grep -Eq '<[^>]*\bUP\b'
}

get_iface_details() {
    $IP_BIN -details link show "$1" 2>/dev/null
}

get_field_after() {
    # stdin: ip -details 输出; $1: key word; print next token
    local key="$1"
    awk -v k="$key" '{
        for (i = 1; i <= NF; i++) {
            if ($i == k) { print $(i + 1); exit }
        }
    }'
}

get_can_state() {
    # e.g. ERROR-ACTIVE / ERROR-WARNING / ERROR-PASSIVE / BUS-OFF / STOPPED
    get_iface_details "$1" | awk '/can state/ {
        for (i = 1; i <= NF; i++) if ($i == "state") { print $(i + 1); exit }
    }'
}

iface_config_matches() {
    local iface="$1"
    local want_fd="$2"
    local want_bitrate="$3"
    local want_dbitrate="$4"
    local want_restart_ms="$5"

    local details
    details=$(get_iface_details "$iface") || return 1

    local cur_bitrate cur_restart cur_dbitrate
    cur_bitrate=$(printf '%s\n' "$details" | get_field_after bitrate)
    cur_restart=$(printf '%s\n' "$details" | get_field_after restart-ms)

    # ip 输出里 bitrate 可能出现多次（仲裁/数据）；取第一个为仲裁域
    # dbitrate 单独字段
    cur_dbitrate=$(printf '%s\n' "$details" | awk '
        {
            for (i = 1; i <= NF; i++) {
                if ($i == "dbitrate") { print $(i + 1); exit }
            }
        }')

    [ -n "$cur_bitrate" ] || return 1
    [ "$cur_bitrate" = "$want_bitrate" ] || return 1
    [ -n "$cur_restart" ] && [ "$cur_restart" != "$want_restart_ms" ] && return 1

    if [ "$want_fd" = "true" ]; then
        # FD 开启时通常有 dbitrate，或细节里带 <FD>
        if [ -n "$cur_dbitrate" ]; then
            [ "$cur_dbitrate" = "$want_dbitrate" ] || return 1
        else
            printf '%s\n' "$details" | grep -Eq '<[^>]*\bFD\b' || return 1
        fi
    else
        # Classic：不应有 dbitrate
        [ -z "$cur_dbitrate" ] || return 1
    fi

    return 0
}

ensure_txqueuelen() {
    local iface="$1"
    local qlen="$2"
    local cur
    cur=$(cat "/sys/class/net/$iface/tx_queue_len" 2>/dev/null || echo "")
    if [ -n "$cur" ] && [ "$cur" = "$qlen" ]; then
        return 0
    fi
    $SUDO $IP_BIN link set "$iface" txqueuelen "$qlen" 2>/dev/null || true
}

# 配置每条CAN总线
success_count=0
total_count=0
skipped_count=0

for bus in $enabled_buses; do
    ((total_count++))
    interface=$(get_bus_value "$bus" "interface")
    if [ -z "$interface" ]; then
        echo "Error: No interface configured for bus '$bus'"
        continue
    fi

    enable_fd=$(get_bus_value "$bus" "enable_fd")
    bitrate=1000000
    dbitrate=5000000
    restart_ms=1000
    txqueuelen=200

    echo "Configuring bus '$bus' on interface '$interface' (enable_fd=${enable_fd:-false})..."

    if ! iface_exists "$interface"; then
        echo "  ✗ Interface $interface not found"
        echo ""
        continue
    fi

    can_state=$(get_can_state "$interface")
    need_reset=0

    if [ "$FORCE_RESET" -eq 1 ]; then
        need_reset=1
        echo "  → Force reset requested"
    elif ! iface_is_up "$interface"; then
        need_reset=1
        echo "  → Interface is DOWN, will configure and bring up"
    elif [ "$can_state" = "BUS-OFF" ]; then
        # 仅主机控制器 bus-off 时短暂复位；电机侧若已锁死仍可能需断电
        need_reset=1
        echo "  → Host CAN state is BUS-OFF, will reset interface"
    elif iface_config_matches "$interface" "${enable_fd:-false}" "$bitrate" "$dbitrate" "$restart_ms"; then
        ensure_txqueuelen "$interface" "$txqueuelen"
        echo "  ✓ $interface already UP with matching config (state=${can_state:-unknown}, skip down/up)"
        ((success_count++))
        ((skipped_count++))
        echo ""
        continue
    else
        need_reset=1
        echo "  → Config mismatch or unknown, will reconfigure (down/up)"
    fi

    if [ "$need_reset" -eq 1 ]; then
        # 电机会因主机 CAN 掉线进入错误态；非 force 场景仅在必须时执行
        $SUDO $IP_BIN link set "$interface" down 2>/dev/null
        # 给控制器一点时间离开 bus-off
        sleep 0.05
    fi

    # 根据 enable_fd 选择配置命令
    if [ "$enable_fd" = "true" ]; then
        ip_cmd="$SUDO $IP_BIN link set $interface type can bitrate $bitrate dbitrate $dbitrate fd on restart-ms $restart_ms"
    else
        ip_cmd="$SUDO $IP_BIN link set $interface type can bitrate $bitrate restart-ms $restart_ms"
    fi

    if $ip_cmd; then
        if $SUDO $IP_BIN link set "$interface" up; then
            ensure_txqueuelen "$interface" "$txqueuelen"
            if [ "$enable_fd" = "true" ]; then
                echo "  ✓ $interface ready (CAN FD: bitrate=${bitrate} dbitrate=${dbitrate} restart-ms=${restart_ms} txqueuelen=${txqueuelen})"
            else
                echo "  ✓ $interface ready (Classic CAN: bitrate=${bitrate} restart-ms=${restart_ms} txqueuelen=${txqueuelen})"
            fi
            ((success_count++))
        else
            echo "  ✗ Failed to bring up $interface"
        fi
    else
        echo "  ✗ Failed to configure $interface"
    fi
    echo ""
done

echo "============================================================"
echo "  CAN bus setup complete: $success_count/$total_count successful (skipped reset: $skipped_count)"
echo "============================================================"

if [ $success_count -lt $total_count ]; then
    echo "Warning: Some CAN interfaces failed to initialize"
    exit 1
fi

exit 0
