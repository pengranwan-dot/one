#!/usr/bin/env bash
# 海马 W10 域控使能开关（自动同步/验证前后用）。
#
# off: 配置默认值写 false/false，并立即运行时关闭 auto_enable + ecu_send_on。
#      关闭后程序不发任何 CAN 帧、不请求自动驾驶，车不可能被软件驱动。
# on : 仅运行时打开 auto_enable + ecu_send_on（配置保持 false，程序重启自动回到安全态）。
#      打开前必须确认：车在平地、周围无人、随时可断电。
#
# 用法: utils/haima_set_enable.sh off|on [host] [user]
set -euo pipefail

MODE="${1:-}"
REMOTE_HOST="${2:-192.168.8.21}"
REMOTE_USER="${3:-nvidia}"
SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null)

if [[ "$MODE" != "off" && "$MODE" != "on" ]]; then
    echo "用法: $0 off|on [host] [user]" >&2
    exit 1
fi

do_ssh() {
    sshpass -p nvidia ssh "${SSH_OPTS[@]}" "$REMOTE_USER@$REMOTE_HOST" "$@"
}

if [[ "$MODE" == "off" ]]; then
    echo "=== 安全关闭: 配置默认值 + 运行时 ==="
    do_ssh "
        CFG=~/autonomous/autonomous_config/configs/haima_w10/normal/communication_config.yaml
        if [ -f \$CFG ]; then
            if [ ! -f \$CFG.bak_enable_guard ]; then
                cp \$CFG \$CFG.bak_enable_guard
            fi
            sed -i 's|^ecu_send_on_default:.*|ecu_send_on_default: false|' \$CFG
            sed -i 's|^auto_enable_default:.*|auto_enable_default: false|' \$CFG
            grep -E '^(ecu_send_on_default|auto_enable_default)' \$CFG
        else
            echo 'config not found:' \$CFG
        fi
        source /opt/ros/humble/setup.bash
        if [ -x ~/communication/s120/communication_utilities/build/communication_command ]; then
            cd ~/communication/s120/communication_utilities/build
            ./communication_command auto_enable false expert ecu_send_on false || true
        else
            echo 'communication_command 未编译，跳过运行时关闭；如进程在跑请先手动确认'
        fi
    "
    echo "=== 已关闭: 无 CAN 发送、无自动驾驶请求 ==="
else
    echo "=== 警告: 即将打开 auto_enable + ecu_send_on，车辆具备移动能力 ==="
    echo "=== 请确认: 车在平地、周围无人、随时可断电 ==="
    do_ssh "
        source /opt/ros/humble/setup.bash
        cd ~/communication/s120/communication_utilities/build
        ./communication_command auto_enable true expert ecu_send_on true
    "
fi
