#!/usr/bin/env bash
# Sync haima_w10 sources + configs to the Jetson domain controller (ARM).
# Only sources are synced; build/ is never copied across architectures.
set -euo pipefail

REMOTE_HOST="${1:-192.168.8.21}"
REMOTE_USER="${2:-nvidia}"
X86_UC="/home/wan/autonomous/communication/s120/communication_utilities"
X86_AC="/home/wan/autonomous/autonomous_config"

SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null)
if [[ -t 0 ]]; then
    sshpass -p nvidia ssh "${SSH_OPTS[@]}" "$REMOTE_USER@$REMOTE_HOST" "true"
    RSYNC_RSH="sshpass -p nvidia ssh ${SSH_OPTS[*]}"
else
    RSYNC_RSH="sshpass -p nvidia ssh ${SSH_OPTS[*]}"
fi

run_rsync() {
    rsync -av --exclude build --exclude install --exclude log \
        -e "$RSYNC_RSH" "$@"
}

echo "=== 0/5 安全关闭: 同步前先把 auto_enable/ecu_send 关死（配置 + 运行时）==="
sshpass -p nvidia ssh "${SSH_OPTS[@]}" "$REMOTE_USER@$REMOTE_HOST" "
    CFG=~/autonomous/autonomous_config/configs/haima_w10/normal/communication_config.yaml
    if [ -f \$CFG ] && [ ! -f \$CFG.bak_before_sync ]; then
        cp \$CFG \$CFG.bak_before_sync
    fi
    if [ -f \$CFG ]; then
        sed -i 's|^ecu_send_on_default:.*|ecu_send_on_default: false|' \$CFG
        sed -i 's|^auto_enable_default:.*|auto_enable_default: false|' \$CFG
    fi
    source /opt/ros/humble/setup.bash
    if [ -x ~/communication/s120/communication_utilities/build/communication_command ]; then
        cd ~/communication/s120/communication_utilities/build
        ./communication_command auto_enable false expert ecu_send_on false || true
    else
        echo 'communication_command 未编译，跳过运行时关闭；如进程在跑请先手动确认'
    fi
"

echo "=== 1/4 communication_utilities (sources only) ==="
run_rsync "$X86_UC/" "$REMOTE_USER@$REMOTE_HOST:~/communication/s120/communication_utilities/"

echo "=== 2/4 platform/haima_w10 (already inside, verify) ==="
run_rsync "$X86_UC/platform/haima_w10/" \
    "$REMOTE_USER@$REMOTE_HOST:~/communication/s120/communication_utilities/platform/haima_w10/"

echo "=== 3/4 autonomous_config: haima_w10 configs + commander ==="
# control_config.yaml 是域控侧现场标定的，不同步覆盖（本机旧版除外会导致现场参数被冲掉）
run_rsync --exclude control_config.yaml "$X86_AC/configs/haima_w10/" "$REMOTE_USER@$REMOTE_HOST:~/autonomous/autonomous_config/configs/haima_w10/"
run_rsync "$X86_AC/commanders/haima_w10/" "$REMOTE_USER@$REMOTE_HOST:~/autonomous/autonomous_config/commanders/haima_w10/"

echo "=== 3b/4 remote-only fixes (x86 vcan0/宽松限速, Jetson can0/实车限速1km/h) ==="
sshpass -p nvidia ssh "${SSH_OPTS[@]}" "$REMOTE_USER@$REMOTE_HOST" "
    CFG=~/autonomous/autonomous_config/configs/haima_w10/normal/communication_config.yaml
    sed -i 's|^can_name:.*|can_name: can0|' \$CFG
    sed -i 's|^max_v:.*|max_v: 0.278|' \$CFG
    # rsync 会用本地配置覆盖远端，这里再兜底一次，保证同步后仍是安全态
    sed -i 's|^ecu_send_on_default:.*|ecu_send_on_default: false|' \$CFG
    sed -i 's|^auto_enable_default:.*|auto_enable_default: false|' \$CFG
    grep -E '^(can_name|max_v|ecu_send_on_default|auto_enable_default)' \$CFG
"

echo "=== 4/4 commander.yaml (backup remote first) ==="
sshpass -p nvidia ssh "${SSH_OPTS[@]}" "$REMOTE_USER@$REMOTE_HOST" "
    if [ -f ~/autonomous/autonomous_config/commander.yaml ] && [ ! -f ~/autonomous/autonomous_config/commander.yaml.bak_haima ]; then
        cp ~/autonomous/autonomous_config/commander.yaml ~/autonomous/autonomous_config/commander.yaml.bak_haima
    fi
    sed -i 's|^real_commander:.*|real_commander: \"commanders/haima_w10/control.yaml\"|' ~/autonomous/autonomous_config/commander.yaml
    grep '^real_commander' ~/autonomous/autonomous_config/commander.yaml
"

echo "=== 5/5 bridge sources + DBC matrix (no build dirs) ==="
run_rsync --exclude build --exclude install --exclude log \
    /home/wan/autonomous/communication/autoware_vehicle_bridge/ \
    "$REMOTE_USER@$REMOTE_HOST:~/communication/autoware_vehicle_bridge/"
run_rsync /home/wan/autonomous/communication/海马线控底盘对外释放矩阵/ \
    "$REMOTE_USER@$REMOTE_HOST:~/communication/线控底盘对外释放矩阵/"

echo "=== sync done：使能保持关闭（安全态，车不会动）==="
echo "同步后如需恢复运行态（确认车处于安全状态后再执行）:"
echo "  $(dirname "$0")/haima_set_enable.sh on"
