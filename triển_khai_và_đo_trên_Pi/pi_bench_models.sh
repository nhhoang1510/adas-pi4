#!/bin/bash
# ==============================================================================
# pi_bench_models.sh - Do toc do cac model nhan dien xe tren Pi (ONNX Runtime CPU), roi
# TU NOI LAI Wi-Fi cu. Chi chep file vao /tmp/detbench tren Pi (mat khi reboot), dung tam
# service adas trong luc do (de khong tranh CPU) roi bat lai. Ket qua: pi_bench_models.log
#   ./pi_bench_models.sh <ortbench_arm64> <model.onnx>...
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_bench_models.log"
BENCH="$1"; shift

exec > >(tee "$LOG") 2>&1
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
restore() {
    ssh $SSH_OPTS root@$PI_IP "systemctl start adas" 2>/dev/null && echo "== Da bat lai service adas"
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
    nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' || echo "!! Chua noi lai duoc '$HOME_CON' - hay noi tay"
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON'"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

ssh $SSH_OPTS root@$PI_IP "mkdir -p /tmp/detbench && systemctl stop adas" || { echo "!! SSH that bai"; exit 1; }
scp $SSH_OPTS "$BENCH" "$@" root@$PI_IP:/tmp/detbench/ || { echo "!! scp that bai"; exit 1; }
B=$(basename "$BENCH")
ssh $SSH_OPTS root@$PI_IP "cat /sys/class/thermal/thermal_zone0/temp; cd /tmp/detbench && chmod +x $B && for m in $(for f in "$@"; do printf '%s ' "$(basename "$f")"; done); do for t in 2 4; do ./$B \$m \$t 30; done; done; cat /sys/class/thermal/thermal_zone0/temp; vcgencmd get_throttled 2>/dev/null"
