#!/bin/bash
# ==============================================================================
# pi_set_mode.sh - Doi che do ADAS tren Pi qua Wi-Fi 'pi4', roi TU NOI LAI Wi-Fi cu.
#   ./pi_set_mode.sh cv       computer vision co dien thuan (ADAS_CV_ONLY=1, khong deep learning)
#   ./pi_set_mode.sh ai       AI + CV cu (TwinLiteNet + NanoDet cung nhan 2+3)
#   ./pi_set_mode.sh hybrid   lan duong CV moi khung (nhan 1) + xe NanoDet 2 luong (nhan 2+3)
# Sua /etc/adas/adas.env tren Pi va khoi dong lai service adas. Ket qua: pi_set_mode.log
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_set_mode.log"
# hybrid = these variables; the other modes remove them (code defaults)
HYBRID_VARS="ADAS_LANE_HZ=0 ADAS_CLASSIC_LANES=1 ADAS_AI_CORES=2,3 ADAS_DET_THREADS=2 ADAS_EGO_CORES=3 ADAS_HOOD_CORES=1 ADAS_CV_THREADS=0"
case "$1" in
    cv) VAL=1; SET="" ;;
    ai) VAL=0; SET="" ;;
    hybrid) VAL=0; SET="$HYBRID_VARS" ;;
    *) echo "dung: $0 cv|ai|hybrid"; exit 2 ;;
esac

exec > >(tee "$LOG") 2>&1
restore() {
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
    nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' || echo "!! Chua noi lai duoc '$HOME_CON' - hay noi tay"
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON' (Pi da bat chua?)"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
echo "== Dat ADAS_CV_ONLY=$VAL trong /etc/adas/adas.env va khoi dong lai adas..."
ssh $SSH_OPTS root@$PI_IP "
    f=/etc/adas/adas.env
    if grep -q '^ADAS_CV_ONLY=' \$f; then sed -i 's/^ADAS_CV_ONLY=.*/ADAS_CV_ONLY=$VAL/' \$f
    else printf '\n# 1 = chi computer vision co dien (khong deep learning), 0 = AI + CV\nADAS_CV_ONLY=$VAL\n' >> \$f; fi
    for kv in $HYBRID_VARS; do sed -i \"/^\${kv%%=*}=/d\" \$f; done
    for kv in $SET; do echo \$kv >> \$f; done
    grep '^ADAS_' \$f
    systemctl restart adas
" || { echo "!! SSH toi Pi that bai"; exit 1; }

# cho app len va kiem tra qua telemetry
for i in $(seq 20); do
    T=$(curl -s -m 3 http://$PI_IP:8080/api/telemetry) && [ -n "$T" ] && break; sleep 2
done
echo "$T" | python3 -c "import json,sys; d=json.load(sys.stdin); print('== Pi: cvOnly =', d.get('cvOnly'), '| laneSrc =', d.get('laneSrc'), '| fps =', d.get('fps'), '| ai =', d.get('ai'))" 2>/dev/null \
    || echo "!! Chua doc duoc telemetry tu Pi"
