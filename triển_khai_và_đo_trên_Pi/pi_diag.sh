#!/bin/bash
# ==============================================================================
# pi_diag.sh - Lay thong tin chan doan tu Pi qua Wi-Fi 'pi4' (CHI DOC, khong sua gi),
# roi TU NOI LAI Wi-Fi cu. Ket qua trong thu muc pi_diag/ va pi_diag.log
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$DIR/pi_diag"; mkdir -p "$OUT"
LOG="$DIR/pi_diag.log"

exec > >(tee "$LOG") 2>&1
restore() {
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
    nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' || echo "!! Chua noi lai duoc '$HOME_CON' - hay noi tay"
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON'"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

curl -s -m 5 http://$PI_IP:8080/api/telemetry -o "$OUT/telemetry.json"
curl -s -m 5 -D "$OUT/frame_headers.txt" http://$PI_IP:8080/api/frame.jpg -o "$OUT/frame.jpg"
curl -s -m 5 http://$PI_IP:8080/ -o "$OUT/index.html"
curl -s -m 5 http://$PI_IP:8080/api/debug -o "$OUT/debug.json"
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
ssh $SSH_OPTS root@$PI_IP "cat /etc/adas/adas.env; echo ---; systemctl status adas --no-pager | head -15; echo ---; journalctl -u adas -n 80 --no-pager" > "$OUT/pi_service.txt" 2>&1
ls -la "$OUT"
