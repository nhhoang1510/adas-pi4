#!/bin/bash
# ==============================================================================
# pi_fix_videocalib.sh - Nap calib/video_default.json moi len Pi (backup ban cu thanh .bak),
# mo lai video dang test de hieu chuan lai, kiem tra telemetry, roi TU NOI LAI Wi-Fi cu.
# Ket qua: pi_fix_videocalib.log
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$DIR/sources/meta-adas/recipes-apps/adas-app/files/adas-app/calib/video_default.json"
LOG="$DIR/pi_fix_videocalib.log"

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

SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
echo "== Nap video_default.json moi (ban cu -> video_default.json.bak)..."
ssh $SSH_OPTS root@$PI_IP "cp -n /opt/adas/calib/video_default.json /opt/adas/calib/video_default.json.bak; rm -f /tmp/uploaded_test.mp4.calib.json" || { echo "!! SSH that bai"; exit 1; }
scp $SSH_OPTS "$SRC" root@$PI_IP:/opt/adas/calib/video_default.json || { echo "!! scp that bai"; exit 1; }
ssh $SSH_OPTS root@$PI_IP "cat /opt/adas/calib/video_default.json"

echo "== Mo lai video test de hieu chuan lai..."
curl -s -m 10 -X POST --data 'source=video:/tmp/uploaded_test.mp4' http://$PI_IP:8080/api/source; echo
for s in 10 20 30 45; do
    sleep $(( s == 10 ? 10 : (s == 45 ? 15 : 10) ))
    curl -s -m 3 http://$PI_IP:8080/api/telemetry | python3 -c "import json,sys; d=json.load(sys.stdin); print('   t+%ss: lane=%s src=%s calib=%s hz=%s' % ($s, d.get('lane'), d.get('laneSrc'), d.get('calib',{}).get('text'), d.get('calibCfg',{}).get('horizon')))" 2>/dev/null || echo "   t+${s}s: khong doc duoc telemetry"
done
curl -s -m 5 http://$PI_IP:8080/api/frame.jpg -o "$DIR/pi_diag/frame_after.jpg"
