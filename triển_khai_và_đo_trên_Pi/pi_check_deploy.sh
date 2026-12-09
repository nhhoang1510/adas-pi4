#!/bin/bash
# ==============================================================================
# pi_check_deploy.sh - Kiem tra (va neu muon thi nap) ban ADAS moi len Pi qua Wi-Fi
# 'pi4', sau do TU NOI LAI Wi-Fi cu. Laptop chi co 1 Wi-Fi: trong luc o mang pi4
# laptop mat Internet, nen moi buoc phai chay tron trong 1 lan.
#
#   ./pi_check_deploy.sh            chi kiem tra Pi dang chay ban nao (khong ghi gi len Pi)
#   ./pi_check_deploy.sh --deploy   kiem tra, neu la ban cu thi chay deploy_to_pi.sh
#   ./pi_check_deploy.sh --force    luon nap ban hien tai len Pi (deploy_to_pi.sh)
# Ket qua ghi vao pi_check_deploy.log (doc lai sau khi Wi-Fi da noi lai).
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_check_deploy.log"
DEPLOY=0; [ "$1" = "--deploy" ] && DEPLOY=1
FORCE=0; [ "$1" = "--force" ] && DEPLOY=1 && FORCE=1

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

T=$(curl -s -m 5 http://$PI_IP:8080/api/telemetry)
if [ -z "$T" ]; then
    echo "!! Khong doc duoc http://$PI_IP:8080/api/telemetry (app tren Pi chua chay?)"
    NEW=0
elif echo "$T" | grep -q '"roadShape"'; then
    echo "== Pi DANG CHAY BAN MOI (co roadShape/cvOnly)"; NEW=1
else
    echo "== Pi dang chay BAN CU (khong co roadShape)"; NEW=0
fi
echo "$T" | python3 -c "import json,sys; d=json.load(sys.stdin); print('   lane:', d.get('lane'), '| laneSrc:', d.get('laneSrc'), '| cvOnly:', d.get('cvOnly'), '| calib:', d.get('calibCfg'))" 2>/dev/null

if [ $DEPLOY = 1 ] && { [ $NEW = 0 ] || [ $FORCE = 1 ]; }; then
    echo "== Nap ban moi len Pi (deploy_to_pi.sh)..."
    bash "$DIR/deploy_to_pi.sh" $PI_IP
    sleep 8
    curl -s -m 5 http://$PI_IP:8080/api/telemetry | grep -q '"roadShape"' && echo "== Da xac nhan: Pi chay ban moi" || echo "!! Sau deploy van chua thay ban moi"
fi
