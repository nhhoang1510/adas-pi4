#!/bin/bash
# ==============================================================================
# pi_obd_pair.sh - Ghep doi bo ELM327 Bluetooth voi Pi (lam MOT lan), qua Wi-Fi 'pi4'.
#   ./pi_obd_pair.sh                 tu tim thiet bi ten OBD / ELM / V-LINK / Vgate / OBDII
#   ./pi_obd_pair.sh AA:BB:CC:DD:EE:FF [PIN]     chi dinh MAC (PIN mac dinh 1234, thu ca 0000, 6789)
# Truoc khi chay: cam ELM327 vao cong OBD cua xe (den sang), Pi o gan xe.
# Ket qua: MAC ghi vao /var/lib/adas/obd_bt tren Pi; app tu ket noi (khong can khoi dong lai).
# Log: pi_obd_pair.log
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_obd_pair.log"
MAC="$1"; PINS="${2:-1234 0000 6789}"

exec > >(tee "$LOG") 2>&1
restore() {
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON' (Pi da bat chua?)"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"

ssh $SSH_OPTS root@$PI_IP "MAC='$MAC' PINS='$PINS' sh -s" <<'REMOTE'
set -u
command -v bluetoothctl >/dev/null || { echo "!! Image chua co bluez5 (bluetoothctl) - can build + flash image moi"; exit 1; }
rfkill unblock bluetooth 2>/dev/null
for i in 1 2 3 4 5; do bluetoothctl list | grep -q Controller && break; sleep 1; done
bluetoothctl list | grep -q Controller || { echo "!! Khong thay Bluetooth tren Pi (hci0). Kiem tra: dmesg | grep -i blue"; exit 1; }
bluetoothctl power on >/dev/null

if [ -z "$MAC" ]; then
    echo "== Quet thiet bi Bluetooth 20 s..."
    { echo "scan on"; sleep 20; echo "scan off"; sleep 1; echo "devices"; sleep 1; echo quit; } | bluetoothctl > /tmp/bt_scan.txt 2>&1
    grep -a "^Device " /tmp/bt_scan.txt | sort -u
    MAC=$(grep -a "^Device " /tmp/bt_scan.txt | grep -aiE "OBD|ELM|V-LINK|VLINK|VGATE|OBDII|CBT" | head -1 | awk '{print $2}')
    [ -n "$MAC" ] || { echo "!! Khong thay thiet bi giong ELM327. Chay lai voi MAC: ./pi_obd_pair.sh AA:BB:..."; exit 1; }
fi
echo "== ELM327: $MAC"

if bluetoothctl info "$MAC" 2>/dev/null | grep -q "Paired: yes"; then
    echo "== Da ghep doi tu truoc"
else
    for PIN in $PINS; do
        echo "== Ghep doi voi PIN $PIN..."
        { echo "agent KeyboardOnly"; echo "default-agent"; echo "scan on"; sleep 8; echo "scan off";
          echo "pair $MAC"; sleep 4; echo "$PIN"; sleep 8; echo quit; } | bluetoothctl > /tmp/bt_pair.txt 2>&1
        bluetoothctl info "$MAC" 2>/dev/null | grep -q "Paired: yes" && break
        grep -aE "Failed|Error|failed" /tmp/bt_pair.txt | tail -2
    done
fi
bluetoothctl info "$MAC" 2>/dev/null | grep -q "Paired: yes" || { echo "!! Ghep doi that bai. Xem /tmp/bt_pair.txt tren Pi"; exit 1; }
bluetoothctl trust "$MAC" >/dev/null
mkdir -p /var/lib/adas && echo "$MAC" > /var/lib/adas/obd_bt && sync
echo "== Da ghi /var/lib/adas/obd_bt. Doi app ket noi (toi da ~10 s)..."
sleep 12
wget -q -O - http://127.0.0.1:8080/api/telemetry 2>/dev/null | grep -o '"obd":{[^}]*}' || echo "(chua doc duoc telemetry - mo dashboard de xem)"
REMOTE
