#!/bin/bash
# ==============================================================================
# pi_net.sh - chuyen laptop sang Wi-Fi cua Pi ("pi4", 192.168.4.1) va tra ve mang nha
#
#   ./pi_net.sh on               noi vao mang Pi (giu nguyen, khong tu tra ve)
#   ./pi_net.sh off              tra ve mang nha
#   ./pi_net.sh run <lenh...>    noi mang Pi, chay lenh, roi LUON tra ve mang nha
#                                (ca khi lenh loi hoac bi Ctrl+C)
#   ./pi_net.sh ssh '<lenh>'     = run ssh root@192.168.4.1 '<lenh>'
#
# Trong luc o mang Pi, moi mang Wi-Fi da luu bi tat tu-ket-noi (bat lai nhu cu khi xong): Pi phat
# Wi-Fi khong co Internet, va NetworkManager hay nhay sang mang khac giua chung (scp / ssh treo).
# ==============================================================================
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
PI_CON="${PI_CON:-pi4}"
PI_BSSID="${PI_BSSID:-XX:XX:XX:XX:XX:XX}"
PI="${PI_IP:-192.168.4.1}"
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR -o ServerAliveInterval=5 -o ServerAliveCountMax=3"

# saved Wi-Fi networks that autoconnect (other than the Pi's): switched off while on the Pi network,
# NetworkManager otherwise jumps to any of them mid-transfer (the Pi's hotspot has no Internet)
AUTO_FILE="${XDG_RUNTIME_DIR:-/tmp}/pi_net.autoconnect"
others_auto() {
    nmcli -t -f NAME,TYPE,AUTOCONNECT con show | grep ':802-11-wireless:yes$' | cut -d: -f1 | grep -vx "$PI_CON"
}
pi_up() {
    [ -s "$AUTO_FILE" ] || { others_auto; echo "$HOME_CON"; } | sort -u > "$AUTO_FILE"
    while read -r c; do nmcli con mod "$c" connection.autoconnect no 2>/dev/null; done < "$AUTO_FILE"
    local t0=$SECONDS
    for k in 1 2 3 4 5 6; do
        # dang o mang Pi roi: khong noi lai
        ping -c1 -W1 "$PI" >/dev/null 2>&1 && { echo "[pi_net] da o mang Pi ($((SECONDS - t0)) s)"; return 0; }
        if nmcli --wait 15 con up "$PI_CON" ap "$PI_BSSID" >/dev/null 2>&1; then
            for i in $(seq 10); do
                ping -c1 -W1 "$PI" >/dev/null 2>&1 && { echo "[pi_net] da noi mang Pi ($((SECONDS - t0)) s)"; return 0; }
            done
        fi
        # Pi chua phat song (dang khoi dong) hoac danh sach Wi-Fi cu: quet lai roi thu tiep
        echo "[pi_net] chua thay Pi, thu lai ($k/6)..."
        nmcli dev wifi rescan >/dev/null 2>&1; sleep 3
    done
    echo "[pi_net] !! khong noi duoc Pi (Pi da bat chua?)"
    return 1
}

pi_down() {
    if [ -s "$AUTO_FILE" ]; then
        while read -r c; do nmcli con mod "$c" connection.autoconnect yes 2>/dev/null; done < "$AUTO_FILE"
        rm -f "$AUTO_FILE"
    else
        nmcli con mod "$HOME_CON" connection.autoconnect yes 2>/dev/null
    fi
    for i in 1 2 3; do nmcli --wait 20 con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 2; done
    # home network out of range: try the other saved Wi-Fi networks, never the Pi's own
    if ! nmcli -t -f NAME con show --active | grep -qx "$HOME_CON"; then
        nmcli dev wifi rescan >/dev/null 2>&1; sleep 3
        nmcli -t -f NAME,TYPE con show | grep ':802-11-wireless$' | cut -d: -f1 | grep -vx -e "$PI_CON" -e "$HOME_CON" |
        while read -r c; do nmcli --wait 20 con up "$c" >/dev/null 2>&1 && break; done
    fi
    echo "[pi_net] wifi: $(nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' | cut -d: -f2)"
}

case "$1" in
    on)  pi_up ;;
    off) pi_down ;;
    run|ssh)
        mode=$1; shift
        trap pi_down EXIT
        trap 'exit 130' INT TERM
        pi_up || exit 1
        if [ "$mode" = ssh ]; then ssh $SSH_OPTS "root@$PI" "$@"; else "$@"; fi
        ;;
    *) sed -n 2,13p "$0"; exit 1 ;;
esac
