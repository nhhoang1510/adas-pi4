#!/bin/bash
# ==============================================================================
# pi_bench_hybrid.sh - Do toc do tung cau hinh ADAS tren Pi voi cung 1 video:
# moi cau hinh = 1 dong bien moi truong (VD "ADAS_CV_ONLY=1"). Voi moi cau hinh:
# dung service, chay app voi bien do + video, doc telemetry ~SECS giay (FPS vong
# chinh, so lan nhan dien xe / lan duong moi giay, CPU), roi chay lai
# service va TU NOI LAI Wi-Fi cu. Ket qua: pi_bench_hybrid.log
#   ./pi_bench_hybrid.sh <video.mp4> "<cau hinh 1>" ["<cau hinh 2>" ...]
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_bench_hybrid.log"
SECS="${SECS:-40}"
VIDEO="$1"; shift

exec > >(tee "$LOG") 2>&1
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
# BusyBox on the Pi has no pkill; the [4] keeps grep from matching itself
KILL_APP="ps | grep '/usr/bin/adas_pi[4]' | awk '{print \$1}' | xargs -r kill; sleep 2; ps | grep '/usr/bin/adas_pi[4]' | awk '{print \$1}' | xargs -r kill -9"
restore() {
    ssh $SSH_OPTS root@$PI_IP "$KILL_APP; if [ -f /tmp/uploaded_test.mp4.bak ]; then mv -f /tmp/uploaded_test.mp4.bak /tmp/uploaded_test.mp4; else rm -f /tmp/uploaded_test.mp4; fi; rm -f /tmp/adas-launch-bench.sh; systemctl start adas" 2>/dev/null \
        && echo "== Service adas tren Pi da chay lai binh thuong"
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
    nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' || echo "!! Chua noi lai duoc '$HOME_CON' - hay noi tay"
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON'"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

# /api/source always opens /tmp/uploaded_test.mp4: keep the user's upload aside meanwhile
ssh $SSH_OPTS root@$PI_IP "systemctl stop adas; [ -f /tmp/uploaded_test.mp4 ] && mv -f /tmp/uploaded_test.mp4 /tmp/uploaded_test.mp4.bak; true"
scp $SSH_OPTS "$VIDEO" root@$PI_IP:/tmp/uploaded_test.mp4 || { echo "!! scp that bai"; exit 1; }

for CFG in "$@"; do
    echo
    echo "=================== $CFG"
    ssh $SSH_OPTS root@$PI_IP "$KILL_APP
        sed 's|^exec \"\$APP\"|exec env $CFG \"\$APP\"|' /usr/libexec/adas/adas-launch.sh > /tmp/adas-launch-bench.sh
        chmod +x /tmp/adas-launch-bench.sh
        set -a; [ -f /etc/adas/adas.env ] && . /etc/adas/adas.env; set +a
        nohup /tmp/adas-launch-bench.sh >/tmp/adas-bench.log 2>&1 &" </dev/null
    for i in $(seq 30); do curl -s -m 2 http://$PI_IP:8080/api/telemetry >/dev/null && break; sleep 1; done
    curl -s -m 10 -X POST --data 'source=video' http://$PI_IP:8080/api/source >/dev/null
    sleep 8
    ssh $SSH_OPTS root@$PI_IP "grep ^cpu /proc/stat" > /tmp/bench_cpu0
    python3 - "$PI_IP" "$SECS" <<'EOF'
import json, sys, time, urllib.request
ip, secs = sys.argv[1], float(sys.argv[2])
v = {k: [] for k in ('fps', 'det', 'lane', 'detMs', 'laneMs')}
t0 = time.time()
while time.time() - t0 < secs:
    try:
        d = json.load(urllib.request.urlopen('http://%s:8080/api/telemetry' % ip, timeout=3))
    except Exception:
        time.sleep(1); continue
    a = d.get('ai', {})
    v['fps'].append(d.get('fps', 0)); v['det'].append(a.get('detHz', 0)); v['lane'].append(a.get('laneHz', 0))
    v['detMs'].append(a.get('detMs', 0)); v['laneMs'].append(a.get('laneMs', 0))
    time.sleep(1)
med = lambda x: sorted(x)[len(x) // 2] if x else 0
print('   vong chinh %.1f FPS | xe %.1f lan/s (%.0f ms) | lan duong AI %.1f lan/s (%.0f ms)'
      % (med(v['fps']), med(v['det']), med(v['detMs']), med(v['lane']), med(v['laneMs'])))
EOF
    ssh $SSH_OPTS root@$PI_IP "grep ^cpu /proc/stat; grep Loop /tmp/adas-bench.log | tail -1; cat /sys/class/thermal/thermal_zone0/temp" > /tmp/bench_cpu1
    python3 - <<'EOF'
a = open('/tmp/bench_cpu0').read().splitlines()
b = open('/tmp/bench_cpu1').read().splitlines()
busy = []
for la, lb in zip(a[:5], b[:5]):
    d = [int(y) - int(x) for x, y in zip(la.split()[1:], lb.split()[1:])]
    busy.append(100.0 * (1 - (d[3] + d[4]) / max(1, sum(d))))
print('   CPU ban: tong %.0f%% | nhan 0..3: %s | nhiet do %.1f C' % (busy[0], ' '.join('%.0f%%' % x for x in busy[1:]), int(b[-1]) / 1000))
if len(b) > 6: print('  ', b[5].strip())
EOF
done
