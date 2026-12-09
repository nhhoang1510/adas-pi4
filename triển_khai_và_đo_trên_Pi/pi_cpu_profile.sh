#!/bin/bash
# ==============================================================================
# pi_cpu_profile.sh - Do CPU cua tung phan app ADAS tren Pi (cau hinh dang chay
# that, /etc/adas/adas.env): phat 1 video qua /api/source, doc thoi gian CPU cua
# tung luong (/proc/<pid>/task) trong SECS giay, gop theo ten luong, kem % ban
# cua tung nhan, dong [Loop] va nhiet do. Xong thi tra lai file upload cu, khoi
# dong lai service va TU NOI LAI Wi-Fi cu. Ket qua: pi_cpu_profile.log
#   ./pi_cpu_profile.sh <video.mp4>
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$DIR/pi_cpu_profile.log"
SECS="${SECS:-30}"
VIDEO="$1"

exec > >(tee "$LOG") 2>&1
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR"
restore() {
    ssh $SSH_OPTS root@$PI_IP "if [ -f /tmp/uploaded_test.mp4.bak ]; then mv -f /tmp/uploaded_test.mp4.bak /tmp/uploaded_test.mp4; else rm -f /tmp/uploaded_test.mp4; fi; systemctl restart adas" 2>/dev/null \
        && echo "== Service adas tren Pi da chay lai binh thuong"
    echo "== Noi lai Wi-Fi '$HOME_CON'..."
    for i in 1 2 3; do nmcli con up "$HOME_CON" >/dev/null 2>&1 && break; sleep 3; done
    nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' || echo "!! Chua noi lai duoc '$HOME_CON' - hay noi tay"
}
trap restore EXIT

echo "== Chuyen sang Wi-Fi '$PI_CON'..."
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON'"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

ssh $SSH_OPTS root@$PI_IP "[ -f /tmp/uploaded_test.mp4 ] && mv -f /tmp/uploaded_test.mp4 /tmp/uploaded_test.mp4.bak; true"
scp $SSH_OPTS "$VIDEO" root@$PI_IP:/tmp/uploaded_test.mp4 || { echo "!! scp that bai"; exit 1; }
curl -s -m 10 -X POST --data 'source=video' http://$PI_IP:8080/api/source >/dev/null
sleep 10

# per-thread "name utime+stime" for the app, plus /proc/stat cpu lines; twice, SECS apart
SNAP='P=$(pidof adas_pi4); for t in /proc/$P/task/*; do echo "T $(basename $t) $(tr " " _ < $t/comm) $(cut -d")" -f2 $t/stat | awk "{print \$12+\$13}")"; done; grep ^cpu /proc/stat'
ssh $SSH_OPTS root@$PI_IP "$SNAP" > /tmp/cpuprof0
sleep "$SECS"
ssh $SSH_OPTS root@$PI_IP "$SNAP; journalctl -u adas -n 400 --no-pager | grep '\[Loop\]' | tail -1; cat /sys/class/thermal/thermal_zone0/temp" > /tmp/cpuprof1
curl -s -m 5 http://$PI_IP:8080/api/telemetry > /tmp/cpuprof_tel

python3 - "$SECS" <<'EOF'
import sys, json, collections
secs = float(sys.argv[1])
def load(f):
    th, cpu, rest = {}, [], []
    for l in open(f).read().splitlines():
        p = l.split()
        if p and p[0] == 'T':                       # a thread that exited mid-read has no fields
            if len(p) == 4: th[p[1]] = (p[2], int(p[3]))
        elif p and p[0].startswith('cpu'): cpu.append([int(x) for x in p[1:]])
        elif l.strip(): rest.append(l.strip())
    return th, cpu, rest
t0, c0, _ = load('/tmp/cpuprof0'); t1, c1, rest = load('/tmp/cpuprof1')
by = collections.defaultdict(float); n = collections.Counter()
for tid, (name, ticks) in t1.items():
    if tid in t0: by[name] += (ticks - t0[tid][1]) / (100.0 * secs) * 100; n[name] += 1
tot = sum(by.values())
print('\n== CPU theo luong (100%% = 1 nhan, Pi co 4 nhan = 400%%), do trong %.0f s' % secs)
for name, v in sorted(by.items(), key=lambda x: -x[1]):
    if v >= 0.5: print('   %-22s %3d luong  %6.1f%%  (%4.1f%% tong app)' % (name, n[name], v, 100 * v / max(tot, 1e-9)))
print('   %-22s            %6.1f%%' % ('TONG APP', tot))
busy = []
for a, b in zip(c0[:5], c1[:5]):
    d = [y - x for x, y in zip(a, b)]
    busy.append(100.0 * (1 - (d[3] + d[4]) / max(1, sum(d))))
print('== Ban tung nhan: tong %.0f%% | nhan 0..3: %s' % (busy[0], ' '.join('%.0f%%' % x for x in busy[1:])))
for l in rest[:-1]: print('  ', l)
print('== Nhiet do %.1f C' % (int(rest[-1]) / 1000))
try:
    d = json.load(open('/tmp/cpuprof_tel')); a = d.get('ai', {})
    print('== Telemetry: %.1f FPS | xe %.1f lan/s (%.0f ms)'
          % (d.get('fps', 0), a.get('detHz', 0), a.get('detMs', 0)))
except Exception as e:
    print('!! khong doc duoc telemetry', e)
EOF
