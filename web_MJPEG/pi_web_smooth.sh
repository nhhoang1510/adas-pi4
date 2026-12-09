#!/bin/bash
# ==============================================================================
# pi_web_smooth.sh - Do do muot cua trang web ADAS: phat 1 video qua /api/source,
# gia lap vong lay anh cua trinh duyet (/api/frame.jpg?wait_seq=N, 1 anh/request)
# trong SECS giay, ghi khoang cach giua cac anh, kem ping (do tre Wi-Fi). Xong thi
# tra lai file upload cu, khoi dong lai service va noi lai Wi-Fi cu.
#   ./pi_web_smooth.sh <video.mp4>          Ket qua: pi_web_smooth.log
# ==============================================================================
PI_IP=192.168.4.1
PI_CON=pi4
HOME_CON="${HOME_CON:-TEN_WIFI_NHA}"
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SECS="${SECS:-30}"
MODE="${MODE:-live}"   # live = luong day /api/live, poll = lay tung anh /api/frame.jpg (cach cu)
VIDEO="$1"

exec > >(tee "$DIR/pi_web_smooth.log") 2>&1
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
nmcli dev wifi rescan >/dev/null 2>&1; sleep 2
nmcli con up "$PI_CON" || { echo "!! Khong noi duoc Wi-Fi '$PI_CON'"; exit 1; }
for i in $(seq 10); do ping -c1 -W1 $PI_IP >/dev/null 2>&1 && break; sleep 1; done

ssh $SSH_OPTS root@$PI_IP "[ -f /tmp/uploaded_test.mp4 ] && mv -f /tmp/uploaded_test.mp4 /tmp/uploaded_test.mp4.bak; true"
scp $SSH_OPTS "$VIDEO" root@$PI_IP:/tmp/uploaded_test.mp4 || { echo "!! scp that bai"; exit 1; }
curl -s -m 10 -X POST --data 'source=video' http://$PI_IP:8080/api/source >/dev/null
sleep 8

LANG=C ping -i 0.5 -c $((SECS * 2)) $PI_IP > /tmp/websmooth_ping &
PING_PID=$!
python3 - "$PI_IP" "$SECS" "$MODE" <<'EOF'
import sys, re, time, http.client, statistics as st
ip, secs, mode = sys.argv[1], float(sys.argv[2]), sys.argv[3]
seq, arr, lat, sizes, seqs = 0, [], [], [], []
end = time.time() + secs
if mode == 'live':                                     # the dashboard's push stream
    c = http.client.HTTPConnection(ip, 8080, timeout=5); c.request('GET', '/api/live'); r = c.getresponse()
    buf = b''
    while time.time() < end:
        t0 = time.time(); buf += r.read1(65536)
        while True:
            h = buf.find(b'\r\n\r\n')
            if h < 0: break
            hd = buf[:h].decode('utf-8', 'replace'); L = int(re.search(r'Content-Length: (\d+)', hd).group(1))
            if len(buf) < h + 4 + L: break
            s = int(re.search(r'X-Frame-Seq: (\d+)', hd).group(1)); sizes.append(L); buf = buf[h + 4 + L:]
            t1 = time.time(); lat.append((t1 - t0) * 1000)
            if s != seq: arr.append(t1); seqs.append(s - seq if seq else 1); seq = s
while mode != 'live' and time.time() < end:
    t0 = time.time()
    try:
        c = http.client.HTTPConnection(ip, 8080, timeout=5)
        c.request('GET', '/api/frame.jpg?wait_seq=%d' % seq)
        r = c.getresponse(); b = r.read(); c.close()
        s = int(r.getheader('X-Frame-Seq') or 0)
    except Exception as e:
        print('loi', e); time.sleep(0.3); continue
    t1 = time.time()
    lat.append((t1 - t0) * 1000); sizes.append(len(b))
    if s != seq:
        arr.append(t1); seqs.append(s - seq if seq else 1); seq = s
gaps = [(b - a) * 1000 for a, b in zip(arr, arr[1:])]
gs = sorted(gaps)
print('\n== Web (gia lap trinh duyet, che do %s), %.0f s' % (mode, secs))
print('   anh moi nhan duoc: %.1f anh/s | anh Pi tao ra: %.1f anh/s (bi bo qua %d anh)'
      % (len(arr) / secs, (seq - (arr and 0)) and sum(seqs) / secs, sum(seqs) - len(seqs)))
print('   khoang cach giua 2 anh: TB %.0f ms | trung vi %.0f | p90 %.0f | p99 %.0f | max %.0f ms'
      % (st.mean(gaps), st.median(gaps), gs[int(.9 * len(gs))], gs[int(.99 * len(gs))], gs[-1]))
print('   so lan khung hinh dung > 150 ms: %d, > 300 ms: %d, > 1 s: %d'
      % (sum(g > 150 for g in gaps), sum(g > 300 for g in gaps), sum(g > 1000 for g in gaps)))
print('   1 request: TB %.0f ms, max %.0f ms | anh JPEG TB %.0f KB' % (st.mean(lat), max(lat), st.mean(sizes) / 1024))
EOF
wait $PING_PID
python3 - <<'EOF'
import re
v = [float(x) for x in re.findall(r'=([\d.]+) ms', open('/tmp/websmooth_ping').read())]
loss = re.search(r'([\d.]+)% packet loss', open('/tmp/websmooth_ping').read())
v.sort()
print('== Ping Wi-Fi: trung vi %.0f ms | p90 %.0f | max %.0f ms | mat goi %s%%' % (v[len(v)//2], v[int(.9*len(v))], v[-1], loss.group(1) if loss else '?'))
EOF
curl -s -m 5 http://$PI_IP:8080/api/telemetry | python3 -c "import sys,json; d=json.load(sys.stdin); a,t=d.get('ai',{}),d.get('tsr',{}); print('== Nhan dien: xe %.1f lan/s (%.0f ms) | bien bao %.2f lan/s (%.0f ms)' % (a.get('detHz',0),a.get('detMs',0),t.get('hz',0),t.get('ms',0)))"
ssh $SSH_OPTS root@$PI_IP "journalctl -u adas -n 400 --no-pager | grep '\[Loop\]' | tail -1; top -b -n1 | grep -m1 adas_pi4"
