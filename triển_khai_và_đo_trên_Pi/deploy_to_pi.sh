#!/bin/bash
# ==============================================================================
# deploy_to_pi.sh - Fast Live-Deploy trực tiếp sang Raspberry Pi 4 qua Wi-Fi/SSH
# KHÔNG CẦN THÁO THẺ NHỚ - KHÔNG CẦN BUILD LẠI TOÀN BỘ IMAGE!
# ==============================================================================

set -e

PI_IP="${1:-192.168.4.1}"
BUILD_DIR="/home/hoang/demo/yocto-adas"
WORK_DIR="${BUILD_DIR}/build/tmp/work/cortexa72-poky-linux/adas-app/1.0"
BINARY="${WORK_DIR}/build/adas_pi4"
APP_SRC="${BUILD_DIR}/sources/meta-adas/recipes-apps/adas-app/files/adas-app"

echo "=========================================================="
echo "🚀 ADAS LIVE DEPLOY TO PI 4 ($PI_IP)"
echo "=========================================================="

# Nhớ mạng Wi-Fi đang dùng để khi xong việc (hoặc lỗi) tự nối lại, không bị kẹt trên mạng 'pi4' (không có Internet).
# KEEP_PI_NET=1: giữ nguyên mạng pi4 sau khi deploy (để mở dashboard kiểm tra lâu hơn)
PI_CON="${PI_CON:-pi4}"
PREV_CON=$(nmcli -t -f NAME,TYPE con show --active 2>/dev/null | awk -F: '$2=="802-11-wireless"{print $1; exit}')
[ "$PREV_CON" = "$PI_CON" ] && PREV_CON=""
SWITCHED_NET=0
restore_net() {
    if [ "$SWITCHED_NET" = 1 ] && [ -n "$PREV_CON" ] && [ "${KEEP_PI_NET:-0}" != 1 ]; then
        echo "[net] Nối lại Wi-Fi '$PREV_CON'..."
        nmcli con up "$PREV_CON" >/dev/null 2>&1 || nmcli con up "$PREV_CON" 2>&1 | tail -1
        for _ in 1 2 3 4 5 6 7 8 9 10; do
            nmcli -t -f CONNECTIVITY general status 2>/dev/null | grep -q -E "full|limited" && break
            sleep 1
        done
        echo "[net] Đang dùng: $(nmcli -t -f NAME con show --active | head -1) ($(nmcli -t -f CONNECTIVITY general status))"
    fi
}
trap restore_net EXIT

# 1. Đồng bộ source mới nhất vào build workdir và compile lại
# SKIP_BUILD=1: dung binary da build san (build truoc khi sang mang Pi, xem deploy_fast.sh)
cd "$BUILD_DIR"
if [ "${SKIP_BUILD:-0}" != 1 ]; then
    echo "[1/4] Đang compile lại adas-app bằng cross-compiler ARM64 Cortex-A72..."
    if [ -d "${WORK_DIR}/adas-app" ]; then
        cp -a "${APP_SRC}/"* "${WORK_DIR}/adas-app/" 2>/dev/null || true
    fi
    bash -c 'source sources/poky/oe-init-build-env build && bitbake -c compile -f adas-app'
else
    echo "[1/4] SKIP_BUILD=1: dung binary da build"
fi

if [ ! -f "$BINARY" ]; then
    echo "[-] Lỗi: Không tìm thấy file binary đã compile tại $BINARY"
    exit 1
fi
echo "[+] Binary đã sẵn sàng: $(ls -lh "$BINARY" | awk '{print $5}')"

# 2. Kiểm tra kết nối tới Pi qua Wi-Fi
echo "[2/4] Kiểm tra kết nối mạng tới Pi 4 ($PI_IP)..."
if ! ping -c 1 -W 2 "$PI_IP" >/dev/null 2>&1; then
    echo "[!] Chưa ping được $PI_IP. Đang thử kết nối vào Wi-Fi '$PI_CON'..."
    nmcli con up "$PI_CON" 2>/dev/null && SWITCHED_NET=1
    sleep 2
fi

if ! ping -c 1 -W 3 "$PI_IP" >/dev/null 2>&1; then
    echo "[-] Không thể kết nối tới $PI_IP!"
    echo "[-] Hãy đảm bảo máy tính đã kết nối vào mạng Wi-Fi 'pi4' của Raspberry Pi."
    exit 1
fi
echo "[+] Kết nối thành công tới Pi 4 tại $PI_IP!"

# 3. Copy binary, QML, Script và Model lên Pi 4
echo "[3/4] Đang đồng bộ Binary, QML và Model AI mới lên Pi 4..."
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5"

# Dừng service trước để tránh lỗi Linux 'Text file busy' khi ghi đè binary đang chạy
ssh $SSH_OPTS "root@${PI_IP}" "systemctl stop adas 2>/dev/null || true"

# Đẩy binary lên file tạm rồi move đè vào /usr/bin/adas_pi4
echo "    -> Cập nhật /usr/bin/adas_pi4..."
scp $SSH_OPTS "$BINARY" "root@${PI_IP}:/usr/bin/adas_pi4.tmp"
ssh $SSH_OPTS "root@${PI_IP}" "chmod +x /usr/bin/adas_pi4.tmp && mv /usr/bin/adas_pi4.tmp /usr/bin/adas_pi4"

# Đẩy launch script
echo "    -> Cập nhật /usr/libexec/adas/adas-launch.sh..."
ssh $SSH_OPTS "root@${PI_IP}" "mkdir -p /usr/libexec/adas"
scp $SSH_OPTS "${BUILD_DIR}/sources/meta-adas/recipes-apps/adas-app/files/adas-launch.sh" "root@${PI_IP}:/usr/libexec/adas/adas-launch.sh"
ssh $SSH_OPTS "root@${PI_IP}" "chmod +x /usr/libexec/adas/adas-launch.sh"

# Boot splash (anh HUD dau tien ghi len LCD ngay khi systemd chay)
echo "    -> Cập nhật boot splash..."
scp $SSH_OPTS "${BUILD_DIR}/sources/meta-adas/recipes-apps/adas-app/files/adas-splash.rgb565" "root@${PI_IP}:/opt/adas/splash.rgb565"
scp $SSH_OPTS "${BUILD_DIR}/sources/meta-adas/recipes-apps/adas-app/files/adas-splash.service" "root@${PI_IP}:/lib/systemd/system/adas-splash.service"
ssh $SSH_OPTS "root@${PI_IP}" "systemctl daemon-reload && systemctl enable adas-splash.service 2>/dev/null"

# Đẩy toàn bộ QML mới
echo "    -> Cập nhật /opt/adas/qml/ (*.qml, *.js)..."
ssh $SSH_OPTS "root@${PI_IP}" "mkdir -p /opt/adas/qml"
scp $SSH_OPTS "${APP_SRC}/qml/"*.qml "${APP_SRC}/qml/"*.js "root@${PI_IP}:/opt/adas/qml/"

# Đẩy 2 mô hình AI mới (TwinLiteNet + NanoDet) và xóa mô hình cũ yolopv2
echo "    -> Đồng bộ mô hình AI mới vào /opt/adas/models/..."
ssh $SSH_OPTS "root@${PI_IP}" "mkdir -p /opt/adas/models && rm -f /opt/adas/models/yolopv2_*.onnx 2>/dev/null || true"
# Moi file models/*.onnx (ca ban INT8 *_int8.onnx): chi chep khi Pi chua co ban giong het
PI_MD5S=$(ssh $SSH_OPTS "root@${PI_IP}" "cd /opt/adas/models && md5sum *.onnx 2>/dev/null")
for M in "${APP_SRC}"/models/*.onnx; do
    [ -f "$M" ] || continue
    LOCAL_MD5=$(md5sum "$M" | cut -d' ' -f1)
    echo "$PI_MD5S" | grep -q "^${LOCAL_MD5}  $(basename "$M")\$" || scp $SSH_OPTS "$M" "root@${PI_IP}:/opt/adas/models/"
done

# Đẩy hồ sơ calibration (camera / video)
echo "    -> Cập nhật /opt/adas/calib/ (*.json)..."
ssh $SSH_OPTS "root@${PI_IP}" "mkdir -p /opt/adas/calib"
if [ -d "${APP_SRC}/calib" ]; then
    scp $SSH_OPTS "${APP_SRC}/calib/"*.json "root@${PI_IP}:/opt/adas/calib/" 2>/dev/null || true
fi

# 4. Khởi động lại service
echo "[4/4] Khởi động lại ứng dụng ADAS trên Pi 4..."
ssh $SSH_OPTS "root@${PI_IP}" "systemctl daemon-reload && systemctl restart adas"

# Kiểm tra nhanh: service lên chưa, web dashboard trả lời chưa (tối đa ~20 s)
echo "[chk] Chờ ứng dụng khởi động..."
OK=0
for _ in $(seq 1 10); do
    sleep 2
    if curl -s -m 3 "http://${PI_IP}:8080/api/status" | grep -q '"fps"'; then OK=1; break; fi
done
if [ "$OK" = 1 ]; then
    echo "[chk] ✅ adas đang chạy: $(curl -s -m 3 "http://${PI_IP}:8080/api/status" | head -c 160)"
else
    echo "[chk] ⚠️ Chưa thấy web dashboard trả lời. Log trên Pi:"
    ssh $SSH_OPTS "root@${PI_IP}" "systemctl is-active adas; journalctl -u adas -n 8 --no-pager -o cat" 2>/dev/null || true
fi

echo "=========================================================="
echo "✅ HOÀN TẤT! Toàn bộ source code, HMI và Model mới đã được nạp lên Pi 4 thành công!"
echo "=========================================================="
