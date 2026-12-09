#!/bin/bash
# ==============================================================================
# deploy_fast.sh - build adas-app tren mang nha, roi chi sang Wi-Fi Pi de chep file
#
#   ./deploy_fast.sh                 build + deploy + restart
#   ./deploy_fast.sh '<lenh tren Pi>'  them mot lenh chay tren Pi sau khi deploy
#                                    (vd: 'touch /opt/adas/mock; systemctl restart adas')
# Laptop luon ve lai mang nha khi xong (pi_net.sh).
# ==============================================================================
set -e
D=/home/hoang/demo/yocto-adas
APP_SRC="$D/sources/meta-adas/recipes-apps/adas-app/files/adas-app"
WORK_DIR="$D/build/tmp/work/cortexa72-poky-linux/adas-app/1.0"

echo "== BUILD (mang nha)"
cd "$D"
[ -d "$WORK_DIR/adas-app" ] && cp -a "$APP_SRC/"* "$WORK_DIR/adas-app/" 2>/dev/null || true
bash -c 'source sources/poky/oe-init-build-env build >/dev/null && bitbake -q -c compile -f adas-app'

echo "== DEPLOY (mang Pi)"
EXTRA="$1"
"$D/pi_net.sh" run bash -c '
    SKIP_BUILD=1 bash '"$D"'/deploy_to_pi.sh 2>&1 | grep -vE "^NOTE|Warning: Permanently" | tail -n 2
    ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 -o LogLevel=ERROR root@192.168.4.1 "
        '"${EXTRA:+$EXTRA;}"' sleep 6; echo adas: \$(systemctl is-active adas), restart: \$(systemctl show -p NRestarts --value adas)"'
