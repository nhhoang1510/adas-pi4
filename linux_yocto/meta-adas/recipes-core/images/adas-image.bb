# meta-adas/recipes-core/images/adas-image.bb
SUMMARY = "ADAS Image - Raspberry Pi 4 64-bit, Qt5 kiosk, systemd"
LICENSE = "MIT"

require recipes-core/images/core-image-base.bb

# Boot nhanh: bo packagegroup-base-extended. No keo theo cac dich vu khong dung
# (ofono/3G, neard/NFC, rpcbind/NFS, avahi/zeroconf, bluez5 + pi-bluetooth, alsa),
# moi cai la mot unit systemd chay luc boot. Chi giu phan can cho may va cac goi
# lien quan duoi day. (30/10: bluez5 + pi-bluetooth duoc them lai cho ELM327 Bluetooth.)
IMAGE_INSTALL:remove = "packagegroup-base-extended"
IMAGE_INSTALL:append = " \
    packagegroup-machine-base \
    kmod \
    e2fsprogs-e2fsck \
    dosfstools \
    iproute2 \
    usbutils \
"

IMAGE_FEATURES += " \
    debug-tweaks \
    ssh-server-openssh \
"

IMAGE_INSTALL:append = " \
    kernel-modules \
    \
    adas-base-config \
    adas-app \
    onnxruntime \
    \
    qtbase \
    qtbase-plugins \
    qtbase-qmlplugins \
    qtdeclarative \
    qtdeclarative-qmlplugins \
    qtquickcontrols2 \
    qtquickcontrols2-qmlplugins \
    qtgraphicaleffects-qmlplugins \
    ttf-dejavu-sans \
    fontconfig \
    \
    gstreamer1.0 \
    gstreamer1.0-plugins-base-meta \
    gstreamer1.0-plugins-good-meta \
    gstreamer1.0-plugins-bad-videoparsersbad \
    gstreamer1.0-libav \
    \
    opencv \
    \
    v4l-utils \
    i2c-tools \
    can-utils \
    htop \
    evtest \
    fbset \
    spidev-test \
    \
    wpa-supplicant \
    hostapd \
    iw \
    rfkill \
    linux-firmware-rpidistro-bcm43455 \
    \
    bluez5 \
    bluez-firmware-rpidistro-bcm4345c0-hcd \
    \
    openssh \
    openssh-sftp-server \
"
