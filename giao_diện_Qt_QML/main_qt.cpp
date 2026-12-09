#include <cstdio>
#include <cstdlib>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickWindow>
#include <QFile>
#include <iostream>
#include <string>
#include <sched.h>
#include <pthread.h>
#include <clocale>

#include "AdasController.h"
#include "FrameProvider.h"
#include "CameraWorker.h"

#include <QSurfaceFormat>
#include <QFont>
#include <QTimer>
#include <QProcess>
#include <QElapsedTimer>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstring>

// Minimal sd_notify (no libsystemd link): one datagram to $NOTIFY_SOCKET. No-op outside systemd.
static void sdNotify(const char* msg) {
    const char* path = getenv("NOTIFY_SOCKET");
    if (!path || !*path) return;
    sockaddr_un sa{};
    sa.sun_family = AF_UNIX;
    const size_t n = strlen(path);
    if (n >= sizeof(sa.sun_path)) return;
    memcpy(sa.sun_path, path, n);
    if (sa.sun_path[0] == '@') sa.sun_path[0] = '\0';        // abstract namespace
    const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return;
    sendto(fd, msg, strlen(msg), MSG_NOSIGNAL, reinterpret_cast<sockaddr*>(&sa),
           socklen_t(offsetof(sockaddr_un, sun_path) + n));
    close(fd);
}

// Touch calibration (2026-12-05). The ADS7846 reports 0..4095 as its range, but the glass over
// the visible panel only spans about 350..3770 / 515..3560 (measured from corner taps), so Qt,
// which maps the reported range onto the screen, put every touch up to ~40 px towards the
// centre: only part of a button reacted. ADAS_TOUCH_CAL="xmin,xmax,ymin,ymax" (raw units,
// from adas-launch.sh) is written into the device's axis ranges with EVIOCSABS; Qt then maps
// exactly that span onto the screen and clamps what lies outside.
#include <linux/input.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
static void applyTouchCalibration() {
    const char* cal = getenv("ADAS_TOUCH_CAL");
    int v[4];
    if (!cal || std::sscanf(cal, "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]) != 4 || v[1] <= v[0] || v[3] <= v[2]) return;
    const char* dev = getenv("ADAS_TOUCH_DEV");
    const int fd = open((dev && *dev) ? dev : "/dev/input/touch-lcd", O_RDWR);
    if (fd < 0) return;
    const int axis[2] = { ABS_X, ABS_Y };
    bool ok = true;
    for (int i = 0; i < 2; ++i) {
        struct input_absinfo ai;
        if (ioctl(fd, EVIOCGABS(axis[i]), &ai) < 0) { ok = false; continue; }
        ai.minimum = v[2 * i]; ai.maximum = v[2 * i + 1];
        if (ioctl(fd, EVIOCSABS(axis[i]), &ai) < 0) ok = false;
    }
    close(fd);
    std::printf("[ADAS] Touch calibration X %d..%d Y %d..%d: %s\n", v[0], v[1], v[2], v[3], ok ? "applied" : "FAILED");
}

int main(int argc, char *argv[]) {
    // =====================================================================
    // CORE 0: Qt Main Event Loop + GStreamer pipeline
    // Pin ngay từ đầu để đảm bảo Qt render và event loop chạy trên core 0
    // =====================================================================
    adas_pin_to_core(0);
    std::cout << "[ADAS] Qt Main Thread pinned to Core 0" << std::endl;

    // Tối ưu render cho màn hình nhỏ SPI trên Raspberry Pi
    qputenv("QSG_RENDER_LOOP", "basic");

    applyTouchCalibration();   // before Qt opens the touch device and reads its ranges
    QGuiApplication app(argc, argv);
    // QGuiApplication calls setlocale(LC_ALL, "") -> with vi_VN the decimal point becomes ','.
    // strtod/printf then read "0.4500" in the calibration JSON as 0 and write "0,45" back
    // (broken horizon/hood, corrupt calib files). Numbers must stay in the C locale.
    setlocale(LC_NUMERIC, "C");
    app.setQuitOnLastWindowClosed(false);
    app.setApplicationName("ADAS HMI Pi4");

    // Khử triệt để lỗi viền màu vàng/xanh (Color Fringing) trên màn hình SPI xoay:
    // Ép toàn bộ ứng dụng dùng Grayscale Anti-Aliasing, vô hiệu hoá Subpixel AA
    // On the real RGB565 TN panel even grayscale AA shows as a halo around glyph edges,
    // so text is rendered aliased with full hinting (DejaVu stays clean at these sizes).
    QFont appFont = app.font();
    appFont.setStyleStrategy(QFont::StyleStrategy(QFont::NoAntialias | QFont::NoSubpixelAntialias));
    appFont.setHintingPreference(QFont::PreferFullHinting);
    app.setFont(appFont);
    // Native glyph rasterizer: the only text path where antialiasing can be turned off
    QQuickWindow::setTextRenderType(QQuickWindow::NativeTextRendering);

    // Parse command line arguments
    std::string video_source = "0";
    std::string model_path = "";
    int onnx_cadence = 5;

    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--src" && i + 1 < argc) {
            video_source = argv[++i];
        } else if (std::string(argv[i]) == "--model" && i + 1 < argc) {
            model_path = argv[++i];
        } else if (std::string(argv[i]) == "--cadence" && i + 1 < argc) {
            onnx_cadence = std::stoi(argv[++i]);
        }
    }

    // Model path từ biến môi trường (nếu không truyền qua --model)
    if (model_path.empty()) {
        const char* env_model = getenv("ADAS_MODEL_PATH");
        if (env_model && strlen(env_model) > 0) {
            model_path = env_model;
        }
    }

    std::cout << "=== ADAS Hybrid Dual-Cadence Pipeline ===" << std::endl;
    std::cout << "  Source    : " << video_source << std::endl;
    std::cout << "  Model dir : " << (model_path.empty() ? "(auto-detect)" : model_path) << std::endl;
    std::cout << "  Cadence   : " << onnx_cadence << " frames" << std::endl;
    std::cout << "  Core Map  : Qt=0, FastPath=1, ONNX=2+3" << std::endl;
    std::cout << "==========================================" << std::endl;

    AdasController adasBackend;
    auto* frameProvider = new FrameProvider();

    QQmlApplicationEngine engine;
    engine.addImageProvider("camera", frameProvider);

    // Context properties kết nối trực tiếp với Main.qml
    engine.rootContext()->setContextProperty("adasBackend", &adasBackend);

    // Wi-Fi / Bluetooth telltales: polled every 3 s with the system tools (iw, hciconfig, hcitool),
    // asynchronously, so the GUI thread never waits on them. Prints "<wifi> <bt>":
    //  Wi-Fi 1: wlan0 is an access point (hostapd, broadcasting) or a client joined to a network
    //  Bluetooth 1: adapter up and discoverable / connectable; 2: a connection (e.g. the ELM327)
    // Missing tools (desktop) just read as 0.
    static const char* kRadioScript =
        "w=0; i=$(iw dev wlan0 info 2>/dev/null); "
        "case \"$i\" in *'type AP'*) w=1;; *'type managed'*) iw dev wlan0 link 2>/dev/null | grep -q '^Connected' && w=1;; esac; "
        "b=0; h=$(hciconfig hci0 2>/dev/null); "
        "case \"$h\" in *'UP RUNNING'*) case \"$h\" in *PSCAN*|*ISCAN*) b=1;; esac; "
        "hcitool con 2>/dev/null | grep -q ACL && b=2;; esac; "
        "echo $w $b";
    auto* radioProc = new QProcess(&app);
    QObject::connect(radioProc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [&adasBackend, radioProc]() {
#if QT_VERSION >= QT_VERSION_CHECK(5, 14, 0)
        const QStringList v = QString::fromLatin1(radioProc->readAllStandardOutput()).split(' ', Qt::SkipEmptyParts);
#else   // laptop build on Ubuntu 20.04 (Qt 5.12)
        const QStringList v = QString::fromLatin1(radioProc->readAllStandardOutput()).split(' ', QString::SkipEmptyParts);
#endif
        if (v.size() >= 2) { adasBackend.setWifiOn(v[0].trimmed() == "1"); const int b = v[1].trimmed().toInt(); adasBackend.setBtOn(b >= 1); adasBackend.setBtConnected(b == 2); }
    });
    auto pollRadio = [radioProc]() {
        if (radioProc->state() == QProcess::NotRunning) radioProc->start("/bin/sh", {"-c", kRadioScript});
    };
    auto* radioTimer = new QTimer(&app);
    QObject::connect(radioTimer, &QTimer::timeout, pollRadio);
    radioTimer->start(3000);
    QTimer::singleShot(500, radioProc, pollRadio);

    // Khởi tạo CameraWorker với Hybrid Dual-Cadence Pipeline
    CameraWorker adasWorker(&adasBackend, frameProvider, video_source, model_path, onnx_cadence);
    engine.rootContext()->setContextProperty("adasWorker", &adasWorker);

    // =========================================================================
    // Fix 5: Load QML - Ưu tiên từ Qt Resource (embedded trong binary)
    // Giữ XDG_RUNTIME_DIR do systemd service quản lý qua RuntimeDirectory=
    // =========================================================================
    // ADAS_QML_DIR=<dir>: load Main.qml from there first (adas-launch.sh points it at
    // /opt/adas/qml, which deploy_to_pi.sh keeps in step with the source), so a HUD change
    // reaches the Pi without a rebuild. Otherwise, or if that fails, the copy embedded here.
    const QString qmlDir = QString::fromLocal8Bit(qgetenv("ADAS_QML_DIR"));
    if (!qmlDir.isEmpty() && QFile::exists(qmlDir + "/Main.qml")) {
        engine.load(QUrl::fromLocalFile(qmlDir + "/Main.qml"));
        if (!engine.rootObjects().isEmpty())
            std::cout << "[ADAS] Loaded QML from " << qmlDir.toStdString() << " (ADAS_QML_DIR)" << std::endl;
        else
            std::cerr << "[ADAS] QML in " << qmlDir.toStdString() << " failed to load, using the embedded copy" << std::endl;
    }
    const QUrl qrcUrl(QStringLiteral("qrc:/qml/Main.qml"));
    if (engine.rootObjects().isEmpty()) engine.load(qrcUrl);

    if (engine.rootObjects().isEmpty()) {
        engine.load(QUrl(QStringLiteral("qrc:/Main.qml")));
    }

    if (engine.rootObjects().isEmpty()) {
        std::cerr << "[ADAS] QRC load failed, trying filesystem fallback..." << std::endl;
        QString appDir = QCoreApplication::applicationDirPath();
        QStringList searchPaths = {
            appDir + "/qml/Main.qml",
            appDir + "/Main.qml",
            "/opt/adas/qml/Main.qml",
            "qml/Main.qml",
            "Main.qml"
        };
        for (const QString& path : searchPaths) {
            if (QFile::exists(path)) {
                engine.load(QUrl::fromLocalFile(path));
                if (!engine.rootObjects().isEmpty()) {
                    std::cout << "[ADAS] Loaded QML from: " << path.toStdString() << std::endl;
                    break;
                }
            }
        }
    }

    if (engine.rootObjects().isEmpty()) {
        std::cerr << "[ERROR] Khong the tai Main.qml tu QRC hoac bat ky duong dan nao!" << std::endl;
        return -1;
    }

    adasWorker.start();

    // systemd watchdog (adas.service: Type=notify, WatchdogSec). The ping comes from the GUI
    // thread, so a stuck event loop stops it; it is also withheld while the worker loop or the
    // AI thread has stalled (isHealthy), so a deadlocked pipeline gets restarted instead of
    // freezing the HUD on its last state. The first 20 s are grace for camera/model start-up.
    sdNotify("READY=1");
    QElapsedTimer sinceStart;
    sinceStart.start();
    QTimer wdTimer;
    QObject::connect(&wdTimer, &QTimer::timeout, [&]() {
        if (adasWorker.isHealthy() || sinceStart.elapsed() < 20000) sdNotify("WATCHDOG=1");
        else qWarning("[ADAS] pipeline stalled, withholding watchdog ping");
    });
    wdTimer.start(1000);

    int exec_res = app.exec();
    sdNotify("STOPPING=1");

    // FIX 4: Shutdown race prevention & clean exit
    adasWorker.requestStop();
    if (!adasWorker.wait(3000)) {
        std::cerr << "[ADAS] Worker stuck on shutdown, hard exit." << std::endl;
        std::_Exit(1);
    }

    return exec_res;
}
