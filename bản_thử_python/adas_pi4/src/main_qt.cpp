#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickWindow>
#include <QFile>
#include <iostream>
#include <string>
#include <sched.h>
#include <pthread.h>

#include "AdasController.h"
#include "FrameProvider.h"
#include "CameraWorker.h"

#include <QSurfaceFormat>

int main(int argc, char *argv[]) {
    // =====================================================================
    // CORE 0: Qt Main Event Loop + GStreamer pipeline
    // Pin ngay từ đầu để đảm bảo Qt render và event loop chạy trên core 0
    // =====================================================================
    adas_pin_to_core(0);
    std::cout << "[ADAS] Qt Main Thread pinned to Core 0" << std::endl;

    // Tối ưu render cho màn hình nhỏ SPI trên Raspberry Pi
    qputenv("QSG_RENDER_LOOP", "basic");

    // Kích hoạt khử răng cưa phần cứng 4x MSAA cho toàn bộ QML và OpenGL
    QSurfaceFormat format;
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

    QGuiApplication app(argc, argv);
    app.setQuitOnLastWindowClosed(false);
    app.setApplicationName("ADAS HMI Pi4");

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
    std::cout << "  Model     : " << (model_path.empty() ? "(auto-detect)" : model_path) << std::endl;
    std::cout << "  Cadence   : " << onnx_cadence << " frames" << std::endl;
    std::cout << "  Core Map  : Qt=0, FastPath=1, ONNX=2+3" << std::endl;
    std::cout << "==========================================" << std::endl;

    AdasController adasBackend;
    auto* frameProvider = new FrameProvider();

    QQmlApplicationEngine engine;
    engine.addImageProvider("camera", frameProvider);

    // Context properties kết nối trực tiếp với Main.qml
    engine.rootContext()->setContextProperty("adasBackend", &adasBackend);

    // Khởi tạo CameraWorker với Hybrid Dual-Cadence Pipeline
    CameraWorker adasWorker(&adasBackend, frameProvider, video_source, model_path, onnx_cadence);
    engine.rootContext()->setContextProperty("adasWorker", &adasWorker);

    // =========================================================================
    // Fix 5: Load QML - Ưu tiên từ Qt Resource (embedded trong binary)
    // Giữ XDG_RUNTIME_DIR do systemd service quản lý qua RuntimeDirectory=
    // =========================================================================
    const QUrl qrcUrl(QStringLiteral("qrc:/qml/Main.qml"));
    engine.load(qrcUrl);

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

    int exec_res = app.exec();

    adasWorker.stop();
    adasWorker.wait();

    return exec_res;
}
