#ifndef MJPEGSERVER_HPP
#define MJPEGSERVER_HPP

#include <iostream>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <sstream>
#include <fstream>
#include <functional>

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/statvfs.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/uio.h>
#include <poll.h>

#include <opencv2/opencv.hpp>

/**
 * MjpegServer - Embedded HTTP Live Streamer & AI Perception Test Studio
 * Port: 8080 (default)
 * Features:
 *   - /stream: RFC-compliant MJPEG stream (--frame boundary, frameSeq sync, no duplicate loop)
 *   - /upload: Safe atomic upload (temp file + rename, full-length check, disk space check, true worker result)
 *   - /api/source: Read complete HTTP body for reliable source switching
 *   - /api/status: Returns telemetry, frameSeq and frameAgeMs for health monitoring
 *   - Socket timeout: 5s RCV/SND timeouts to prevent thread leakage
 */
class MjpegServer {
public:
    using SwitchSourceFn = std::function<bool(const std::string&)>;

    MjpegServer()
        : m_port(8080)
        , m_serverSock(-1)
        , m_running(false)
        , m_fps(0.0)
        , m_dist(-1.0)
        , m_speed(0)
        , m_speedLimit(60)
        , m_frameSeq(0)
        , m_lastClientActiveMs(0)
        , m_currentSource("camera")
        , m_lastFrameTime(std::chrono::steady_clock::now())
        , m_lastEncodeTime(std::chrono::steady_clock::now())
    {}

    ~MjpegServer() {
        stop();
    }

    void setSwitchSourceCallback(SwitchSourceFn cb) {
        m_onSwitchSource = cb;
    }

    void setCurrentSource(const std::string& src) {
        std::lock_guard<std::mutex> lock(m_statusMtx);
        m_currentSource = src;
    }

    std::string getCurrentSource() {
        std::lock_guard<std::mutex> lock(m_statusMtx);
        return m_currentSource;
    }

    void markClientActive() {
        auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        m_lastClientActiveMs.store(nowMs);
    }

    bool hasClients() const {
        if (m_clientCount.load() > 0) return true;
        auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        return (nowMs - m_lastClientActiveMs.load()) < 5000;
    }

    void updateStatusOnly(double fps, double dist, int speed, int speedLimit) {
        std::lock_guard<std::mutex> lock(m_statusMtx);
        m_fps = fps;
        m_dist = dist;
        m_speed = speed;
        m_speedLimit = speedLimit;
        m_lastFrameTime = std::chrono::steady_clock::now();
    }

    bool start(int port = 8080) {
        m_port = port;
        m_serverSock = socket(AF_INET, SOCK_STREAM, 0);
        if (m_serverSock < 0) {
            std::cerr << "[MjpegServer] Error creating socket\n";
            return false;
        }

        int opt = 1;
        setsockopt(m_serverSock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in serverAddr{};
        serverAddr.sin_family = AF_INET;
        serverAddr.sin_addr.s_addr = INADDR_ANY;
        serverAddr.sin_port = htons(m_port);

        if (bind(m_serverSock, (struct sockaddr*)&serverAddr, sizeof(serverAddr)) < 0) {
            std::cerr << "[MjpegServer] Error binding to port " << m_port << "\n";
            close(m_serverSock);
            m_serverSock = -1;
            return false;
        }

        if (listen(m_serverSock, 15) < 0) {
            std::cerr << "[MjpegServer] Error listening on port " << m_port << "\n";
            close(m_serverSock);
            m_serverSock = -1;
            return false;
        }

        m_running = true;
        m_serverThread = std::thread(&MjpegServer::serverLoop, this);
        std::cout << "[MjpegServer] ADAS AI Studio & Streamer started at http://0.0.0.0:" << m_port << "\n";
        return true;
    }

    void stop() {
        bool wasRunning = m_running.exchange(false);
        if (wasRunning) {
            m_frameCv.notify_all();
            if (m_serverSock >= 0) {
                shutdown(m_serverSock, SHUT_RDWR);
                close(m_serverSock);
                m_serverSock = -1;
            }
            if (m_serverThread.joinable()) {
                m_serverThread.join();
            }
        }
    }

    void setFrame(const cv::Mat& frame, const std::string& telemJson, double fps = 0.0, double dist = -1.0, int speed = 0, int speedLimit = 60) {
        if (frame.empty()) return;
        {
            std::lock_guard<std::mutex> lock(m_statusMtx);
            m_fps = fps;
            m_dist = dist;
            m_speed = speed;
            m_speedLimit = speedLimit;
            m_latestTelemetryJson = telemJson;
            m_lastFrameTime = std::chrono::steady_clock::now();
        }

        // Bỏ qua nén JPEG nếu không có ai đang mở trang web live stream để giải phóng 100% CPU cho AI
        if (!hasClients()) return;

        // Chỉ giới hạn nén nếu tần suất vượt quá 60 FPS (tối thiểu 12ms) để không bao giờ làm rớt frame 30 FPS
        auto now = std::chrono::steady_clock::now();
        auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - m_lastEncodeTime).count();
        if (dt_ms < 12) return;
        m_lastEncodeTime = now;

        cv::Mat encodeMat = frame;
        cv::Mat resizedMat;
        // Giới hạn chiều rộng 640px cho live stream web để đảm bảo nén siêu nhanh và không nghẽn băng thông
        if (frame.cols > 640) {
            int target_w = 640;
            int target_h = static_cast<int>(std::round(frame.rows * (640.0 / frame.cols)));
            if (target_h % 2 != 0) target_h--;
            cv::resize(frame, resizedMat, cv::Size(target_w, target_h), 0, 0, cv::INTER_LINEAR);
            encodeMat = resizedMat;
        }

        std::vector<uchar> encodedBuf;
        // Chất lượng 45: Dung lượng siêu nhẹ (~15KB/frame), cực kỳ mượt mà trên Wi-Fi Pi4
        std::vector<int> params = { cv::IMWRITE_JPEG_QUALITY, 45, cv::IMWRITE_JPEG_OPTIMIZE, 0 };
        if (cv::imencode(".jpg", encodeMat, encodedBuf, params)) {
            {
                std::lock_guard<std::mutex> lock(m_frameMtx);
                m_latestJpeg = std::move(encodedBuf);
                m_cachedTelemetryJson = telemJson;
                m_frameSeq++;
            }
            m_frameCv.notify_all(); // Báo thức ngay lập tức cho thread streaming
        }
    }

    void setFrame(const cv::Mat& frame, double fps = 0.0, double dist = -1.0, int speed = 0, int speedLimit = 60) {
        setFrame(frame, "{}", fps, dist, speed, speedLimit);
    }

private:
    void serverLoop() {
        while (m_running) {
            sockaddr_in clientAddr{};
            socklen_t clientLen = sizeof(clientAddr);
            int clientSock = accept(m_serverSock, (struct sockaddr*)&clientAddr, &clientLen);
            if (clientSock < 0) {
                if (!m_running) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
                continue;
            }

            // 7. Socket timeouts (3s) để chống treo luồng khi client mất mạng đột ngột
            struct timeval tv;
            tv.tv_sec = 3;
            tv.tv_usec = 0;
            setsockopt(clientSock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));
            setsockopt(clientSock, SOL_SOCKET, SO_SNDTIMEO, (const char*)&tv, sizeof(tv));

            // Bật TCP_NODELAY triệt tiêu độ trễ Nagle và tăng SNDBUF lên 512KB để stream mượt mà, không bao giờ nghẽn socket
            int nodelay = 1;
            setsockopt(clientSock, IPPROTO_TCP, TCP_NODELAY, (const char*)&nodelay, sizeof(nodelay));
            int sndBuf = 524288; // 512KB buffer chuẩn cho Wi-Fi stream
            setsockopt(clientSock, SOL_SOCKET, SO_SNDBUF, (const char*)&sndBuf, sizeof(sndBuf));

            std::thread([this, clientSock]() {
                handleClient(clientSock);
                close(clientSock);
            }).detach();
        }
    }

    void handleClient(int clientSock) {
        std::vector<char> headerBuf(4096, 0);
        ssize_t bytesRead = recv(clientSock, headerBuf.data(), headerBuf.size() - 1, 0);
        if (bytesRead <= 0) return;

        std::string request(headerBuf.data(), bytesRead);

        // 1. Phục vụ video stream MJPEG (/stream)
        if (request.find("GET /stream") != std::string::npos) {
            markClientActive();
            m_clientCount++;
            struct StreamClientGuard {
                std::atomic<int>& count;
                ~StreamClientGuard() { count--; }
            } clientGuard{m_clientCount};

            // Kích hoạt TCP_NODELAY để triệt tiêu Nagle algorithm (nguyên nhân gây giật hình 40ms)
            int nodelay = 1;
            setsockopt(clientSock, IPPROTO_TCP, TCP_NODELAY, (char*)&nodelay, sizeof(nodelay));

            int sndBuf = 262144; // 256KB buffer chuẩn để truyền mượt mà không rớt frame
            setsockopt(clientSock, SOL_SOCKET, SO_SNDBUF, (const char*)&sndBuf, sizeof(sndBuf));

            std::string header =
                "HTTP/1.1 200 OK\r\n"
                "Server: ADAS-Pi4-Streamer\r\n"
                "Connection: close\r\n"
                "Cache-Control: no-cache, no-store, must-revalidate, pre-check=0, post-check=0, max-age=0\r\n"
                "Pragma: no-cache\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";

            if (send(clientSock, header.c_str(), header.length(), MSG_NOSIGNAL) <= 0) return;

            uint64_t lastSentSeq = 0;
            while (m_running) {
                std::vector<uchar> jpegData;
                uint64_t currentSeq = 0;
                {
                    std::unique_lock<std::mutex> lock(m_frameMtx);
                    m_frameCv.wait_for(lock, std::chrono::milliseconds(40), [&] {
                        return !m_running || m_frameSeq.load() != lastSentSeq;
                    });
                    if (!m_running) break;
                    if (m_frameSeq.load() == lastSentSeq) {
                        continue;
                    }
                    jpegData = m_latestJpeg;
                    currentSeq = m_frameSeq.load();
                }

                if (!jpegData.empty()) {
                    // Non-blocking poll 0ms: Chỉ gửi khi socket buffer Wi-Fi đã sẵn sàng
                    struct pollfd pfd;
                    pfd.fd = clientSock;
                    pfd.events = POLLOUT;
                    int pret = poll(&pfd, 1, 0);
                    if (pret < 0) break; // Client ngắt kết nối
                    if (pret == 0 || !(pfd.revents & POLLOUT)) {
                        // Buffer Wi-Fi đang bận gửi gói trước -> Bỏ qua frame này mượt mà, KHÔNG cập nhật lastSentSeq
                        continue;
                    }

                    std::string partHeader = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                             std::to_string(jpegData.size()) + "\r\n\r\n";

                    // Gửi toàn bộ frame nguyên vẹn bằng sendAll (chống rách hình / giật hình do partial write)
                    if (!sendAll(clientSock, partHeader.data(), partHeader.size())) break;
                    if (!sendAll(clientSock, jpegData.data(), jpegData.size())) break;
                    if (!sendAll(clientSock, "\r\n", 2)) break;

                    lastSentSeq = currentSeq;
                }
            }
            return;
        }

        // 1.5. API: Snapshot frame đơn (/api/frame.jpg?wait_seq=N) cho GPU Canvas siêu mượt
        if (request.find("GET /api/frame.jpg") != std::string::npos) {
            markClientActive();

            uint64_t waitSeq = 0;
            size_t wsPos = request.find("wait_seq=");
            if (wsPos != std::string::npos) {
                waitSeq = std::strtoull(request.c_str() + wsPos + 9, nullptr, 10);
            }

            std::vector<uchar> data;
            uint64_t seq = 0;
            std::string telem;
            double curFps = 0.0, curDist = -1.0;
            int curSpeed = 0, curLimit = 60;

            {
                std::unique_lock<std::mutex> lock(m_frameMtx);
                if (waitSeq > 0 && m_frameSeq.load() <= waitSeq && m_running) {
                    m_frameCv.wait_for(lock, std::chrono::milliseconds(50), [&] {
                        return !m_running || m_frameSeq.load() > waitSeq;
                    });
                }
                data = m_latestJpeg;
                seq = m_frameSeq.load();
                telem = m_cachedTelemetryJson;
            }

            {
                std::lock_guard<std::mutex> lock(m_statusMtx);
                curFps = m_fps;
                curDist = m_dist;
                curSpeed = m_speed;
                curLimit = m_speedLimit;
            }

            if (data.empty()) {
                sendJson(clientSock, 404, "{\"status\":\"no_frame\"}");
                return;
            }

            int nodelay = 1;
            setsockopt(clientSock, IPPROTO_TCP, TCP_NODELAY, (char*)&nodelay, sizeof(nodelay));

            std::ostringstream resp;
            resp << "HTTP/1.1 200 OK\r\n"
                 << "Content-Type: image/jpeg\r\n"
                 << "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                 << "Access-Control-Allow-Origin: *\r\n"
                 << "Access-Control-Expose-Headers: X-Frame-Seq, X-Frame-Fps, X-Frame-Dist, X-Frame-Speed, X-Frame-Limit, X-Telemetry\r\n"
                 << "X-Frame-Seq: " << seq << "\r\n"
                 << "X-Frame-Fps: " << curFps << "\r\n"
                 << "X-Frame-Dist: " << curDist << "\r\n"
                 << "X-Frame-Speed: " << curSpeed << "\r\n"
                 << "X-Frame-Limit: " << curLimit << "\r\n";
            if (!telem.empty()) {
                resp << "X-Telemetry: " << telem << "\r\n";
            }
            resp << "Connection: close\r\n"
                 << "Content-Length: " << data.size() << "\r\n\r\n";
            std::string h = resp.str();
            send(clientSock, h.c_str(), h.length(), MSG_NOSIGNAL);
            send(clientSock, data.data(), data.size(), MSG_NOSIGNAL);
            return;
        }

        // 1.8. API: Lấy Telemetry JSON trực tiếp (/api/telemetry)
        if (request.find("GET /api/telemetry") != std::string::npos) {
            markClientActive();
            std::string telem;
            {
                std::lock_guard<std::mutex> lock(m_statusMtx);
                telem = m_latestTelemetryJson.empty() ? "{}" : m_latestTelemetryJson;
            }
            sendJson(clientSock, 200, telem);
            return;
        }

        // 2. API: Chuyển đổi nguồn phát (Camera <-> Video test)
        if (request.find("POST /api/source") != std::string::npos) {
            std::string fullReq = request;
            // Đọc thêm body nếu chưa đủ
            size_t clPos = fullReq.find("Content-Length: ");
            if (clPos == std::string::npos) clPos = fullReq.find("content-length: ");
            if (clPos != std::string::npos) {
                long long cl = std::atoll(fullReq.c_str() + clPos + 16);
                size_t headEnd = fullReq.find("\r\n\r\n");
                if (headEnd != std::string::npos) {
                    size_t bodyGot = fullReq.length() - (headEnd + 4);
                    while ((long long)bodyGot < cl) {
                        char buf[512];
                        ssize_t n = recv(clientSock, buf, std::min((long long)sizeof(buf), cl - (long long)bodyGot), 0);
                        if (n <= 0) break;
                        fullReq.append(buf, n);
                        bodyGot += n;
                    }
                }
            }

            std::string targetSource = "camera";
            if (fullReq.find("source=video") != std::string::npos) {
                targetSource = "/tmp/uploaded_test.mp4";
            }

            bool ok = true;
            if (m_onSwitchSource) {
                ok = m_onSwitchSource(targetSource);
            }
            if (ok) {
                setCurrentSource((targetSource == "camera") ? "camera" : "video");
                sendJson(clientSock, 200, "{\"status\":\"ok\",\"source\":\"" + getCurrentSource() + "\"}");
            } else {
                sendJson(clientSock, 409, "{\"status\":\"error\",\"message\":\"Khong the chuyen sang nguon nay\",\"source\":\"" + getCurrentSource() + "\"}");
            }
            return;
        }

        // 3. API: Lấy trạng thái Telemetry JSON (/api/status) kèm frameAgeMs và frames
        if (request.find("GET /api/status") != std::string::npos) {
            markClientActive();
            auto now = std::chrono::steady_clock::now();
            auto ageMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - m_lastFrameTime).count();

            std::ostringstream json;
            json << "{\"source\":\"" << getCurrentSource() << "\","
                 << "\"fps\":" << m_fps << ","
                 << "\"speed\":" << m_speed << ","
                 << "\"dist\":" << m_dist << ","
                 << "\"speedLimit\":" << m_speedLimit << ","
                 << "\"frames\":" << m_frameSeq.load() << ","
                 << "\"frameAgeMs\":" << ageMs << "}";
            sendJson(clientSock, 200, json.str());
            return;
        }

        // 4. API: Upload Video file test AI (/upload) - Safe Atomic Upload
        if (request.find("POST /upload") != std::string::npos) {
            handleVideoUpload(clientSock, request, headerBuf.data(), bytesRead);
            return;
        }

        // 5. Phục vụ Web Dashboard HTML5 Studio
        markClientActive();
        serveDashboardHtml(clientSock);
    }

    void handleVideoUpload(int clientSock, const std::string& initRequest, const char* initBuf, ssize_t initLen) {
        size_t clPos = initRequest.find("Content-Length: ");
        if (clPos == std::string::npos) clPos = initRequest.find("content-length: ");
        if (clPos == std::string::npos) {
            sendJson(clientSock, 400, "{\"status\":\"error\",\"message\":\"Thieu Content-Length header\"}");
            return;
        }
        long long contentLength = std::atoll(initRequest.c_str() + clPos + 16);
        if (contentLength <= 0) {
            sendJson(clientSock, 400, "{\"status\":\"error\",\"message\":\"File video rong (0 bytes)\"}");
            return;
        }

        // 5. Kiểm tra dung lượng trống trên /tmp (tránh tràn RAM tmpfs)
        struct statvfs vfs;
        if (statvfs("/tmp", &vfs) == 0) {
            unsigned long long freeBytes = (unsigned long long)vfs.f_bavail * vfs.f_frsize;
            if ((unsigned long long)contentLength + 5000000ULL > freeBytes) {
                sendJson(clientSock, 507, "{\"status\":\"error\",\"message\":\"Bo nho /tmp khong du cho trong de luu video!\"}");
                return;
            }
        }

        size_t headerEnd = initRequest.find("\r\n\r\n");
        if (headerEnd == std::string::npos) {
            sendJson(clientSock, 400, "{\"status\":\"error\",\"message\":\"HTTP header khong hop le\"}");
            return;
        }
        size_t bodyStartInInit = headerEnd + 4;
        ssize_t bodyBytesInInit = initLen - bodyStartInInit;

        // 2. Ghi ra file tạm, không đè trực tiếp lên file đang phát
        const std::string tempPath = "/tmp/upload_temp.mp4";
        const std::string finalPath = "/tmp/uploaded_test.mp4";

        FILE* fp = fopen(tempPath.c_str(), "wb");
        if (!fp) {
            sendJson(clientSock, 500, "{\"status\":\"error\",\"message\":\"Khong the tao file tren dia\"}");
            return;
        }

        if (bodyBytesInInit > 0) {
            size_t written = fwrite(initBuf + bodyStartInInit, 1, bodyBytesInInit, fp);
            if (written != (size_t)bodyBytesInInit) {
                fclose(fp);
                unlink(tempPath.c_str());
                sendJson(clientSock, 500, "{\"status\":\"error\",\"message\":\"Loi ghi dia ban dau\"}");
                return;
            }
        }

        // Đặt timeout 20s cho socket khi nhận file dung lượng lớn qua Wi-Fi
        struct timeval tvUpload;
        tvUpload.tv_sec = 20;
        tvUpload.tv_usec = 0;
        setsockopt(clientSock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tvUpload, sizeof(tvUpload));

        long long totalReceived = bodyBytesInInit;
        std::vector<char> chunk(65536);
        bool uploadSuccess = true;

        while (totalReceived < contentLength) {
            size_t toRead = std::min((long long)chunk.size(), contentLength - totalReceived);
            ssize_t n = recv(clientSock, chunk.data(), toRead, 0);
            if (n <= 0) {
                uploadSuccess = false; // 1. Bị cắt dở do mất mạng
                break;
            }
            size_t w = fwrite(chunk.data(), 1, n, fp);
            if (w != (size_t)n) {
                uploadSuccess = false;
                break;
            }
            totalReceived += n;
        }

        fflush(fp);
        fsync(fileno(fp));
        fclose(fp);

        // 1. Nếu upload không đủ byte: XÓA FILE TẠM, BÁO LỖI THẬT, KHÔNG CHUYỂN NGUỒN!
        if (!uploadSuccess || totalReceived < contentLength) {
            unlink(tempPath.c_str());
            std::cerr << "[MjpegServer] Upload bi gian doan: nhan " << totalReceived << "/" << contentLength << " bytes\n";
            sendJson(clientSock, 400, "{\"status\":\"error\",\"message\":\"Duong truyen Wi-Fi bi ngat giua chung. Vui long tai lai!\"}");
            return;
        }

        // Rename nguyên tử file tạm thành file chính thức
        rename(tempPath.c_str(), finalPath.c_str());
        std::cout << "[MjpegServer] Da nhan tron ven video: " << finalPath << " (" << totalReceived << " bytes)\n";

        // 3. Gọi switchSource và kiểm tra KẾT QUẢ THẬT từ CameraWorker
        bool switchOk = false;
        if (m_onSwitchSource) {
            switchOk = m_onSwitchSource(finalPath);
        }

        if (switchOk) {
            setCurrentSource("video");
            sendJson(clientSock, 200, "{\"status\":\"ok\",\"message\":\"Upload thanh cong! AI dang chay video test.\",\"source\":\"video\"}");
        } else {
            // Trả về lỗi 409 nếu decoder không đọc được video (sai định dạng, không phải H.264)
            sendJson(clientSock, 409, "{\"status\":\"error\",\"message\":\"Khong mo duoc video! Video phai la chuan MP4 (H.264/AVC). Hay chuyen doi bang ffmpeg!\",\"source\":\"camera\"}");
        }
    }

    void sendJson(int clientSock, int code, const std::string& body) {
        std::string statusText = (code == 200) ? "OK" : (code == 400) ? "Bad Request" : (code == 409) ? "Conflict" : (code == 507) ? "Insufficient Storage" : "Internal Error";
        std::ostringstream resp;
        resp << "HTTP/1.1 " << code << " " << statusText << "\r\n"
             << "Content-Type: application/json; charset=UTF-8\r\n"
             << "Access-Control-Allow-Origin: *\r\n"
             << "Connection: close\r\n"
             << "Content-Length: " << body.length() << "\r\n\r\n"
             << body;
        std::string s = resp.str();
        send(clientSock, s.c_str(), s.length(), MSG_NOSIGNAL);
    }

    static bool sendAll(int sock, const void* data, size_t len) {
        const char* ptr = static_cast<const char*>(data);
        while (len > 0) {
            ssize_t sent = send(sock, ptr, len, MSG_NOSIGNAL);
            if (sent <= 0) {
                if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                return false;
            }
            ptr += sent;
            len -= sent;
        }
        return true;
    }

    void serveDashboardHtml(int clientSock) {
        static const std::string html = R"raw_html(<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>ADAS AI Studio - Openpilot Telemetry Architecture</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { background-color: #0B1118; color: #F1F5F9; font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif; padding: 16px; }
    .header { display: flex; align-items: center; justify-content: space-between; padding: 12px 20px; background: #131E2B; border-radius: 12px; margin-bottom: 16px; border: 1px solid #1E2D3D; }
    .title { font-size: 18px; font-weight: 700; color: #00E5FF; display: flex; align-items: center; gap: 8px; letter-spacing: 0.5px; }
    .mode-badge { padding: 4px 12px; border-radius: 20px; font-size: 12px; font-weight: 600; text-transform: uppercase; }
    .badge-cam { background: rgba(0, 230, 118, 0.15); color: #00E676; border: 1px solid #00E676; }
    .badge-video { background: rgba(0, 229, 255, 0.15); color: #00E5FF; border: 1px solid #00E5FF; }
    .main-grid { display: grid; grid-template-columns: 1fr 340px; gap: 16px; max-width: 1440px; margin: 0 auto; }
    @media(max-width: 960px) { .main-grid { grid-template-columns: 1fr; } }
    .stream-card { background: #000; border-radius: 12px; overflow: hidden; border: 1px solid #1E2D3D; aspect-ratio: 16/9; display: flex; align-items: center; justify-content: center; position: relative; }
    .video-canvas { width: 100%; height: 100%; object-fit: contain; transform: translateZ(0); will-change: transform; image-rendering: -webkit-optimize-contrast; }
    .stream-hud-bar { position: absolute; bottom: 12px; left: 16px; right: 16px; display: flex; align-items: center; justify-content: space-between; pointer-events: none; }
    .stream-pill { background: rgba(11, 17, 24, 0.85); backdrop-filter: blur(8px); border: 1px solid rgba(255, 255, 255, 0.1); padding: 5px 12px; border-radius: 20px; font-size: 12px; font-weight: 600; display: flex; align-items: center; gap: 8px; pointer-events: auto; }
    .stream-pill-dot { width: 8px; height: 8px; border-radius: 50%; background: #00E676; box-shadow: 0 0 8px #00E676; animation: pulse 1.5s infinite; }
    @keyframes pulse { 0% { opacity: 0.4; } 50% { opacity: 1; } 100% { opacity: 0.4; } }
    .btn-fs { background: rgba(19, 30, 43, 0.85); border: 1px solid rgba(255, 255, 255, 0.15); color: #F1F5F9; border-radius: 6px; padding: 5px 10px; font-size: 12px; cursor: pointer; transition: all 0.2s; pointer-events: auto; }
    .btn-fs:hover { background: #00E5FF; color: #000; }
    .side-panel { display: flex; flex-direction: column; gap: 16px; }
    .card { background: #131E2B; border: 1px solid #1E2D3D; border-radius: 12px; padding: 16px; }
    .card h3 { font-size: 14px; font-weight: 600; color: #94A3B8; margin-bottom: 12px; text-transform: uppercase; letter-spacing: 0.5px; }
    .layers-bar { display: flex; align-items: center; gap: 6px; flex-wrap: wrap; margin-top: 10px; }
    .layer-btn { padding: 4px 10px; font-size: 11px; font-weight: 600; border-radius: 14px; border: 1px solid #1E2D3D; background: #0B1118; color: #64748B; cursor: pointer; transition: all 0.2s; }
    .layer-btn.active { background: rgba(0, 229, 255, 0.15); color: #00E5FF; border-color: #00E5FF; }
    .view-mode-bar { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-bottom: 14px; }
    .mode-btn { padding: 8px 10px; border: 1px solid #1E2D3D; border-radius: 8px; font-size: 12px; font-weight: 600; background: #0B1118; color: #94A3B8; cursor: pointer; transition: all 0.2s; text-align: center; }
    .mode-btn.active { background: #00E5FF; color: #000; border-color: #00E5FF; font-weight: 700; }
    .switch-btns { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-bottom: 14px; }
    .btn { padding: 10px 14px; border: none; border-radius: 8px; font-weight: 600; font-size: 13px; cursor: pointer; transition: all 0.2s; display: flex; align-items: center; justify-content: center; gap: 6px; }
    .btn-cam { background: #1E2D3D; color: #94A3B8; }
    .btn-cam.active { background: #00E676; color: #000; }
    .btn-vid { background: #1E2D3D; color: #94A3B8; }
    .btn-vid.active { background: #00E5FF; color: #000; }
    .upload-zone { border: 2px dashed #2A3C4D; border-radius: 10px; padding: 24px 16px; text-align: center; cursor: pointer; transition: all 0.2s; background: rgba(0,0,0,0.2); }
    .upload-zone:hover { border-color: #00E5FF; background: rgba(0, 229, 255, 0.05); }
    .upload-icon { font-size: 32px; margin-bottom: 8px; display: block; }
    .upload-text { font-size: 13px; font-weight: 600; color: #F1F5F9; }
    .upload-sub { font-size: 11px; color: #64748B; margin-top: 4px; }
    .stats-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    .stat-box { background: #0B1118; padding: 10px; border-radius: 8px; border: 1px solid #1E2D3D; text-align: center; }
    .stat-lbl { font-size: 10px; font-weight: 600; color: #64748B; text-transform: uppercase; }
    .stat-val { font-size: 18px; font-weight: 700; color: #F1F5F9; margin-top: 2px; }
    .progress-wrap { margin-top: 12px; display: none; }
    .progress-bar-bg { width: 100%; height: 6px; background: #1E2D3D; border-radius: 3px; overflow: hidden; }
    .progress-bar { width: 0%; height: 100%; background: #00E5FF; transition: width 0.1s; }
    .toast { position: fixed; bottom: 20px; left: 50%; transform: translateX(-50%); padding: 10px 20px; border-radius: 20px; font-size: 13px; font-weight: 600; z-index: 100; display: none; box-shadow: 0 4px 12px rgba(0,0,0,0.5); }
  </style>
</head>
<body>
  <div class="header">
    <div class="title">⚡ ADAS AI PERCEPTION STUDIO <span style="font-size:12px; color:#64748B; font-weight:400;">(OPENPILOT CLIENT GPU ENGINE)</span></div>
    <div id="modeBadge" class="mode-badge badge-cam">🔴 LIVE CAMERA</div>
  </div>
  <div class="main-grid">
    <div>
      <div class="stream-card" id="streamContainer">
        <canvas id="streamCanvas" class="video-canvas" width="640" height="480"></canvas>
        <img id="liveStream" class="video-canvas" style="display:none;" alt="Live Stream">
        <div class="stream-hud-bar">
          <div class="stream-pill">
            <div class="stream-pill-dot"></div>
            <span id="pillMode">⚡ GPU Canvas: Đang khởi tạo...</span>
            <span style="color:#64748B;">|</span>
            <span id="pillLatency">Trễ: ~10ms</span>
          </div>
          <button class="btn-fs" onclick="toggleFullscreen()">⛶ Toàn màn hình</button>
        </div>
      </div>
      <div class="card" style="margin-top:12px; padding:12px 16px;">
        <div style="display:flex; align-items:center; justify-content:space-between; flex-wrap:wrap; gap:8px;">
          <span style="font-size:12px; color:#94A3B8; font-weight:600;">CÔNG NGHỆ HIỂN THỊ:</span>
          <div class="view-mode-bar" style="margin-bottom:0; width:auto; gap:6px;">
            <button id="btnModeCanvas" class="mode-btn active" onclick="setRenderMode('canvas')">⚡ GPU Canvas (Openpilot)</button>
            <button id="btnModeMjpeg" class="mode-btn" onclick="setRenderMode('mjpeg')">📺 MJPEG Live Stream</button>
          </div>
        </div>
        <div class="layers-bar">
          <span style="font-size:11px; color:#64748B; font-weight:700;">LỚP DỮ LIỆU AI:</span>
          <button id="togCarpet" class="layer-btn active" onclick="toggleLayer('carpet')">🛣️ Thảm đường</button>
          <button id="togLanes" class="layer-btn active" onclick="toggleLayer('lanes')">⚡ Vạch làn</button>
          <button id="togLead" class="layer-btn active" onclick="toggleLayer('lead')">🎯 Xe dẫn đầu</button>
          <button id="togVehs" class="layer-btn active" onclick="toggleLayer('vehs')">🚗 Xe xung quanh</button>
          <button id="togHorizon" class="layer-btn active" onclick="toggleLayer('horizon')">🌅 Chân trời & Pitch</button>
          <button id="togRadar" class="layer-btn active" onclick="toggleLayer('radar')">📡 ADAS Radar Mini</button>
        </div>
      </div>
    </div>
    <div class="side-panel">
      <div class="card">
        <h3>🎛️ Nguồn phát dữ liệu</h3>
        <div class="switch-btns">
          <button id="btnCam" class="btn btn-cam active" onclick="switchSource('camera')">📷 Webcam</button>
          <button id="btnVid" class="btn btn-vid" onclick="switchSource('video')">🎬 Video Test</button>
        </div>
        <div class="upload-zone" onclick="document.getElementById('videoFile').click()">
          <span class="upload-icon">📁</span>
          <div class="upload-text">Chọn hoặc thả video test vào đây</div>
          <div class="upload-sub">Chuẩn MP4 (H.264/AVC 640p khuyên dùng)</div>
        </div>
        <input type="file" id="videoFile" accept="video/mp4,video/*" style="display:none;" onchange="uploadVideo(this.files[0])">
        <div id="progWrap" class="progress-wrap">
          <div class="progress-bar-bg"><div id="progBar" class="progress-bar"></div></div>
        </div>
      </div>
      <div class="card">
        <h3>📊 Thông số đồng bộ màn hình xe</h3>
        <div class="stats-grid">
          <div class="stat-box"><div class="stat-lbl">Tốc độ xe</div><div id="valSpeed" class="stat-val">0 km/h</div></div>
          <div class="stat-box"><div class="stat-lbl">Khoảng cách</div><div id="valDist" class="stat-val">--</div></div>
          <div class="stat-box"><div class="stat-lbl">Tốc độ AI</div><div id="valFps" class="stat-val">0.0 FPS</div></div>
          <div class="stat-box"><div class="stat-lbl">Độ lệch tâm</div><div id="valOffset" class="stat-val" style="color:#00E5FF; font-size:16px;">+0.00m</div></div>
        </div>
      </div>
    </div>
  </div>
  <div id="toast" class="toast"></div>
  <script>
    function showToast(msg, isErr=false) {
      const t = document.getElementById('toast');
      t.innerText = msg; t.style.background = isErr ? '#D50000' : '#00E676';
      t.style.color = '#fff'; t.style.display = 'block';
      setTimeout(() => { t.style.display = 'none'; }, 4500);
    }
    function toggleFullscreen() {
      const el = document.getElementById('streamContainer');
      if (!document.fullscreenElement) { el.requestFullscreen().catch(()=>{}); }
      else { document.exitFullscreen().catch(()=>{}); }
    }
    const layers = { carpet: true, lanes: true, lead: true, vehs: true, horizon: true, radar: true };
    function toggleLayer(key) {
      layers[key] = !layers[key];
      const btn = document.getElementById('tog' + key.charAt(0).toUpperCase() + key.slice(1));
      if (btn) btn.className = layers[key] ? 'layer-btn active' : 'layer-btn';
    }
    let currentMode = 'canvas';
    let canvasRunning = false;
    let canvasAbortCtrl = null;
    let lastSeq = 0;
    let renderFrames = 0;
    let lastRenderTime = performance.now();
    const canvas = document.getElementById('streamCanvas');
    const ctx = canvas ? canvas.getContext('2d', { alpha: false, desynchronized: true }) : null;
    const liveImg = document.getElementById('liveStream');

    function updateStats(speed, dist, fps, offset) {
      const sElem = document.getElementById('valSpeed');
      const dElem = document.getElementById('valDist');
      const fElem = document.getElementById('valFps');
      const oElem = document.getElementById('valOffset');
      if (speed !== null && speed !== undefined && sElem) sElem.innerText = speed + ' km/h';
      if (dist !== null && dist !== undefined && dElem) {
        const dNum = parseFloat(dist);
        dElem.innerText = (dNum > 0) ? (dNum.toFixed(1) + ' m') : '--';
      }
      if (fps !== null && fps !== undefined && fElem) {
        const fNum = parseFloat(fps);
        fElem.innerText = fNum.toFixed(1) + ' FPS';
      }
      if (offset && oElem) oElem.innerText = offset;
    }

    function setRenderMode(mode) {
      currentMode = mode;
      const btnC = document.getElementById('btnModeCanvas');
      const btnM = document.getElementById('btnModeMjpeg');
      const pill = document.getElementById('pillMode');
      if (mode === 'canvas') {
        btnC.className = 'mode-btn active';
        btnM.className = 'mode-btn';
        canvas.style.display = 'block';
        liveImg.style.display = 'none';
        liveImg.src = '';
        pill.innerText = '⚡ GPU Canvas: Siêu mượt';
        startCanvasLoop();
      } else {
        btnM.className = 'mode-btn active';
        btnC.className = 'mode-btn';
        stopCanvasLoop();
        canvas.style.display = 'none';
        liveImg.style.display = 'block';
        liveImg.src = '/stream?t=' + Date.now();
        pill.innerText = '📺 MJPEG: Trực tiếp';
      }
    }

    function drawClientOverlay(ctx, telem, W, H) {
      if (!telem) return;
      const refW = (telem.imgW && telem.imgW > 0) ? telem.imgW : W;
      const refH = (telem.imgH && telem.imgH > 0) ? telem.imgH : H;
      const sx = W / refW;
      const sy = H / refH;

      // 1. Thảm đường (Drivable Carpet / Ribbon)
      if (layers.carpet && telem.poly && telem.poly.length >= 3) {
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(telem.poly[0][0] * sx, telem.poly[0][1] * sy);
        for (let i = 1; i < telem.poly.length; i++) {
          ctx.lineTo(telem.poly[i][0] * sx, telem.poly[i][1] * sy);
        }
        ctx.closePath();
        const hzY = (telem.hzY || 240) * sy;
        const grad = ctx.createLinearGradient(0, hzY, 0, H);
        if (telem.alert === 2) {
          grad.addColorStop(0, 'rgba(255, 23, 68, 0.15)');
          grad.addColorStop(1, 'rgba(255, 23, 68, 0.45)');
        } else if (telem.alert === 1) {
          grad.addColorStop(0, 'rgba(255, 145, 0, 0.15)');
          grad.addColorStop(1, 'rgba(255, 145, 0, 0.40)');
        } else {
          grad.addColorStop(0, 'rgba(0, 229, 255, 0.12)');
          grad.addColorStop(1, 'rgba(0, 230, 118, 0.38)');
        }
        ctx.fillStyle = grad;
        ctx.fill();
        ctx.restore();
      }

      // 2. Vạch làn (Lane boundaries)
      if (layers.lanes) {
        const laneCol = (telem.alert === 2) ? '#FF1744' : (telem.alert === 1 ? '#FF9100' : '#00E5FF');
        function drawLane(pts) {
          if (!pts || pts.length < 2) return;
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(pts[0][0] * sx, pts[0][1] * sy);
          for (let i = 1; i < pts.length; i++) {
            ctx.lineTo(pts[i][0] * sx, pts[i][1] * sy);
          }
          ctx.strokeStyle = laneCol;
          ctx.lineWidth = 3.5;
          ctx.lineCap = 'round';
          ctx.shadowColor = laneCol;
          ctx.shadowBlur = 8;
          ctx.stroke();
          ctx.restore();
        }
        drawLane(telem.leftLane);
        drawLane(telem.rightLane);
      }

      // 3. Đường chân trời & Góc Pitch
      if (layers.horizon && telem.hzY) {
        const hy = telem.hzY * sy;
        const vx = (telem.vpX || 320) * sx;
        ctx.save();
        ctx.setLineDash([12, 8]);
        ctx.strokeStyle = 'rgba(0, 229, 255, 0.55)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(0, hy); ctx.lineTo(vx - 22, hy);
        ctx.moveTo(vx + 22, hy); ctx.lineTo(W, hy);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.strokeStyle = '#00E5FF';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(vx, hy, 7, 0, Math.PI * 2);
        ctx.moveTo(vx - 12, hy); ctx.lineTo(vx + 12, hy);
        ctx.moveTo(vx, hy - 12); ctx.lineTo(vx + 12, hy);
        ctx.stroke();
        ctx.fillStyle = '#00E5FF';
        ctx.font = '10px monospace';
        const pDeg = (telem.pitch !== undefined) ? ((telem.pitch >= 0 ? '+' : '') + Number(telem.pitch).toFixed(1) + '°') : '0.0°';
        ctx.fillText('HORIZON ' + Math.round(hy) + 'px | PITCH ' + pDeg, vx + 14, hy - 6);
        ctx.restore();
      }

      // 4. Phương tiện xung quanh
      if (layers.vehs && telem.vehs) {
        telem.vehs.forEach(v => {
          const vx = v.box[0] * sx, vy = v.box[1] * sy, vw = v.box[2] * sx, vh = v.box[3] * sy;
          const vCol = v.cutIn ? '#FF9100' : (v.pos === 'IN_LANE' ? '#00E5FF' : '#7C4DFF');
          ctx.save();
          ctx.strokeStyle = vCol;
          ctx.lineWidth = v.cutIn ? 2.5 : 1.5;
          ctx.strokeRect(vx, vy, vw, vh);
          ctx.fillStyle = '#FFEB3B';
          ctx.beginPath();
          ctx.arc(vx + vw / 2, vy + vh, 3, 0, Math.PI * 2);
          ctx.fill();
          const tag = (v.cutIn ? '⚠️ TẠT ĐẦU #' : '#') + v.id + ' ' + Number(v.dist).toFixed(1) + 'm';
          ctx.font = '10px -apple-system, sans-serif';
          const tw = ctx.measureText(tag).width;
          ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
          ctx.fillRect(vx, Math.max(0, vy - 16), tw + 8, 16);
          ctx.fillStyle = '#F1F5F9';
          ctx.fillText(tag, vx + 4, Math.max(12, vy - 4));
          ctx.restore();
        });
      }

      // 5. Xe dẫn đầu (Lead Vehicle Target Lock)
      if (layers.lead && telem.leadBox) {
        const lx = telem.leadBox[0] * sx, ly = telem.leadBox[1] * sy, lw = telem.leadBox[2] * sx, lh = telem.leadBox[3] * sy;
        const lCol = (telem.threat === 2) ? '#FF1744' : (telem.threat === 1 ? '#FF9100' : '#00E676');
        ctx.save();
        const egoX = W / 2, egoY = H;
        const leadGroundX = lx + lw / 2, leadGroundY = ly + lh;
        const beamGrad = ctx.createLinearGradient(egoX, egoY, leadGroundX, leadGroundY);
        beamGrad.addColorStop(0, 'rgba(0, 229, 255, 0.05)');
        beamGrad.addColorStop(1, lCol);
        ctx.strokeStyle = beamGrad;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(egoX, egoY);
        ctx.lineTo(leadGroundX, leadGroundY);
        ctx.stroke();

        ctx.strokeStyle = lCol;
        ctx.lineWidth = 3.5;
        ctx.shadowColor = lCol;
        ctx.shadowBlur = 10;
        const cLen = Math.min(20, Math.max(8, lw / 4));
        ctx.beginPath();
        ctx.moveTo(lx, ly + cLen); ctx.lineTo(lx, ly); ctx.lineTo(lx + cLen, ly);
        ctx.moveTo(lx + lw - cLen, ly); ctx.lineTo(lx + lw, ly); ctx.lineTo(lx + lw, ly + cLen);
        ctx.moveTo(lx, ly + lh - cLen); ctx.lineTo(lx, ly + lh); ctx.lineTo(lx + cLen, ly + lh);
        ctx.moveTo(lx + lw - cLen, ly + lh); ctx.lineTo(lx + lw, ly + lh); ctx.lineTo(lx + lw, ly + lh - cLen);
        ctx.stroke();
        ctx.shadowBlur = 0;

        ctx.fillStyle = '#FFEB3B';
        ctx.beginPath();
        ctx.arc(leadGroundX, leadGroundY, 4, 0, Math.PI * 2);
        ctx.fill();

        const leadLabel = '🎯 LEAD #' + telem.leadTrackId + '  ' + (telem.dist > 0 ? Number(telem.dist).toFixed(1) + 'm' : '--') + (telem.leadTtc && telem.leadTtc !== '--' ? ' | TTC ' + telem.leadTtc : '');
        ctx.font = 'bold 11px -apple-system, sans-serif';
        const ltw = ctx.measureText(leadLabel).width;
        const badgeY = Math.max(22, ly - 8);
        ctx.fillStyle = (telem.threat === 2) ? 'rgba(213, 0, 0, 0.9)' : (telem.threat === 1 ? 'rgba(255, 145, 0, 0.9)' : 'rgba(0, 180, 80, 0.9)');
        ctx.beginPath();
        if (ctx.roundRect) ctx.roundRect(lx, badgeY - 18, ltw + 14, 20, 4);
        else ctx.rect(lx, badgeY - 18, ltw + 14, 20);
        ctx.fill();
        ctx.fillStyle = '#FFFFFF';
        ctx.fillText(leadLabel, lx + 7, badgeY - 4);
        ctx.restore();
      }

      // 6. ADAS Radar Mini Card (Góc trên bên phải)
      if (layers.radar) {
        ctx.save();
        const rw = 220, rh = 72;
        const rx = W - rw - 14, ry = 14;
        ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
        ctx.strokeStyle = 'rgba(0, 229, 255, 0.4)';
        ctx.lineWidth = 1;
        if (ctx.roundRect) {
          ctx.beginPath(); ctx.roundRect(rx, ry, rw, rh, 8); ctx.fill(); ctx.stroke();
        } else {
          ctx.fillRect(rx, ry, rw, rh); ctx.strokeRect(rx, ry, rw, rh);
        }
        ctx.fillStyle = '#00E5FF';
        ctx.font = 'bold 11px -apple-system, sans-serif';
        ctx.fillText('📡 ADAS TELEMETRY RADAR', rx + 10, ry + 18);
        ctx.fillStyle = '#94A3B8';
        ctx.font = '10px -apple-system, sans-serif';
        ctx.fillText('Lệch làn: ' + (telem.offset || '+0.00m'), rx + 10, ry + 36);
        ctx.fillText('Trạng thái: ' + (telem.lane || 'SAFE'), rx + 10, ry + 52);
        const stCol = (telem.threat === 2) ? '#FF1744' : (telem.threat === 1 ? '#FF9100' : '#00E676');
        ctx.fillStyle = stCol;
        ctx.beginPath();
        ctx.arc(rx + rw - 20, ry + rh / 2, 8, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }

    async function startCanvasLoop() {
      if (canvasRunning) return;
      canvasRunning = true;
      canvasAbortCtrl = new AbortController();
      let inFlight = false;
      async function step() {
        if (!canvasRunning) return;
        if (inFlight) return;
        inFlight = true;
        const tStart = performance.now();
        try {
          const res = await fetch('/api/frame.jpg?wait_seq=' + lastSeq, { signal: canvasAbortCtrl.signal });
          if (res.ok) {
            const sSeq = res.headers.get('X-Frame-Seq');
            if (sSeq) lastSeq = parseInt(sSeq, 10);
            const sFps = res.headers.get('X-Frame-Fps');
            const sDist = res.headers.get('X-Frame-Dist');
            const sSpeed = res.headers.get('X-Frame-Speed');
            let telem = null;
            const telemHeader = res.headers.get('X-Telemetry');
            if (telemHeader) {
              try { telem = JSON.parse(telemHeader); } catch(e) {}
            }
            if (telem) {
              updateStats(telem.speed, telem.dist, telem.fps, telem.offset);
            } else if (sFps) {
              updateStats(sSpeed, sDist, sFps, null);
            }
            const blob = await res.blob();
            const bmp = await createImageBitmap(blob);
            requestAnimationFrame(() => {
              if (canvas.width !== bmp.width || canvas.height !== bmp.height) {
                canvas.width = bmp.width;
                canvas.height = bmp.height;
              }
              ctx.clearRect(0, 0, canvas.width, canvas.height);
              ctx.drawImage(bmp, 0, 0, canvas.width, canvas.height);
              bmp.close();
              if (telem) {
                drawClientOverlay(ctx, telem, canvas.width, canvas.height);
              }
              const lat = Math.round(performance.now() - tStart);
              const pLat = document.getElementById('pillLatency');
              if (pLat) pLat.innerText = 'Trễ: ~' + lat + 'ms';
              renderFrames++;
              const now = performance.now();
              if (now - lastRenderTime >= 1000) {
                const rFps = Math.round((renderFrames * 1000) / (now - lastRenderTime));
                renderFrames = 0;
                lastRenderTime = now;
                const pill = document.getElementById('pillMode');
                if (pill && currentMode === 'canvas') pill.innerText = '⚡ GPU Canvas: ' + rFps + ' FPS';
              }
            });
          }
        } catch(e) {
        } finally {
          inFlight = false;
          if (canvasRunning) {
            setTimeout(step, 4);
          }
        }
      }
      step();
    }

    function stopCanvasLoop() {
      canvasRunning = false;
      if (canvasAbortCtrl) { canvasAbortCtrl.abort(); canvasAbortCtrl = null; }
    }
    function refreshStream() {
      if (currentMode === 'canvas') {
        lastSeq = 0;
      } else if (liveImg) {
        liveImg.src = '';
        setTimeout(() => { liveImg.src = '/stream?t=' + Date.now(); }, 150);
      }
    }
    function switchSource(src) {
      showToast('⏳ Đang chuyển nguồn phát...');
      fetch('/api/source', { method: 'POST', body: 'source=' + src })
        .then(r => r.json())
        .then(d => {
          if(d.status === 'ok') {
            updateSourceUI(d.source);
            refreshStream();
            showToast('✅ Đã kích hoạt nguồn: ' + (d.source === 'camera' ? 'Webcam' : 'Video Test'));
          } else {
            showToast(d.message || 'Lỗi chuyển nguồn', true);
          }
        }).catch(()=>showToast('Lỗi kết nối tới Pi 4', true));
    }
    function updateSourceUI(source) {
      const isCam = (source === 'camera');
      document.getElementById('btnCam').className = isCam ? 'btn btn-cam active' : 'btn btn-cam';
      document.getElementById('btnVid').className = isCam ? 'btn btn-vid' : 'btn btn-vid active';
      const b = document.getElementById('modeBadge');
      if (isCam) {
        b.className = 'mode-badge badge-cam'; b.innerText = '🔴 LIVE CAMERA';
      } else {
        b.className = 'mode-badge badge-video'; b.innerText = '🎬 VIDEO TEST AI (LOOP)';
      }
    }
    function uploadVideo(file) {
      if (!file) return;
      showToast('⏳ Đang tải video lên Pi 4...');
      const wrap = document.getElementById('progWrap');
      const bar = document.getElementById('progBar');
      wrap.style.display = 'block'; bar.style.width = '0%';
      const xhr = new XMLHttpRequest();
      xhr.open('POST', '/upload', true);
      xhr.setRequestHeader('Content-Type', 'application/octet-stream');
      xhr.upload.onprogress = function(e) {
        if (e.lengthComputable) {
          bar.style.width = Math.round((e.loaded / e.total) * 100) + '%';
        }
      };
      xhr.onload = function() {
        wrap.style.display = 'none';
        try {
          const res = JSON.parse(xhr.responseText);
          if (xhr.status === 200 && res.status === 'ok') {
            showToast('✅ ' + res.message);
            updateSourceUI('video');
            refreshStream();
          } else {
            showToast('❌ ' + (res.message || 'Lỗi tải video'), true);
          }
        } catch(e) {
          showToast('❌ Lỗi phản hồi từ server: ' + xhr.status, true);
        }
      };
      xhr.onerror = function() { wrap.style.display = 'none'; showToast('❌ Mất kết nối tới Pi 4', true); };
      xhr.send(file);
    }
    const dropZone = document.querySelector('.upload-zone');
    if (dropZone) {
      dropZone.addEventListener('dragover', (e) => { e.preventDefault(); dropZone.style.borderColor = '#00E5FF'; });
      dropZone.addEventListener('dragleave', (e) => { e.preventDefault(); dropZone.style.borderColor = '#2A3C4D'; });
      dropZone.addEventListener('drop', (e) => {
        e.preventDefault();
        dropZone.style.borderColor = '#2A3C4D';
        if (e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files.length > 0) {
          uploadVideo(e.dataTransfer.files[0]);
        }
      });
    }
    if (liveImg) {
      liveImg.onerror = function() { setTimeout(refreshStream, 1500); };
    }
    let lastSource = '';
    setInterval(() => {
      fetch('/api/status').then(r => r.json()).then(d => {
        if (currentMode !== 'canvas') {
          updateStats(d.speed, d.dist, d.fps, null);
        }
        if (d.source && d.source !== lastSource) {
          lastSource = d.source;
          updateSourceUI(d.source);
        }
      }).catch(()=>{});
    }, 1000);
    startCanvasLoop();
  </script>
</body>
</html>)raw_html";

        std::ostringstream response;
        response << "HTTP/1.1 200 OK\r\n"
                 << "Content-Type: text/html; charset=UTF-8\r\n"
                 << "Content-Length: " << html.length() << "\r\n"
                 << "Connection: close\r\n\r\n"
                 << html;

        std::string resStr = response.str();
        send(clientSock, resStr.c_str(), resStr.length(), MSG_NOSIGNAL);
    }

    int m_port;
    int m_serverSock;
    std::atomic<bool> m_running;
    std::thread m_serverThread;

    std::mutex m_frameMtx;
    std::condition_variable m_frameCv;
    std::vector<uchar> m_latestJpeg;
    double m_fps;
    double m_dist;
    int m_speed;
    int m_speedLimit;
    std::atomic<uint64_t> m_frameSeq;
    std::chrono::steady_clock::time_point m_lastFrameTime;
    std::chrono::steady_clock::time_point m_lastEncodeTime;

    std::mutex m_statusMtx;
    std::string m_latestTelemetryJson;
    std::string m_cachedTelemetryJson;
    std::string m_currentSource;
    SwitchSourceFn m_onSwitchSource;
    std::atomic<int> m_clientCount{0};
    std::atomic<int64_t> m_lastClientActiveMs{0};
};

#endif // MJPEGSERVER_HPP
