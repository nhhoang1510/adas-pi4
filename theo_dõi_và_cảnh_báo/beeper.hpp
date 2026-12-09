#pragma once
// =============================================================================
// Beeper — warning tones through ALSA ("default" device, e.g. the Pi's 3.5 mm jack).
//
//   forward collision (threat 2)   fast beeps, 1900 Hz, 120 ms on / 80 ms off, while it lasts
//   lane departure (level 2)       two short 1200 Hz beeps, again every 1.6 s while it lasts
//   caution (threat 1)             one 880 Hz beep when it begins
// Collision outranks lane departure, which outranks caution.
//
// libasound is loaded at run time (dlopen): no build dependency, and a system without it or
// without a sound card (the Pi image today: dtparam=audio=off) simply stays silent - the
// device is tried again every 10 s. ADAS_SOUND=0 disables, ADAS_SOUND_DEV names another
// device, ADAS_SOUND_VOL (0..100, default 60) sets the level, ADAS_SOUND_TEST=1 plays the
// three patterns once at start.
// =============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <dlfcn.h>
#include <pthread.h>

class Beeper {
public:
    ~Beeper() { stop(); }

    void start() {
        const char* e = getenv("ADAS_SOUND");
        if ((e && e[0] == '0') || m_thread.joinable()) return;
        if (const char* v = getenv("ADAS_SOUND_VOL")) m_vol = std::min(100, std::max(0, atoi(v))) / 100.0;
        if (const char* d = getenv("ADAS_SOUND_DEV")) m_dev = d;
        const char* t = getenv("ADAS_SOUND_TEST");
        m_test = t && t[0] == '1';
        m_stop = false;
        m_thread = std::thread([this] { pthread_setname_np(pthread_self(), "adas-beep"); loop(); });
    }
    void stop() {
        { std::lock_guard<std::mutex> lk(m_mtx); m_stop = true; }
        m_cv.notify_all();
        if (m_thread.joinable()) m_thread.join();
    }
    /** Any thread. threat 0..2 (forward collision), laneLevel 2 = departure, muted = no tone. */
    void set(int threat, int laneLevel, bool muted) {
        const int want = muted ? 0 : threat >= 2 ? 3 : laneLevel >= 2 ? 2 : threat == 1 ? 1 : 0;
        std::lock_guard<std::mutex> lk(m_mtx);
        if (want == m_want) return;
        m_want = want;
        m_cv.notify_all();
    }
    bool deviceOk() const { return m_devOk.load(); }

private:
    // --- libasound, resolved at run time ---------------------------------------------------
    struct Alsa {
        void* lib = nullptr;
        int (*open)(void**, const char*, int, int) = nullptr;
        int (*set_params)(void*, int, int, unsigned, unsigned, int, unsigned) = nullptr;
        long (*writei)(void*, const void*, unsigned long) = nullptr;
        int (*recover)(void*, int, int) = nullptr;
        int (*drain)(void*) = nullptr;
        int (*prepare)(void*) = nullptr;
        int (*close)(void*) = nullptr;
        bool load() {
            if (lib) return true;
            lib = dlopen("libasound.so.2", RTLD_NOW);
            if (!lib) return false;
            open = reinterpret_cast<decltype(open)>(dlsym(lib, "snd_pcm_open"));
            set_params = reinterpret_cast<decltype(set_params)>(dlsym(lib, "snd_pcm_set_params"));
            writei = reinterpret_cast<decltype(writei)>(dlsym(lib, "snd_pcm_writei"));
            recover = reinterpret_cast<decltype(recover)>(dlsym(lib, "snd_pcm_recover"));
            drain = reinterpret_cast<decltype(drain)>(dlsym(lib, "snd_pcm_drain"));
            prepare = reinterpret_cast<decltype(prepare)>(dlsym(lib, "snd_pcm_prepare"));
            close = reinterpret_cast<decltype(close)>(dlsym(lib, "snd_pcm_close"));
            return open && set_params && writei && recover && drain && prepare && close;
        }
    };
    static constexpr int RATE = 22050;

    bool openDevice() {
        using clock = std::chrono::steady_clock;
        if (m_pcm) return true;
        const auto now = clock::now();
        if (m_tried && now - m_lastTry < std::chrono::seconds(10)) return false;
        m_tried = true; m_lastTry = now;
        if (!m_alsa.load()) { if (!m_said) std::printf("[Sound] khong co libasound -> khong co am thanh\n"); m_said = true; return false; }
        void* h = nullptr;
        // SND_PCM_STREAM_PLAYBACK 0; SND_PCM_FORMAT_S16_LE 2; SND_PCM_ACCESS_RW_INTERLEAVED 3; 1 channel, soft resample, 60 ms
        if (m_alsa.open(&h, m_dev.c_str(), 0, 0) < 0 || m_alsa.set_params(h, 2, 3, 1, RATE, 1, 60000) < 0) {
            if (h) m_alsa.close(h);
            if (!m_said) std::printf("[Sound] khong mo duoc thiet bi am thanh '%s' -> im lang (thu lai moi 10 s)\n", m_dev.c_str());
            m_said = true;
            return false;
        }
        m_pcm = h; m_devOk = true; m_said = false;
        std::printf("[Sound] thiet bi am thanh '%s' san sang\n", m_dev.c_str());
        return true;
    }
    /** One tone of `ms` (freq 0 = silence), 4 ms fades so it does not click. False = device lost. */
    bool play(double freq, int ms) {
        const int n = RATE * ms / 1000, fade = RATE * 4 / 1000;
        m_buf.resize(size_t(n));
        for (int i = 0; i < n; ++i) {
            const double env = std::min(1.0, std::min(i, n - 1 - i) / double(fade));
            m_buf[size_t(i)] = freq > 0 ? int16_t(32000.0 * m_vol * env * std::sin(2.0 * M_PI * freq * i / RATE)) : int16_t(0);
        }
        int done = 0;
        while (done < n) {
            long r = m_alsa.writei(m_pcm, m_buf.data() + done, static_cast<unsigned long>(n - done));
            if (r < 0) r = m_alsa.recover(m_pcm, int(r), 1);
            if (r < 0) { m_alsa.close(m_pcm); m_pcm = nullptr; m_devOk = false; return false; }
            done += int(r);
        }
        return true;
    }
    /** wait `ms` or until the wanted pattern changes / stop; true = changed */
    bool waitChange(std::unique_lock<std::mutex>& lk, int ms, int cur) {
        return m_cv.wait_for(lk, std::chrono::milliseconds(ms), [&] { return m_stop || m_want != cur; });
    }
    void loop() {
        if (m_test && openDevice()) {
            play(880, 180); play(0, 400);
            play(1200, 90); play(0, 70); play(1200, 90); play(0, 400);
            for (int i = 0; i < 4; ++i) { play(1900, 120); play(0, 80); }
            m_alsa.drain(m_pcm); m_alsa.prepare(m_pcm);
        }
        std::unique_lock<std::mutex> lk(m_mtx);
        int last = 0;
        for (;;) {
            m_cv.wait(lk, [&] { return m_stop || m_want != 0; });
            if (m_stop) break;
            const int cur = m_want;
            lk.unlock();
            const auto t0 = std::chrono::steady_clock::now();
            const bool dev = openDevice();
            if (dev) {
                if (cur == 3) { play(1900, 120); play(0, 80); }
                else if (cur == 2) { play(1200, 90); play(0, 70); play(1200, 90); play(0, 60); }
                else if (cur == 1 && last != 1) { play(880, 180); play(0, 60); }
                if (m_pcm && cur != 3) { m_alsa.drain(m_pcm); m_alsa.prepare(m_pcm); }
            }
            last = cur;
            lk.lock();
            if (cur == 3 && dev) {
                // collision: beep after beep. Paced by the clock as well, not only by the device
                // taking the samples (a device that swallows them at once must not spin here).
                m_cv.wait_until(lk, t0 + std::chrono::milliseconds(200), [&] { return m_stop || m_want != cur; });
                continue;
            }
            // lane departure repeats every 1.6 s; caution is said once; no device: just wait for a change
            if (!waitChange(lk, cur == 2 && dev ? 1300 : 3600 * 1000, cur) && cur == 2) continue;
            if (m_want == 0) last = 0;
        }
        lk.unlock();
        if (m_pcm) { m_alsa.close(m_pcm); m_pcm = nullptr; }
    }

    std::thread m_thread;
    std::mutex m_mtx;
    std::condition_variable m_cv;
    int m_want = 0;                    // 0 none, 1 caution, 2 lane departure, 3 collision
    bool m_stop = false, m_test = false;
    double m_vol = 0.6;
    std::string m_dev = "default";
    Alsa m_alsa;
    void* m_pcm = nullptr;
    bool m_tried = false, m_said = false;
    std::chrono::steady_clock::time_point m_lastTry;
    std::atomic<bool> m_devOk{false};
    std::vector<int16_t> m_buf;
};
