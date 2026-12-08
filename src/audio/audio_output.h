#pragma once

#include "app/app_errors.h"

#include <psp2/types.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace audio {

// A Vita process owns exactly one BGM port, so two independent streams need
// different output profiles. Media keeps the BGM profile that already works;
// short guidance prompts use the voice profile. Both accept 16 kHz and 48 kHz.
enum class PortProfile {
    Background,
    Voice,
};

class Output {
public:
    static constexpr int MAX_VOLUME = 32768;

    // bufferMs is the jitter buffer: playback starts once that much audio is
    // queued and restarts after an underrun, so a network stall shorter than
    // bufferMs is inaudible. The queue holds twice that before dropping.
    Output(
        uint32_t sampleRate,
        uint8_t channels,
        uint32_t bufferMs,
        PortProfile profile = PortProfile::Background)
        : sampleRate_(sampleRate),
          channels_(channels),
          bufferMs_(bufferMs),
          profile_(profile),
          queue_(static_cast<size_t>(sampleRate) * channels * bufferMs * 2u / 1000u) {}
    ~Output();

    Output(const Output&) = delete;
    Output& operator=(const Output&) = delete;

    bool pushPcm16(const int16_t* samples, size_t sampleCount);

    void close();
    void setVolume(int volume) { __atomic_store_n(&volume_, volume, __ATOMIC_RELEASE); }

    int lastError() const { return __atomic_load_n(&lastError_, __ATOMIC_ACQUIRE); }
    app::AppError lastAppError() const
    {
        return static_cast<app::AppError>(__atomic_load_n(&lastAppError_, __ATOMIC_ACQUIRE));
    }
    const char* lastErrorName() const { return app::appErrorName(lastAppError()); }
    uint32_t underruns() const { return __atomic_load_n(&underruns_, __ATOMIC_ACQUIRE); }
    uint32_t overflows() const { return __atomic_load_n(&overflows_, __ATOMIC_ACQUIRE); }
    uint32_t queuedMs() const
    {
        return static_cast<uint32_t>(__atomic_load_n(&queueSamples_, __ATOMIC_ACQUIRE) * 1000ull /
                                     (static_cast<uint64_t>(sampleRate_) * channels_));
    }

private:
    void setError(app::AppError error, int detail);

    static int threadEntry(SceSize args, void* argp);

    bool ensureWorker();
    bool ensurePort();
    void releaseSyncObjects();
    void applyVolume();
    bool popFrame(std::vector<int16_t>& output);
    void run();

    int port_ = -1;
    const uint32_t sampleRate_;
    const uint8_t channels_;
    const uint32_t bufferMs_;
    const PortProfile profile_;
    std::vector<int16_t> queue_;
    bool buffering_ = true;
    uint32_t underruns_ = 0;
    uint32_t overflows_ = 0;
    volatile int volume_ = MAX_VOLUME;
    int appliedVolume_ = -1;
    size_t queueRead_ = 0;
    size_t queueWrite_ = 0;
    size_t queueSamples_ = 0;
    SceUID thread_ = -1;
    SceUID mutex_ = -1;
    SceUID dataReady_ = -1;
    uint32_t running_ = 0;
    volatile int lastError_ = 0;
    volatile int lastAppError_ = 0;
};

} // namespace audio
