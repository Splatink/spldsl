#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

struct pw_thread_loop;
struct pw_stream;

namespace spldsl::host {

// Native PipeWire full-duplex audio backend (48 kHz mono S16_LE).
// Streams are connected only while a call is active so the microphone is not
// held open when idle and routing follows WirePlumber defaults cleanly.
class PipeWireAudio {
public:
    static constexpr uint32_t kSampleRate = 48000;
    static constexpr size_t kJitterTargetSamples = 3840; // 80 ms @ 48 kHz
    static constexpr size_t kMaxBufferSamples = 48000;   // 1 s cap

    PipeWireAudio() = default;
    ~PipeWireAudio();

    PipeWireAudio(const PipeWireAudio&) = delete;
    PipeWireAudio& operator=(const PipeWireAudio&) = delete;

    bool init(const std::string& input_target = "",
              const std::string& output_target = "",
              std::string* err = nullptr);
    void shutdown();

    bool start_call(std::string* err = nullptr);
    void stop_call();
    bool is_active() const { return active_; }

    // Non-blocking PCM queues (48 kHz mono int16_t).
    bool pop_tx_pcm(size_t count, std::vector<int16_t>& out);
    void push_rx_pcm(const std::vector<int16_t>& pcm);

    // Smoothed linear audio levels [0.0 .. 1.0] for UI meters.
    float tx_level() const { return tx_level_.load(); }
    float rx_level() const { return rx_level_.load(); }

    // Internal PipeWire callbacks.
    void on_capture_process();
    void on_playback_process();

private:
    pw_thread_loop* loop_ = nullptr;
    pw_stream* capture_ = nullptr;
    pw_stream* playback_ = nullptr;
    std::string input_target_;
    std::string output_target_;
    bool active_ = false;

    std::mutex mu_;
    std::deque<int16_t> tx_pcm_;
    std::deque<int16_t> rx_pcm_;
    bool rx_primed_ = false;
    std::atomic<float> tx_level_{0.0f};
    std::atomic<float> rx_level_{0.0f};
};

} // namespace spldsl::host
