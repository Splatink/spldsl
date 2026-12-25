#include "audio/pw_audio.hpp"

#include <algorithm>
#include <cstring>

#include <pipewire/pipewire.h>
#include <spa/param/audio/format-utils.h>

namespace spldsl::host {

namespace {

void capture_process_cb(void* userdata) {
    static_cast<PipeWireAudio*>(userdata)->on_capture_process();
}

void playback_process_cb(void* userdata) {
    static_cast<PipeWireAudio*>(userdata)->on_playback_process();
}

const struct pw_stream_events kCaptureEvents = [] {
    pw_stream_events e{};
    e.version = PW_VERSION_STREAM_EVENTS;
    e.process = capture_process_cb;
    return e;
}();

const struct pw_stream_events kPlaybackEvents = [] {
    pw_stream_events e{};
    e.version = PW_VERSION_STREAM_EVENTS;
    e.process = playback_process_cb;
    return e;
}();

} // namespace

PipeWireAudio::~PipeWireAudio() {
    shutdown();
}

bool PipeWireAudio::init(const std::string& input_target,
                         const std::string& output_target,
                         std::string* err) {
    shutdown();
    input_target_ = input_target;
    output_target_ = output_target;

    int argc = 0;
    char** argv = nullptr;
    pw_init(&argc, &argv);

    loop_ = pw_thread_loop_new("spldsl-audio", nullptr);
    if (!loop_) {
        if (err) *err = "pw_thread_loop_new failed";
        return false;
    }
    if (pw_thread_loop_start(loop_) < 0) {
        if (err) *err = "pw_thread_loop_start failed";
        pw_thread_loop_destroy(loop_);
        loop_ = nullptr;
        return false;
    }
    return true;
}

void PipeWireAudio::shutdown() {
    stop_call();
    if (loop_) {
        pw_thread_loop_stop(loop_);
        pw_thread_loop_destroy(loop_);
        loop_ = nullptr;
    }
}

bool PipeWireAudio::start_call(std::string* err) {
    if (!loop_) {
        if (err) *err = "PipeWire loop not initialized";
        return false;
    }
    if (active_) return true;

    {
        std::lock_guard<std::mutex> lk(mu_);
        tx_pcm_.clear();
        rx_pcm_.clear();
        rx_primed_ = false;
    }

    pw_thread_loop_lock(loop_);

    struct spa_audio_info_raw info{};
    info.format = SPA_AUDIO_FORMAT_S16;
    info.rate = kSampleRate;
    info.channels = 1;

    uint8_t param_buf_cap[256];
    struct spa_pod_builder b_cap = SPA_POD_BUILDER_INIT(param_buf_cap, sizeof(param_buf_cap));
    const struct spa_pod* params_cap[1];
    params_cap[0] = spa_format_audio_raw_build(&b_cap, SPA_PARAM_EnumFormat, &info);

    struct pw_properties* cap_props = pw_properties_new(
        PW_KEY_APP_NAME, "SPLDSL",
        PW_KEY_MEDIA_TYPE, "Audio",
        PW_KEY_MEDIA_CATEGORY, "Capture",
        PW_KEY_MEDIA_ROLE, "Communication",
        PW_KEY_NODE_NAME, "spldsl-capture",
        PW_KEY_NODE_DESCRIPTION, "SPLDSL Voice Input",
        PW_KEY_NODE_LATENCY, "480/48000",
        nullptr);
    if (!input_target_.empty()) {
        pw_properties_set(cap_props, PW_KEY_TARGET_OBJECT, input_target_.c_str());
    }

    capture_ = pw_stream_new_simple(
        pw_thread_loop_get_loop(loop_), "spldsl-capture",
        cap_props, &kCaptureEvents, this);

    uint8_t param_buf_play[256];
    struct spa_pod_builder b_play = SPA_POD_BUILDER_INIT(param_buf_play, sizeof(param_buf_play));
    const struct spa_pod* params_play[1];
    params_play[0] = spa_format_audio_raw_build(&b_play, SPA_PARAM_EnumFormat, &info);

    struct pw_properties* play_props = pw_properties_new(
        PW_KEY_APP_NAME, "SPLDSL",
        PW_KEY_MEDIA_TYPE, "Audio",
        PW_KEY_MEDIA_CATEGORY, "Playback",
        PW_KEY_MEDIA_ROLE, "Communication",
        PW_KEY_NODE_NAME, "spldsl-playback",
        PW_KEY_NODE_DESCRIPTION, "SPLDSL Voice Output",
        PW_KEY_NODE_LATENCY, "480/48000",
        nullptr);
    if (!output_target_.empty()) {
        pw_properties_set(play_props, PW_KEY_TARGET_OBJECT, output_target_.c_str());
    }

    playback_ = pw_stream_new_simple(
        pw_thread_loop_get_loop(loop_), "spldsl-playback",
        play_props, &kPlaybackEvents, this);

    int rc_cap = -1;
    int rc_play = -1;
    const auto flags = static_cast<pw_stream_flags>(
        PW_STREAM_FLAG_AUTOCONNECT | PW_STREAM_FLAG_MAP_BUFFERS | PW_STREAM_FLAG_RT_PROCESS);

    if (capture_) {
        rc_cap = pw_stream_connect(capture_, PW_DIRECTION_INPUT, PW_ID_ANY, flags, params_cap, 1);
    }
    if (playback_) {
        rc_play = pw_stream_connect(playback_, PW_DIRECTION_OUTPUT, PW_ID_ANY, flags, params_play, 1);
    }

    if (rc_cap < 0 || rc_play < 0) {
        if (capture_) {
            pw_stream_destroy(capture_);
            capture_ = nullptr;
        }
        if (playback_) {
            pw_stream_destroy(playback_);
            playback_ = nullptr;
        }
        pw_thread_loop_unlock(loop_);
        if (err) *err = "Failed to connect PipeWire capture/playback stream";
        return false;
    }

    active_ = true;
    pw_thread_loop_unlock(loop_);
    return true;
}

void PipeWireAudio::stop_call() {
    if (!loop_) return;
    pw_thread_loop_lock(loop_);
    if (capture_) {
        pw_stream_destroy(capture_);
        capture_ = nullptr;
    }
    if (playback_) {
        pw_stream_destroy(playback_);
        playback_ = nullptr;
    }
    active_ = false;
    pw_thread_loop_unlock(loop_);

    std::lock_guard<std::mutex> lk(mu_);
    tx_pcm_.clear();
    rx_pcm_.clear();
    rx_primed_ = false;
    tx_level_.store(0.0f);
    rx_level_.store(0.0f);
}

bool PipeWireAudio::pop_tx_pcm(size_t count, std::vector<int16_t>& out) {
    out.clear();
    std::lock_guard<std::mutex> lk(mu_);
    if (tx_pcm_.size() < count) return false;
    out.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        out.push_back(tx_pcm_.front());
        tx_pcm_.pop_front();
    }
    return true;
}

void PipeWireAudio::push_rx_pcm(const std::vector<int16_t>& pcm) {
    if (pcm.empty()) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (rx_pcm_.size() + pcm.size() <= kMaxBufferSamples) {
        rx_pcm_.insert(rx_pcm_.end(), pcm.begin(), pcm.end());
    }
}

void PipeWireAudio::on_capture_process() {
    struct pw_buffer* b = pw_stream_dequeue_buffer(capture_);
    if (!b) return;
    struct spa_buffer* buf = b->buffer;
    if (buf->datas[0].data != nullptr && buf->datas[0].chunk != nullptr) {
        const auto* samples = static_cast<const int16_t*>(buf->datas[0].data);
        const size_t offset = buf->datas[0].chunk->offset / sizeof(int16_t);
        const size_t count = buf->datas[0].chunk->size / sizeof(int16_t);
        if (count > 0) {
            int16_t peak = 0;
            for (size_t i = 0; i < count; ++i) {
                int32_t v = samples[offset + i];
                if (v < 0) v = -v;
                if (v > peak) peak = static_cast<int16_t>(v);
            }
            float inst = static_cast<float>(peak) / 32768.0f;
            float prev = tx_level_.load();
            tx_level_.store(inst > prev ? inst : (prev * 0.85f + inst * 0.15f));

            std::lock_guard<std::mutex> lk(mu_);
            if (tx_pcm_.size() + count <= kMaxBufferSamples) {
                tx_pcm_.insert(tx_pcm_.end(), samples + offset, samples + offset + count);
            }
        }
    }
    pw_stream_queue_buffer(capture_, b);
}

void PipeWireAudio::on_playback_process() {
    struct pw_buffer* b = pw_stream_dequeue_buffer(playback_);
    if (!b) return;
    struct spa_buffer* buf = b->buffer;
    auto* dst = static_cast<int16_t*>(buf->datas[0].data);
    if (!dst) {
        pw_stream_queue_buffer(playback_, b);
        return;
    }

    size_t max_frames = buf->datas[0].maxsize / sizeof(int16_t);
    if (b->requested > 0 && b->requested < max_frames) {
        max_frames = b->requested;
    }

    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!rx_primed_ && rx_pcm_.size() >= kJitterTargetSamples) {
            rx_primed_ = true;
        }
        if (rx_primed_) {
            int16_t peak = 0;
            for (size_t i = 0; i < max_frames; ++i) {
                if (!rx_pcm_.empty()) {
                    int16_t s = rx_pcm_.front();
                    dst[i] = s;
                    rx_pcm_.pop_front();
                    int32_t v = (s < 0) ? -s : s;
                    if (v > peak) peak = static_cast<int16_t>(v);
                } else {
                    dst[i] = 0;
                    rx_primed_ = false;
                }
            }
            float inst = static_cast<float>(peak) / 32768.0f;
            float prev = rx_level_.load();
            rx_level_.store(inst > prev ? inst : (prev * 0.85f + inst * 0.15f));
        } else {
            std::memset(dst, 0, max_frames * sizeof(int16_t));
            rx_level_.store(rx_level_.load() * 0.85f);
        }
    }

    buf->datas[0].chunk->offset = 0;
    buf->datas[0].chunk->stride = static_cast<int32_t>(sizeof(int16_t));
    buf->datas[0].chunk->size = static_cast<uint32_t>(max_frames * sizeof(int16_t));
    pw_stream_queue_buffer(playback_, b);
}

} // namespace spldsl::host
