#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <string>
#include <unistd.h>
#include <vector>

#include <portaudio.h>

#include "common/serial_link.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "voice/voice_codec.hpp"

namespace {

using namespace spldsl;
using namespace spldsl::host;

struct AudioState {
    std::mutex mu;
    std::deque<int16_t> tx_pcm;
    std::deque<int16_t> rx_pcm;
    size_t jitter_target = 3840; // 80 ms @ 48 kHz
    bool rx_primed = false;
    std::atomic<bool> call_active{false};
};

int pa_callback(const void* input, void* output, unsigned long frame_count,
                const PaStreamCallbackTimeInfo*, PaStreamCallbackFlags, void* user) {
    auto* st = static_cast<AudioState*>(user);
    auto* out = static_cast<int16_t*>(output);
    const auto* in = static_cast<const int16_t*>(input);

    if (!st->call_active.load()) {
        std::memset(out, 0, frame_count * sizeof(int16_t));
        return paContinue;
    }

    std::lock_guard<std::mutex> lk(st->mu);
    if (in) {
        if (st->tx_pcm.size() < 48000) {
            st->tx_pcm.insert(st->tx_pcm.end(), in, in + frame_count);
        }
    }
    if (!st->rx_primed && st->rx_pcm.size() >= st->jitter_target) {
        st->rx_primed = true;
    }
    if (st->rx_primed) {
        for (unsigned long i = 0; i < frame_count; ++i) {
            if (!st->rx_pcm.empty()) {
                out[i] = st->rx_pcm.front();
                st->rx_pcm.pop_front();
            } else {
                out[i] = 0;
                st->rx_primed = false;
            }
        }
    } else {
        std::memset(out, 0, frame_count * sizeof(int16_t));
    }
    return paContinue;
}

void print_devices() {
    int count = Pa_GetDeviceCount();
    for (int i = 0; i < count; ++i) {
        const PaDeviceInfo* info = Pa_GetDeviceInfo(i);
        if (!info) continue;
        std::printf("[%d] %s (in=%d, out=%d)\n",
                    i, info->name, info->maxInputChannels, info->maxOutputChannels);
    }
}

void print_usage(const char* argv0) {
    std::printf("SPLDSL Host Companion (CDC 1 \"SPLDSL Data\" — voice, future files/images)\n"
                "Usage: %s --port /dev/ttyACM1 [--input-device N] [--output-device N]\n"
                "       %s --list-devices\n"
                "Commands: call | answer | hangup | status | quit\n",
                argv0, argv0);
}

} // namespace

int main(int argc, char** argv) {
    std::string port;
    bool list_devs = false;
    int in_dev = -1;
    int out_dev = -1;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--port" && i + 1 < argc) {
            port = argv[++i];
        } else if (a == "--list-devices") {
            list_devs = true;
        } else if (a == "--input-device" && i + 1 < argc) {
            in_dev = std::atoi(argv[++i]);
        } else if (a == "--output-device" && i + 1 < argc) {
            out_dev = std::atoi(argv[++i]);
        } else if (a == "--help" || a == "-h") {
            print_usage(argv[0]);
            return 0;
        }
    }

    if (Pa_Initialize() != paNoError) {
        std::cerr << "Failed to initialize PortAudio\n";
        return 1;
    }

    if (list_devs) {
        print_devices();
        Pa_Terminate();
        return 0;
    }

    if (port.empty()) {
        print_usage(argv[0]);
        Pa_Terminate();
        return 1;
    }

    SerialLink link;
    std::string err;
    if (!link.open(port, &err)) {
        std::cerr << "Failed to open " << port << ": " << err << "\n";
        Pa_Terminate();
        return 1;
    }

    VoiceCodecEngine codec;
    if (!codec.has_codec2()) {
        std::cout << "[note] Built without libcodec2 (install codec2 for 2400/450 bps; falls back to Opus 6k)\n";
    }

    AudioState audio;
    PaStream* stream = nullptr;
    PaStreamParameters in_p{}, out_p{};
    in_p.device = (in_dev >= 0) ? in_dev : Pa_GetDefaultInputDevice();
    out_p.device = (out_dev >= 0) ? out_dev : Pa_GetDefaultOutputDevice();
    in_p.channelCount = 1;
    in_p.sampleFormat = paInt16;
    in_p.suggestedLatency = (in_p.device != paNoDevice) ? Pa_GetDeviceInfo(in_p.device)->defaultLowInputLatency : 0.02;
    out_p.channelCount = 1;
    out_p.sampleFormat = paInt16;
    out_p.suggestedLatency = (out_p.device != paNoDevice) ? Pa_GetDeviceInfo(out_p.device)->defaultLowOutputLatency : 0.02;

    if (in_p.device != paNoDevice && out_p.device != paNoDevice) {
        if (Pa_OpenStream(&stream, &in_p, &out_p, VoiceCodecEngine::kSampleRate,
                          480, paClipOff, pa_callback, &audio) == paNoError) {
            Pa_StartStream(stream);
        } else {
            std::cerr << "[warn] Could not open full-duplex audio stream\n";
        }
    } else {
        std::cerr << "[warn] No default input/output audio device found\n";
    }

    CallState call_state = CallState::Idle;
    VoiceCodec active_codec = VoiceCodec::None;
    VoiceCodecPolicy codec_policy = VoiceCodecPolicy::Auto;
    LinkState link_state = LinkState::Idle;
    PhyMode phy_mode = PhyMode::Dmt;
    uint8_t tx_seq = 0;
    uint64_t tx_pkts = 0;
    uint64_t rx_pkts = 0;

    // Query initial call & codec state from MCU.
    link.send_call_control(3);
    std::cout << "spldsl connected to " << port
              << " (SPLDSL Data CDC 1). Commands: call | answer | hangup | status | quit\n";

    std::vector<int16_t> enc_in;
    std::vector<uint8_t> enc_payload;
    std::vector<uint8_t> wire_pkt;
    std::vector<int16_t> dec_out;
    std::string line_buf;

    bool running = true;
    while (running) {
        bool ok = link.poll(10, [&](const uint8_t* data, size_t len) {
            if (len == 0) return;
            if (data[0] == kStatsMagicV2) {
                StatsSnapshot snap;
                if (deserialize_stats(data, len, snap)) {
                    link_state = snap.link_state;
                    phy_mode = snap.phy_mode;
                    if (snap.active_voice_codec != active_codec) {
                        active_codec = snap.active_voice_codec;
                        std::cout << "[codec] active=" << voice_codec_name(active_codec) << "\n";
                    }
                    codec_policy = snap.voice_codec_policy;
                }
                return;
            }
            auto t = static_cast<BleMsgType>(data[0]);
            if (t == BleMsgType::CallControl && len >= kCallStatePacketBytes) {
                CallState next = static_cast<CallState>(data[1]);
                VoiceCodec ac = static_cast<VoiceCodec>(data[2]);
                VoiceCodecPolicy vp = static_cast<VoiceCodecPolicy>(data[3]);
                if (next != call_state) {
                    call_state = next;
                    audio.call_active.store(call_state == CallState::Active);
                    if (call_state != CallState::Active) {
                        std::lock_guard<std::mutex> lk(audio.mu);
                        audio.tx_pcm.clear();
                        audio.rx_pcm.clear();
                        audio.rx_primed = false;
                    }
                    std::cout << "[call] state=" << call_state_name(call_state)
                              << " codec=" << voice_codec_name(ac) << "\n";
                }
                active_codec = ac;
                codec_policy = vp;
            } else if (t == BleMsgType::Voice && len >= 4) {
                if (codec.decode_payload(data[1], data + 3, len - 3, dec_out)) {
                    ++rx_pkts;
                    std::lock_guard<std::mutex> lk(audio.mu);
                    if (audio.rx_pcm.size() < 48000) {
                        audio.rx_pcm.insert(audio.rx_pcm.end(), dec_out.begin(), dec_out.end());
                    }
                }
            }
        });
        if (!ok) {
            std::cerr << "Serial link disconnected.\n";
            break;
        }

        // Non-blocking stdin command reader.
        struct pollfd stdin_pfd{STDIN_FILENO, POLLIN, 0};
        if (::poll(&stdin_pfd, 1, 0) > 0 && (stdin_pfd.revents & POLLIN)) {
            char ch_buf[128];
            ssize_t r = ::read(STDIN_FILENO, ch_buf, sizeof(ch_buf));
            if (r > 0) {
                line_buf.append(ch_buf, static_cast<size_t>(r));
                size_t nl = 0;
                while ((nl = line_buf.find('\n')) != std::string::npos) {
                    std::string cmd = line_buf.substr(0, nl);
                    line_buf.erase(0, nl + 1);
                    while (!cmd.empty() && (cmd.back() == '\r' || cmd.back() == ' ')) cmd.pop_back();
                    if (cmd == "call") {
                        link.send_call_control(1);
                    } else if (cmd == "answer") {
                        link.send_call_control(2);
                    } else if (cmd == "hangup") {
                        link.send_call_control(0);
                    } else if (cmd == "status") {
                        std::cout << "call=" << call_state_name(call_state)
                                  << " link=" << static_cast<int>(link_state)
                                  << " phy=" << (phy_mode == PhyMode::Css ? "CSS" : "DMT")
                                  << " policy=" << voice_codec_policy_name(codec_policy)
                                  << " active=" << voice_codec_name(active_codec)
                                  << " tx=" << tx_pkts << " rx=" << rx_pkts << "\n";
                    } else if (cmd == "quit" || cmd == "exit") {
                        running = false;
                        break;
                    }
                }
            }
        }

        // Encode & transmit mic audio while call is Active.
        if (call_state == CallState::Active) {
            VoiceCodec target = (active_codec != VoiceCodec::None) ? active_codec : VoiceCodec::Opus12;
            const size_t need = VoiceCodecEngine::frame_samples_48k(target);
            while (true) {
                enc_in.clear();
                {
                    std::lock_guard<std::mutex> lk(audio.mu);
                    if (audio.tx_pcm.size() < need) break;
                    enc_in.reserve(need);
                    for (size_t i = 0; i < need; ++i) {
                        enc_in.push_back(audio.tx_pcm.front());
                        audio.tx_pcm.pop_front();
                    }
                }
                VoiceCodec used = codec.encode_frame(target, enc_in.data(), enc_in.size(), enc_payload);
                if (used != VoiceCodec::None && !enc_payload.empty()) {
                    wire_pkt.resize(3 + enc_payload.size());
                    size_t n = make_ble_voice_packet(static_cast<uint8_t>(used), tx_seq++,
                                                     enc_payload.data(), enc_payload.size(),
                                                     wire_pkt.data(), wire_pkt.size());
                    if (n > 0 && link.send_packet(wire_pkt.data(), n)) {
                        ++tx_pkts;
                    }
                }
            }
        }
    }

    if (stream) {
        Pa_StopStream(stream);
        Pa_CloseStream(stream);
    }
    Pa_Terminate();
    return 0;
}
