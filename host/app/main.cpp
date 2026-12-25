#include <cstdint>
#include <cstdio>
#include <iostream>
#include <poll.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "audio/pw_audio.hpp"
#include "common/serial_link.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "voice/voice_codec.hpp"

namespace {

using namespace spldsl;
using namespace spldsl::host;

const char* link_state_str(LinkState s) {
    switch (s) {
        case LinkState::Dialing:  return "Dialing";
        case LinkState::Training: return "Training";
        case LinkState::Showtime: return "Showtime";
        default:                  return "Offline";
    }
}

void print_usage(const char* argv0) {
    std::printf("SPLDSL Host Companion (PipeWire + CDC 1 \"SPLDSL Data\")\n"
                "Usage: %s --port /dev/ttyACM1 [--input-node <name>] [--output-node <name>]\n"
                "Commands: call | answer | hangup | status | quit\n",
                argv0);
}

} // namespace

int main(int argc, char** argv) {
    std::string port;
    std::string in_node;
    std::string out_node;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--port" && i + 1 < argc) {
            port = argv[++i];
        } else if (a == "--input-node" && i + 1 < argc) {
            in_node = argv[++i];
        } else if (a == "--output-node" && i + 1 < argc) {
            out_node = argv[++i];
        } else if (a == "--help" || a == "-h") {
            print_usage(argv[0]);
            return 0;
        }
    }

    if (port.empty()) {
        print_usage(argv[0]);
        return 1;
    }

    SerialLink link;
    std::string err;
    if (!link.open(port, &err)) {
        std::cerr << "Failed to open " << port << ": " << err << "\n";
        return 1;
    }

    PipeWireAudio audio;
    if (!audio.init(in_node, out_node, &err)) {
        std::cerr << "Failed to initialize PipeWire: " << err << "\n";
        return 1;
    }

    VoiceCodecEngine codec;
    if (!codec.has_codec2()) {
        std::cout << "[note] Built without libcodec2 (install codec2 for 2400/450 bps; falls back to Opus 6k)\n"
                  << std::flush;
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
              << " (PipeWire, CDC 1 \"SPLDSL Data\"). Commands: call | answer | hangup | status | quit\n"
              << std::flush;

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
                        std::cout << "[codec] active=" << voice_codec_name(active_codec) << "\n" << std::flush;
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
                    if (call_state == CallState::Active) {
                        std::string aerr;
                        if (!audio.start_call(&aerr)) {
                            std::cerr << "[warn] PipeWire start_call failed: " << aerr << "\n" << std::flush;
                        }
                    } else {
                        audio.stop_call();
                    }
                    std::cout << "[call] state=" << call_state_name(call_state)
                              << " codec=" << voice_codec_name(ac) << "\n" << std::flush;
                }
                active_codec = ac;
                codec_policy = vp;
            } else if (t == BleMsgType::Voice && len >= 4) {
                if (codec.decode_payload(data[1], data + 3, len - 3, dec_out)) {
                    ++rx_pkts;
                    audio.push_rx_pcm(dec_out);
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
                                  << " link=" << link_state_str(link_state)
                                  << " phy=" << (phy_mode == PhyMode::Css ? "CSS" : "DMT")
                                  << " policy=" << voice_codec_policy_name(codec_policy)
                                  << " active=" << voice_codec_name(active_codec)
                                  << " audio=" << (audio.is_active() ? "on" : "off")
                                  << " tx=" << tx_pkts << " rx=" << rx_pkts << "\n" << std::flush;
                    } else if (cmd == "quit" || cmd == "exit") {
                        running = false;
                        break;
                    }
                }
            }
        }

        // Encode & transmit mic audio while call is Active.
        if (call_state == CallState::Active && audio.is_active()) {
            VoiceCodec target = (active_codec != VoiceCodec::None) ? active_codec : VoiceCodec::Opus12;
            const size_t need = VoiceCodecEngine::frame_samples_48k(target);
            while (audio.pop_tx_pcm(need, enc_in)) {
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

    audio.shutdown();
    return 0;
}
