#include "spldsl/mac_tdd.hpp"

#include <algorithm>
#include <cstring>

namespace spldsl {

namespace {

// 7-byte over-the-wire MAC header:
// [0]: bits 0..2 = MacFrameType, bit 3 = has_text_ack, bit 4 = has_voice, bit 5 = has_text
// [1]: session_id
// [2]: ping_id
// [3]: echo_ping_id
// [4..5]: ack_seq (if has_text_ack)
// [6]: train_step (during Training) or active_tier (during Dial/Data)
constexpr size_t kMacHeaderBytes = 7;
constexpr uint64_t kLinkTimeoutUs = 3000000; // 3.0 s without valid RX -> drop back to Dialing
constexpr uint64_t kArqRetryUs = 350000;     // 350 ms ARQ retry interval

size_t frame_limit(PhyTier tier) {
    if (tier == PhyTier::Tier1_Dsss) return 11;
    if (tier == PhyTier::Tier2_Fsk4) return 21;
    return kMaxFrameBytes;
}

} // namespace

MacTdd::MacTdd(const ModemConfig& cfg) : cfg_(cfg) {
    reset_to_dialing();
}

void MacTdd::reset_to_dialing() {
    link_state_ = LinkState::Idle; // Displays "Offline" until a peer responds
    train_step_ = 0;
    unanswered_dials_ = 0;
    last_rx_valid_us_ = 0;
    last_rx_text_seq_ = 0xFFFF;
    rx_text_seq_ = 0xFFFF;
    rx_text_next_frag_ = 0;
    rx_text_buf_.clear();
    has_pending_text_ack_ = false;
    rtt_ms_ = 0;
    last_ping_sent_us_ = 0;
    voice_queue_.clear();
    // The peer also discards partial reassembly when starting a session.
    if (!text_queue_.empty()) {
        auto& pt = text_queue_.front();
        pt.offset = pt.last_chunk_len = 0;
        pt.deferred = false;
        pt.frag_idx = pt.retries = 0;
        pt.last_sent_us = 0;
    }
    if (cfg_.role != NodeRole::Slave) {
        ++session_id_;
        if (session_id_ == 0) session_id_ = 1;
    }
}

void MacTdd::set_config(const ModemConfig& cfg) {
    bool tier_changed = (cfg.active_tier != cfg_.active_tier) || (cfg.role != cfg_.role);
    cfg_ = cfg;
    if (tier_changed) {
        reset_to_dialing();
    }
}

void MacTdd::enqueue_text(uint16_t seq, const uint8_t* data, size_t len) {
    if (!data || !len || len > kMaxTextPayload) return;
    if (text_queue_.size() >= 16) text_queue_.pop_front();

    PendingText pt;
    pt.seq = seq;
    pt.data.assign(data, data + len);
    pt.last_sent_us = 0;
    pt.retries = 0;
    text_queue_.push_back(std::move(pt));
}

void MacTdd::enqueue_voice(uint8_t codec_mode, uint8_t seq, const uint8_t* data, size_t len) {
    if (!data || !len || len > frame_limit(cfg_.active_tier) - kMacHeaderBytes - 3) return;
    while (voice_queue_.size() >= 6) voice_queue_.pop_front();

    VoicePacket vp;
    vp.codec_mode = codec_mode;
    vp.seq = seq;
    vp.data.assign(data, data + len);
    voice_queue_.push_back(std::move(vp));
}

void MacTdd::check_timeout(uint64_t now_us) {
    if (link_state_ != LinkState::Idle &&
        (link_state_ != LinkState::Dialing || cfg_.role == NodeRole::Slave) &&
        now_us >= last_rx_valid_us_ &&
        (now_us - last_rx_valid_us_) > kLinkTimeoutUs) {
        reset_to_dialing();
    }
}

std::vector<uint8_t> MacTdd::build_tx_frame(uint64_t now_us, PhyTier& out_tx_tier) {
    check_timeout(now_us);
    out_tx_tier = cfg_.active_tier;

    const bool is_master = (cfg_.role != NodeRole::Slave);
    MacFrameType ftype = MacFrameType::Data;
    if (link_state_ == LinkState::Idle || link_state_ == LinkState::Dialing) {
        if (is_master) {
            ftype = MacFrameType::Dial;
            if (unanswered_dials_ < 3) {
                link_state_ = LinkState::Dialing;
                ++unanswered_dials_;
            } else {
                // No peer responding -> report Offline while still probing quietly.
                link_state_ = LinkState::Idle;
            }
        } else {
            ftype = MacFrameType::DialAck;
        }
    } else if (link_state_ == LinkState::Training) {
        ftype = is_master ? MacFrameType::Train : MacFrameType::TrainAck;
    } else {
        ftype = MacFrameType::Data;
    }

    std::vector<uint8_t> frame(kMacHeaderBytes, 0);
    uint8_t flags = static_cast<uint8_t>(ftype) & 0x07u;

    ++ping_id_;
    last_ping_sent_us_ = now_us;
    frame[1] = session_id_;
    frame[2] = ping_id_;
    frame[3] = last_rx_ping_id_;
    frame[6] = (link_state_ == LinkState::Training)
                   ? train_step_
                   : static_cast<uint8_t>(out_tx_tier);

    // Only multiplex Voice & ARQ Text once we have reached Showtime!
    if (link_state_ == LinkState::Showtime) {
        const size_t max_payload = frame_limit(out_tx_tier);
        // Keep retransmissions byte-identical even if voice demand changes.
        size_t voice_limit = max_payload;
        if (!text_queue_.empty()) {
            const auto& pt = text_queue_.front();
            if (pt.deferred) {
                // A full voice burst already displaced this fragment once.
                voice_limit = kMacHeaderBytes;
            } else if (pt.last_chunk_len && now_us - pt.last_sent_us >= kArqRetryUs) {
                voice_limit -= 3 + pt.last_chunk_len;
            }
        }

        if (has_pending_text_ack_) {
            flags |= 0x08u;
            frame[4] = static_cast<uint8_t>(pending_text_ack_seq_ & 0xFFu);
            frame[5] = static_cast<uint8_t>((pending_text_ack_seq_ >> 8) & 0xFFu);
            has_pending_text_ack_ = false;
        }

        // Priority 1: Voice frame (Tier 2 or Tier 3). Coalesce multiple LPC frames into one burst.
        if (out_tx_tier != PhyTier::Tier1_Dsss && !voice_queue_.empty()) {
            const VoicePacket& first = voice_queue_.front();
            if (frame.size() + 3 + first.data.size() <= voice_limit) {
                flags |= 0x10u;
                uint8_t mode = first.codec_mode;
                uint8_t seq = first.seq;
                size_t len_pos = frame.size() + 2;
                frame.push_back(mode);
                frame.push_back(seq);
                frame.push_back(0); // Filled below

                size_t packed_len = 0;
                while (!voice_queue_.empty()) {
                    const VoicePacket& vp = voice_queue_.front();
                    if (packed_len > 0 && (mode != 0x02 || vp.codec_mode != 0x02)) break;
                    if (frame.size() + vp.data.size() > voice_limit) break;
                    if (packed_len + vp.data.size() > kMaxVoicePayload) break;
                    frame.insert(frame.end(), vp.data.begin(), vp.data.end());
                    packed_len += vp.data.size();
                    voice_queue_.pop_front();
                    if (mode != 0x02) break; // Opus frames are self-delimited, send 1 per burst
                }
                frame[len_pos] = static_cast<uint8_t>(packed_len);
            }
        }

        // Priority 2: Reliable ARQ Text message (with automatic fragmentation across all tiers).
        if (!text_queue_.empty()) {
            PendingText& pt = text_queue_.front();
            bool due = (pt.last_chunk_len == 0) || ((now_us - pt.last_sent_us) >= kArqRetryUs);
            if (due && pt.retries > 12) {
                // Allow the last transmission its full ACK interval.
                text_queue_.pop_front();
            } else if (due) {
                size_t avail = (max_payload > frame.size() + 3) ? (max_payload - frame.size() - 3) : 0;
                size_t remaining = (pt.offset < pt.data.size()) ? (pt.data.size() - pt.offset) : 0;
                size_t chunk_len = pt.last_chunk_len ? pt.last_chunk_len : std::min(avail, remaining);
                pt.deferred = chunk_len == 0;
                if (chunk_len > 0) {
                    bool more_frags = (pt.offset + chunk_len) < pt.data.size();
                    uint16_t wire_seq = static_cast<uint16_t>((pt.seq & 0x03FFu) | ((static_cast<uint16_t>(pt.frag_idx) & 0x3Fu) << 10));
                    flags |= 0x20u;
                    if (more_frags) flags |= 0x40u;
                    frame.push_back(static_cast<uint8_t>(wire_seq & 0xFFu));
                    frame.push_back(static_cast<uint8_t>((wire_seq >> 8) & 0xFFu));
                    frame.push_back(static_cast<uint8_t>(chunk_len));
                    frame.insert(frame.end(), pt.data.begin() + pt.offset, pt.data.begin() + pt.offset + chunk_len);
                    pt.last_chunk_len = chunk_len;
                    pt.last_sent_us = now_us;
                    ++pt.retries;

                }
            }
        }
    }

    frame[0] = flags;
    ++tx_frames_total_;
    return frame;
}

bool MacTdd::on_rx_frame(const uint8_t* frame, size_t len, PhyTier rx_tier, float,
                         uint64_t now_us,
                         const std::function<void(uint16_t seq, const uint8_t*, size_t)>& on_text,
                         const std::function<void(uint16_t seq)>& on_text_ack,
                         const std::function<void(uint8_t mode, uint8_t seq, const uint8_t*, size_t)>& on_voice) {
    if (!frame || rx_tier != cfg_.active_tier || len < kMacHeaderBytes || len > frame_limit(rx_tier)) return false;

    const uint8_t flags = frame[0];
    const auto ftype = static_cast<MacFrameType>(flags & 0x07u);
    const uint8_t rx_session = frame[1];
    const bool is_master = (cfg_.role != NodeRole::Slave);

    // Validate the entire packet before updating liveness or consuming an ACK.
    if (ftype != MacFrameType::Data) {
        if (len != kMacHeaderBytes || (flags & 0xf8u)) return false;
    } else {
        if ((flags & 0x80u) || ((flags & 0x40u) && !(flags & 0x20u))) return false;
        size_t end = kMacHeaderBytes;
        for (auto mask : {0x10u, 0x20u}) {
            if (!(flags & mask)) continue;
            if (end + 3 > len || !frame[end + 2]) return false;
            end += 3 + frame[end + 2];
            if (end > len) return false;
        }
        if (end != len) return false;
    }

    if (!is_master && ftype == MacFrameType::Dial) {
        if (rx_session != session_id_ || link_state_ != LinkState::Dialing)
            reset_to_dialing();
        session_id_ = rx_session;
        link_state_ = LinkState::Dialing;
    } else if (rx_session != session_id_) {
        return false;
    } else if (is_master && ftype == MacFrameType::DialAck &&
               (link_state_ == LinkState::Idle || link_state_ == LinkState::Dialing)) {
        unanswered_dials_ = 0;
        link_state_ = LinkState::Training;
        train_step_ = 0;
    } else if (!is_master && ftype == MacFrameType::Train &&
               (link_state_ == LinkState::Dialing || link_state_ == LinkState::Training)) {
        // Accept a repeat if the previous training reply was lost.
        if (frame[6] >= kTrainingSteps || (frame[6] != train_step_ &&
            !(link_state_ == LinkState::Training && frame[6] == train_step_ + 1))) return false;
        train_step_ = frame[6];
        link_state_ = LinkState::Training;
    } else if (is_master && ftype == MacFrameType::TrainAck &&
               link_state_ == LinkState::Training && frame[6] == train_step_) {
        if (++train_step_ == kTrainingSteps) link_state_ = LinkState::Showtime;
    } else if (ftype == MacFrameType::Data &&
               (link_state_ == LinkState::Showtime ||
                (!is_master && link_state_ == LinkState::Training && train_step_ + 1 == kTrainingSteps))) {
        link_state_ = LinkState::Showtime;
    } else {
        return false;
    }

    last_rx_valid_us_ = now_us;
    ++rx_frames_total_;

    // Ping/RTT tracking.
    last_rx_ping_id_ = frame[2];
    uint8_t echoed_ping = frame[3];
    if (echoed_ping == ping_id_ && last_ping_sent_us_ > 0 && now_us >= last_ping_sent_us_) {
        uint64_t rtt_us = now_us - last_ping_sent_us_;
        rtt_ms_ = static_cast<uint16_t>(std::min<uint64_t>(rtt_us / 1000, 9999));
    }

    if (ftype != MacFrameType::Data) return true;

    // --- Showtime Data Demux ---
    if (flags & 0x08u) {
        uint16_t ack_seq = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
        if (!text_queue_.empty()) {
            PendingText& pt = text_queue_.front();
            uint16_t expected_wire_seq = static_cast<uint16_t>((pt.seq & 0x03FFu) | ((static_cast<uint16_t>(pt.frag_idx) & 0x3Fu) << 10));
            if (ack_seq == expected_wire_seq && pt.last_chunk_len > 0) {
                pt.offset += pt.last_chunk_len;
                pt.last_chunk_len = 0;
                ++pt.frag_idx;
                pt.last_sent_us = 0;
                pt.retries = 0;
                if (pt.offset >= pt.data.size()) {
                    uint16_t orig_seq = pt.seq;
                    text_queue_.pop_front();
                    if (on_text_ack) on_text_ack(orig_seq);
                }
            }
        }
    }

    size_t pos = kMacHeaderBytes;

    if ((flags & 0x10u) && pos + 3 <= len) {
        uint8_t codec_mode = frame[pos++];
        uint8_t vseq = frame[pos++];
        uint8_t vlen = frame[pos++];
        if (pos + vlen <= len) {
            if (on_voice) on_voice(codec_mode, vseq, frame + pos, vlen);
            pos += vlen;
        }
    }

    if ((flags & 0x20u) && pos + 3 <= len) {
        uint16_t wire_seq = static_cast<uint16_t>(frame[pos]) | (static_cast<uint16_t>(frame[pos + 1]) << 8);
        pos += 2;
        uint8_t tlen = frame[pos++];
        if (pos + tlen <= len) {
            bool more_frags = (flags & 0x40u) != 0;
            uint16_t msg_seq = wire_seq & 0x03FFu;
            uint8_t frag_idx = static_cast<uint8_t>((wire_seq >> 10) & 0x3Fu);

            const bool completed = msg_seq == last_rx_text_seq_ && rx_text_buf_.empty();
            const bool duplicate = msg_seq == rx_text_seq_ && frag_idx < rx_text_next_frag_;
            if (!completed && !duplicate) {
                if (frag_idx == 0) {
                    rx_text_seq_ = msg_seq;
                    rx_text_next_frag_ = 0;
                    rx_text_buf_.clear();
                }
                // Never acknowledge a gap or an impossible continuation.
                if (msg_seq != rx_text_seq_ || frag_idx != rx_text_next_frag_ ||
                    rx_text_buf_.size() + tlen + more_frags > kMaxTextPayload) return true;
                rx_text_buf_.insert(rx_text_buf_.end(), frame + pos, frame + pos + tlen);
                ++rx_text_next_frag_;
                if (!more_frags) {
                    last_rx_text_seq_ = msg_seq;
                    if (on_text) on_text(msg_seq, rx_text_buf_.data(), rx_text_buf_.size());
                    rx_text_buf_.clear();
                    rx_text_next_frag_ = 0;
                }
            }
            has_pending_text_ack_ = true;
            pending_text_ack_seq_ = wire_seq;
            pos += tlen;
        }
    }
    return true;
}

void MacTdd::on_rx_failure(uint64_t now_us) {
    ++crc_errors_total_;
    check_timeout(now_us);
}

} // namespace spldsl
