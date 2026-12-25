#include <adwaita.h>
#include <cairo.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "audio/pw_audio.hpp"
#include "common/serial_link.hpp"
#include "files/file_transfer.hpp"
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

const char* mod_name(uint8_t bits) {
    switch (bits) {
        case 1: return "BPSK";
        case 2: return "QPSK";
        case 4: return "16-QAM";
        case 6: return "64-QAM";
        default: return "Off";
    }
}

bool is_internal_call_msg(const std::string& text) {
    return text == "/call" || text == "/answer" || text == "/hangup" || text == "/dial";
}

struct ChatItem {
    uint16_t seq = 0;
    bool mine = false;
    bool acked = false;
    GtkWidget* status_label = nullptr;
};

uint64_t now_ms() {
    return static_cast<uint64_t>(g_get_monotonic_time() / 1000);
}

void format_bytes(char* out, size_t n, uint32_t bytes) {
    if (bytes < 1024u) {
        std::snprintf(out, n, "%u B", static_cast<unsigned>(bytes));
    } else if (bytes < 1024u * 1024u) {
        std::snprintf(out, n, "%.1f KB", bytes / 1024.0);
    } else {
        std::snprintf(out, n, "%.2f MB", bytes / (1024.0 * 1024.0));
    }
}

struct AppState {
    // Launch options
    std::string initial_port;
    std::string input_node;
    std::string output_node;

    // Subsystems
    SerialLink link;
    PipeWireAudio audio;
    VoiceCodecEngine codec;
    FileTransferManager files;

    // Protocol state
    std::vector<SerialPortInfo> ports;
    bool connected = false;
    bool has_stats = false;
    StatsSnapshot stats{};
    CallState call_state = CallState::Idle;
    VoiceCodec active_codec = VoiceCodec::None;
    VoiceCodecPolicy codec_policy = VoiceCodecPolicy::Auto;
    uint8_t tx_voice_seq = 0;
    uint64_t tx_voice_pkts = 0;
    uint64_t rx_voice_pkts = 0;
    uint16_t next_text_seq = 1;
    std::vector<ChatItem> chat_items;
    guint poll_timer_id = 0;

    // Reusable codec buffers
    std::vector<int16_t> enc_in;
    std::vector<uint8_t> enc_payload;
    std::vector<uint8_t> wire_pkt;
    std::vector<int16_t> dec_out;

    // GTK widgets
    GtkWidget* window = nullptr;
    GtkWidget* ring_banner = nullptr;
    GtkWidget* toast_overlay = nullptr;

    // Voice tab widgets
    GtkWidget* port_dropdown = nullptr;
    GtkStringList* port_model = nullptr;
    GtkWidget* connect_btn = nullptr;
    GtkWidget* call_state_row = nullptr;
    GtkWidget* codec_row = nullptr;
    GtkWidget* policy_row = nullptr;
    GtkWidget* voice_link_row = nullptr;
    GtkWidget* voice_pkts_row = nullptr;
    GtkWidget* call_btn = nullptr;
    GtkWidget* answer_btn = nullptr;
    GtkWidget* hangup_btn = nullptr;
    GtkWidget* mic_meter = nullptr;
    GtkWidget* spk_meter = nullptr;

    // Messages tab widgets
    GtkWidget* msg_list = nullptr;
    GtkWidget* msg_scroll = nullptr;
    GtkWidget* msg_entry = nullptr;
    GtkWidget* msg_send_btn = nullptr;

    // Files tab widgets
    GtkWidget* file_send_btn = nullptr;
    GtkWidget* file_cancel_btn = nullptr;
    GtkWidget* file_name_row = nullptr;
    GtkWidget* file_status_row = nullptr;
    GtkWidget* file_progress = nullptr;
    GtkWidget* file_history_list = nullptr;
    GtkWidget* file_dir_row = nullptr;

    // Line tab widgets
    GtkWidget* line_state_row = nullptr;
    GtkWidget* line_phy_row = nullptr;
    GtkWidget* line_rate_row = nullptr;
    GtkWidget* line_snr_row = nullptr;
    GtkWidget* line_atten_row = nullptr;
    GtkWidget* line_rtt_row = nullptr;
    GtkWidget* line_tones_row = nullptr;
    GtkWidget* line_err_row = nullptr;
    GtkWidget* tone_chart = nullptr;
};

void show_toast(AppState* st, const char* msg) {
    if (!st->toast_overlay || !msg) return;
    AdwToast* toast = adw_toast_new(msg);
    adw_toast_set_timeout(toast, 3);
    adw_toast_overlay_add_toast(ADW_TOAST_OVERLAY(st->toast_overlay), toast);
}

void update_ui_state(AppState* st) {
    const bool linked = st->connected && st->has_stats && st->stats.link_state == LinkState::Showtime;

    gtk_button_set_label(GTK_BUTTON(st->connect_btn), st->connected ? "Disconnect" : "Connect");
    if (st->connected) {
        gtk_widget_remove_css_class(st->connect_btn, "suggested-action");
    } else {
        gtk_widget_add_css_class(st->connect_btn, "suggested-action");
    }
    gtk_widget_set_sensitive(st->port_dropdown, !st->connected);

    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->call_state_row),
                                st->connected ? call_state_name(st->call_state) : "Disconnected");
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->codec_row),
                                voice_codec_name(st->active_codec));
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->policy_row),
                                voice_codec_policy_name(st->codec_policy));
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->voice_link_row),
                                st->connected && st->has_stats ? link_state_str(st->stats.link_state) : "Offline");

    char pkt_buf[64];
    std::snprintf(pkt_buf, sizeof(pkt_buf), "TX %llu  /  RX %llu",
                  static_cast<unsigned long long>(st->tx_voice_pkts),
                  static_cast<unsigned long long>(st->rx_voice_pkts));
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->voice_pkts_row), pkt_buf);

    adw_banner_set_revealed(ADW_BANNER(st->ring_banner), st->call_state == CallState::IncomingRing);

    gtk_widget_set_sensitive(st->call_btn, linked && st->call_state == CallState::Idle);
    gtk_widget_set_sensitive(st->answer_btn, st->connected && st->call_state == CallState::IncomingRing);
    gtk_widget_set_sensitive(st->hangup_btn, st->connected && st->call_state != CallState::Idle);

    gtk_widget_set_sensitive(st->msg_entry, linked);
    gtk_widget_set_sensitive(st->msg_send_btn, linked);

    // Files tab
    auto fs = st->files.status(now_ms());
    gtk_widget_set_sensitive(st->file_send_btn, linked && fs.state == TransferState::Idle);
    gtk_widget_set_sensitive(st->file_cancel_btn, fs.state != TransferState::Idle);
    if (fs.state == TransferState::Idle) {
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->file_name_row), "None");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->file_status_row),
                                    linked ? "Ready to send or receive" : "Waiting for Showtime");
        gtk_progress_bar_set_fraction(GTK_PROGRESS_BAR(st->file_progress), 0.0);
        gtk_progress_bar_set_text(GTK_PROGRESS_BAR(st->file_progress), "");
    } else {
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->file_name_row), fs.filename.c_str());
        char done_s[24], tot_s[24], status_s[96];
        format_bytes(done_s, sizeof(done_s), fs.bytes_done);
        format_bytes(tot_s, sizeof(tot_s), fs.bytes_total);
        double frac = (fs.bytes_total > 0) ? std::clamp(static_cast<double>(fs.bytes_done) / fs.bytes_total, 0.0, 1.0) : 1.0;
        std::snprintf(status_s, sizeof(status_s), "%s — %s / %s (%.1f kbps)",
                      fs.state == TransferState::Sending ? "Sending" : "Receiving",
                      done_s, tot_s, fs.speed_bps / 1000.0);
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->file_status_row), status_s);
        gtk_progress_bar_set_fraction(GTK_PROGRESS_BAR(st->file_progress), frac);
        char pct[16];
        std::snprintf(pct, sizeof(pct), "%d%%", static_cast<int>(std::lround(frac * 100.0)));
        gtk_progress_bar_set_text(GTK_PROGRESS_BAR(st->file_progress), pct);
    }

    // Line telemetry tab
    char buf[96];
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_state_row),
                                st->connected && st->has_stats ? link_state_str(st->stats.link_state) : "Offline");
    adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_phy_row),
                                st->has_stats ? (st->stats.phy_mode == PhyMode::Digital ? "Direct PIO Digital"
                                                 : st->stats.phy_mode == PhyMode::Css   ? "CSS-SF4"
                                                                                        : "DMT / OFDM")
                                              : "--");
    if (st->has_stats && st->stats.link_state == LinkState::Showtime) {
        std::snprintf(buf, sizeof(buf), "%.1f / %.1f kbps",
                      st->stats.tx_bitrate_bps / 1000.0, st->stats.rx_bitrate_bps / 1000.0);
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_rate_row), buf);
        std::snprintf(buf, sizeof(buf), "%.1f dB", st->stats.snr_db);
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_snr_row), buf);
        std::snprintf(buf, sizeof(buf), "%.1f dB", st->stats.attenuation_db);
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_atten_row), buf);
        std::snprintf(buf, sizeof(buf), "%u ms", static_cast<unsigned>(st->stats.rtt_ms));
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_rtt_row), buf);
        std::snprintf(buf, sizeof(buf), "%u / %u (max %s)",
                      static_cast<unsigned>(st->stats.active_tones),
                      static_cast<unsigned>(kDmtDataTones),
                      mod_name(st->stats.max_mod_bits));
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_tones_row), buf);
        std::snprintf(buf, sizeof(buf), "FEC %lu  /  CRC %lu",
                      static_cast<unsigned long>(st->stats.fec_corrected_total),
                      static_cast<unsigned long>(st->stats.crc_errors_total));
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_err_row), buf);
    } else {
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_rate_row), "--");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_snr_row), "--");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_atten_row), "--");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_rtt_row), "--");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_tones_row), "--");
        adw_action_row_set_subtitle(ADW_ACTION_ROW(st->line_err_row), "--");
    }

    if (st->tone_chart) gtk_widget_queue_draw(st->tone_chart);
}

void refresh_ports(AppState* st, const std::string& prefer = "") {
    st->ports = discover_data_ports();
    gtk_string_list_splice(st->port_model, 0, g_list_model_get_n_items(G_LIST_MODEL(st->port_model)), nullptr);
    guint sel = 0;
    for (size_t i = 0; i < st->ports.size(); ++i) {
        gtk_string_list_append(st->port_model, st->ports[i].label.c_str());
        if (!prefer.empty() && st->ports[i].path == prefer) {
            sel = static_cast<guint>(i);
        }
    }
    if (!st->ports.empty()) {
        gtk_drop_down_set_selected(GTK_DROP_DOWN(st->port_dropdown), sel);
    }
}

void append_chat_row(AppState* st, uint16_t seq, bool mine, const std::string& text) {
    GtkWidget* row = gtk_list_box_row_new();
    gtk_list_box_row_set_selectable(GTK_LIST_BOX_ROW(row), FALSE);
    gtk_list_box_row_set_activatable(GTK_LIST_BOX_ROW(row), FALSE);

    GtkWidget* box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_widget_set_margin_top(box, 6);
    gtk_widget_set_margin_bottom(box, 6);
    gtk_widget_set_margin_start(box, 10);
    gtk_widget_set_margin_end(box, 10);

    GtkWidget* who = gtk_label_new(mine ? "You" : "Peer");
    gtk_widget_add_css_class(who, "dim-label");
    gtk_widget_add_css_class(who, "caption");
    gtk_widget_set_size_request(who, 36, -1);
    gtk_label_set_xalign(GTK_LABEL(who), 0.0f);

    GtkWidget* msg = gtk_label_new(text.c_str());
    gtk_label_set_xalign(GTK_LABEL(msg), 0.0f);
    gtk_label_set_wrap(GTK_LABEL(msg), TRUE);
    gtk_label_set_wrap_mode(GTK_LABEL(msg), PANGO_WRAP_WORD_CHAR);
    gtk_widget_set_hexpand(msg, TRUE);

    GtkWidget* status = gtk_label_new(mine ? "Sending…" : "RX");
    gtk_widget_add_css_class(status, "dim-label");
    gtk_widget_add_css_class(status, "caption");

    gtk_box_append(GTK_BOX(box), who);
    gtk_box_append(GTK_BOX(box), msg);
    gtk_box_append(GTK_BOX(box), status);
    gtk_list_box_row_set_child(GTK_LIST_BOX_ROW(row), box);
    gtk_list_box_append(GTK_LIST_BOX(st->msg_list), row);

    st->chat_items.push_back({seq, mine, !mine, status});

    GtkAdjustment* adj = gtk_scrolled_window_get_vadjustment(GTK_SCROLLED_WINDOW(st->msg_scroll));
    if (adj) {
        gtk_adjustment_set_value(adj, gtk_adjustment_get_upper(adj));
    }
}

void disconnect_link(AppState* st, const char* toast_msg = nullptr) {
    st->audio.stop_call();
    st->link.close();
    st->connected = false;
    st->has_stats = false;
    st->call_state = CallState::Idle;
    st->active_codec = VoiceCodec::None;
    gtk_level_bar_set_value(GTK_LEVEL_BAR(st->mic_meter), 0.0);
    gtk_level_bar_set_value(GTK_LEVEL_BAR(st->spk_meter), 0.0);
    update_ui_state(st);
    if (toast_msg) show_toast(st, toast_msg);
}

void connect_to_path(AppState* st, const std::string& path) {
    std::string err;
    if (!st->link.open(path, &err)) {
        std::string msg = "Open failed: " + err;
        show_toast(st, msg.c_str());
        return;
    }
    st->connected = true;
    st->has_stats = false;
    st->tx_voice_pkts = 0;
    st->rx_voice_pkts = 0;
    st->link.send_call_control(3); // Query current call/codec state
    update_ui_state(st);
}

void on_connect_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (st->connected) {
        disconnect_link(st, "Disconnected");
        return;
    }
    guint idx = gtk_drop_down_get_selected(GTK_DROP_DOWN(st->port_dropdown));
    if (idx == GTK_INVALID_LIST_POSITION || idx >= st->ports.size()) {
        show_toast(st, "No SPLDSL Data port found");
        return;
    }
    connect_to_path(st, st->ports[idx].path);
}

void on_refresh_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    refresh_ports(st);
}

void on_call_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (st->connected) st->link.send_call_control(1);
}

void on_answer_clicked(gpointer, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (st->connected) st->link.send_call_control(2);
}

void on_hangup_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (st->connected) st->link.send_call_control(0);
}

void send_chat_entry(AppState* st) {
    if (!st->connected) return;
    const char* raw = gtk_editable_get_text(GTK_EDITABLE(st->msg_entry));
    if (!raw || !raw[0]) return;
    std::string text(raw);
    if (text.size() > kMaxTextPayload) text.resize(kMaxTextPayload);
    uint16_t seq = st->next_text_seq;
    st->next_text_seq = static_cast<uint16_t>((st->next_text_seq + 1u) & 0x03FFu);
    if (st->link.send_text(seq, text)) {
        append_chat_row(st, seq, true, text);
        gtk_editable_set_text(GTK_EDITABLE(st->msg_entry), "");
    } else {
        show_toast(st, "Failed to send message");
    }
}

void on_send_clicked(GtkButton*, gpointer user) {
    send_chat_entry(static_cast<AppState*>(user));
}

void on_entry_activate(GtkEntry*, gpointer user) {
    send_chat_entry(static_cast<AppState*>(user));
}

void append_file_history_row(AppState* st, const TransferHistoryItem& item) {
    if (!st->file_history_list) return;
    GtkWidget* row = adw_action_row_new();
    adw_preferences_row_set_title(ADW_PREFERENCES_ROW(row), item.filename.c_str());
    char sz[24], sub[128];
    format_bytes(sz, sizeof(sz), item.bytes);
    std::snprintf(sub, sizeof(sub), "%s · %s · %s",
                  item.sending ? "Sent" : "Received", sz, item.note.c_str());
    adw_action_row_set_subtitle(ADW_ACTION_ROW(row), sub);
    adw_action_row_set_subtitle_lines(ADW_ACTION_ROW(row), 1);
    adw_preferences_row_set_use_markup(ADW_PREFERENCES_ROW(row), FALSE);
    GtkWidget* icon = gtk_image_new_from_icon_name(
        item.ok ? "emblem-ok-symbolic" : "dialog-warning-symbolic");
    adw_action_row_add_prefix(ADW_ACTION_ROW(row), icon);
    gtk_list_box_prepend(GTK_LIST_BOX(st->file_history_list), row);
}

void on_file_dialog_done(GObject* source, GAsyncResult* res, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    GError* error = nullptr;
    GFile* file = gtk_file_dialog_open_finish(GTK_FILE_DIALOG(source), res, &error);
    if (!file) {
        if (error) g_error_free(error);
        return;
    }
    char* path = g_file_get_path(file);
    g_object_unref(file);
    if (!path) {
        show_toast(st, "Selected file has no local path");
        return;
    }
    std::string err;
    if (!st->files.start_send(path, now_ms(), &err)) {
        show_toast(st, err.c_str());
    }
    g_free(path);
    update_ui_state(st);
}

void on_send_file_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    GtkFileDialog* dlg = gtk_file_dialog_new();
    gtk_file_dialog_set_title(dlg, "Send File over SPLDSL");
    gtk_file_dialog_open(dlg, GTK_WINDOW(st->window), nullptr, on_file_dialog_done, st);
    g_object_unref(dlg);
}

void on_cancel_file_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    st->files.cancel(now_ms(), true);
    update_ui_state(st);
}

void on_open_folder_clicked(GtkButton*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    std::string uri = "file://" + st->files.download_dir();
    g_app_info_launch_default_for_uri(uri.c_str(), nullptr, nullptr);
}

void draw_tone_chart(GtkDrawingArea*, cairo_t* cr, int width, int height, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    const double pad_l = 32.0, pad_r = 10.0, pad_t = 12.0, pad_b = 22.0;
    const double plot_w = std::max(10.0, width - pad_l - pad_r);
    const double plot_h = std::max(10.0, height - pad_t - pad_b);

    // Subtle grid lines (0, 15, 30, 45 dB)
    cairo_set_line_width(cr, 1.0);
    cairo_select_font_face(cr, "sans", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 10.0);
    for (int db : {0, 15, 30, 45}) {
        double y = pad_t + plot_h * (1.0 - db / 45.0);
        cairo_set_source_rgba(cr, 0.5, 0.5, 0.5, 0.25);
        cairo_move_to(cr, pad_l, y);
        cairo_line_to(cr, pad_l + plot_w, y);
        cairo_stroke(cr);
        char lbl[8];
        std::snprintf(lbl, sizeof(lbl), "%d", db);
        cairo_set_source_rgba(cr, 0.6, 0.6, 0.6, 0.9);
        cairo_move_to(cr, 4.0, y + 3.5);
        cairo_show_text(cr, lbl);
    }

    const size_t n_tones = kDmtLastTone - kDmtFirstTone + 1;
    const double bar_slot = plot_w / static_cast<double>(n_tones);
    const double bar_w = std::max(2.0, bar_slot - 2.0);

    for (size_t i = 0; i < n_tones; ++i) {
        size_t k = kDmtFirstTone + i;
        double x = pad_l + i * bar_slot + 1.0;
        bool pilot = (k == kDmtPilotToneA || k == kDmtPilotToneB);
        double snr_db = st->has_stats ? (st->stats.snr_per_tone[k] * 0.25) : 0.0;
        uint8_t bits = st->has_stats ? st->stats.bits_per_tone[k] : 0;
        double frac = std::clamp(snr_db / 45.0, 0.0, 1.0);
        double h = frac * plot_h;
        double y = pad_t + plot_h - h;

        if (pilot) {
            cairo_set_source_rgba(cr, 0.6, 0.6, 0.65, 0.55);
        } else if (bits >= 6) {
            cairo_set_source_rgb(cr, 0.18, 0.76, 0.49); // 64-QAM green
        } else if (bits >= 4) {
            cairo_set_source_rgb(cr, 0.21, 0.52, 0.89); // 16-QAM blue
        } else if (bits >= 2) {
            cairo_set_source_rgb(cr, 0.96, 0.65, 0.14); // QPSK amber
        } else if (bits >= 1) {
            cairo_set_source_rgb(cr, 0.88, 0.35, 0.22); // BPSK orange-red
        } else {
            cairo_set_source_rgba(cr, 0.5, 0.5, 0.5, 0.25);
        }
        if (h > 0.5) {
            cairo_rectangle(cr, x, y, bar_w, h);
            cairo_fill(cr);
        }

        if (k % 4 == 2) {
            char lbl[8];
            std::snprintf(lbl, sizeof(lbl), "T%u", static_cast<unsigned>(k));
            cairo_set_source_rgba(cr, 0.6, 0.6, 0.6, 0.9);
            cairo_move_to(cr, x - 1.0, pad_t + plot_h + 14.0);
            cairo_show_text(cr, lbl);
        }
    }
}

gboolean on_poll_tick(gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (!st->connected) return G_SOURCE_CONTINUE;

    bool dirty = false;
    bool ok = st->link.poll(0, [&](const uint8_t* data, size_t len) {
        if (len == 0) return;
        if (data[0] == kStatsMagicV2) {
            StatsSnapshot snap;
            if (deserialize_stats(data, len, snap)) {
                st->stats = snap;
                st->has_stats = true;
                st->active_codec = snap.active_voice_codec;
                st->codec_policy = snap.voice_codec_policy;
                dirty = true;
            }
            return;
        }
        auto type = static_cast<BleMsgType>(data[0]);
        if (type == BleMsgType::CallControl && len >= kCallStatePacketBytes) {
            CallState next = static_cast<CallState>(data[1]);
            st->active_codec = static_cast<VoiceCodec>(data[2]);
            st->codec_policy = static_cast<VoiceCodecPolicy>(data[3]);
            if (next != st->call_state) {
                st->call_state = next;
                if (next == CallState::Active) {
                    std::string aerr;
                    if (!st->audio.start_call(&aerr)) {
                        show_toast(st, ("PipeWire error: " + aerr).c_str());
                    }
                } else {
                    st->audio.stop_call();
                }
            }
            dirty = true;
        } else if (type == BleMsgType::Voice && len >= 4) {
            if (st->codec.decode_payload(data[1], data + 3, len - 3, st->dec_out)) {
                ++st->rx_voice_pkts;
                st->audio.push_rx_pcm(st->dec_out);
                dirty = true;
            }
        } else if (type == BleMsgType::Text && len >= 4) {
            uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
            std::string text(reinterpret_cast<const char*>(data + 3), len - 3);
            if (!is_internal_call_msg(text)) {
                append_chat_row(st, seq, false, text);
            }
        } else if (type == BleMsgType::TextAck && len >= 3) {
            uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
            for (auto it = st->chat_items.rbegin(); it != st->chat_items.rend(); ++it) {
                if (it->mine && !it->acked && it->seq == seq) {
                    it->acked = true;
                    gtk_label_set_text(GTK_LABEL(it->status_label), "Delivered");
                    break;
                }
            }
        } else if (type == BleMsgType::BulkData && len >= 4) {
            uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
            st->files.on_bulk_data(seq, data + 3, len - 3, now_ms());
            dirty = true;
        } else if (type == BleMsgType::BulkAck && len >= 3) {
            uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
            st->files.on_bulk_ack(seq, now_ms());
            dirty = true;
        }
    });

    st->files.tick(now_ms());

    if (!ok) {
        disconnect_link(st, "Serial link disconnected");
        return G_SOURCE_CONTINUE;
    }

    if (st->call_state == CallState::Active && st->audio.is_active()) {
        VoiceCodec target = (st->active_codec != VoiceCodec::None) ? st->active_codec : VoiceCodec::Opus12;
        const size_t need = VoiceCodecEngine::frame_samples_48k(target);
        while (st->audio.pop_tx_pcm(need, st->enc_in)) {
            VoiceCodec used = st->codec.encode_frame(target, st->enc_in.data(), st->enc_in.size(), st->enc_payload);
            if (used != VoiceCodec::None && !st->enc_payload.empty()) {
                st->wire_pkt.resize(3 + st->enc_payload.size());
                size_t n = make_ble_voice_packet(static_cast<uint8_t>(used), st->tx_voice_seq++,
                                                 st->enc_payload.data(), st->enc_payload.size(),
                                                 st->wire_pkt.data(), st->wire_pkt.size());
                if (n > 0 && st->link.send_packet(st->wire_pkt.data(), n)) {
                    ++st->tx_voice_pkts;
                    dirty = true;
                }
            }
        }
        gtk_level_bar_set_value(GTK_LEVEL_BAR(st->mic_meter), st->audio.tx_level());
        gtk_level_bar_set_value(GTK_LEVEL_BAR(st->spk_meter), st->audio.rx_level());
    } else {
        gtk_level_bar_set_value(GTK_LEVEL_BAR(st->mic_meter), 0.0);
        gtk_level_bar_set_value(GTK_LEVEL_BAR(st->spk_meter), 0.0);
    }

    if (dirty) update_ui_state(st);
    return G_SOURCE_CONTINUE;
}

GtkWidget* make_action_row(const char* title, const char* subtitle) {
    GtkWidget* row = adw_action_row_new();
    adw_preferences_row_set_use_markup(ADW_PREFERENCES_ROW(row), FALSE);
    adw_preferences_row_set_title(ADW_PREFERENCES_ROW(row), title);
    adw_action_row_set_subtitle(ADW_ACTION_ROW(row), subtitle);
    adw_action_row_set_subtitle_lines(ADW_ACTION_ROW(row), 1);
    return row;
}

GtkWidget* build_voice_page(AppState* st) {
    GtkWidget* clamp = adw_clamp_new();
    adw_clamp_set_maximum_size(ADW_CLAMP(clamp), 560);

    GtkWidget* box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 16);
    gtk_widget_set_margin_top(box, 16);
    gtk_widget_set_margin_bottom(box, 16);
    gtk_widget_set_margin_start(box, 16);
    gtk_widget_set_margin_end(box, 16);

    // Connection group (full-width row prevents dropdown text overflow)
    GtkWidget* conn_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(conn_group), "Modem (CDC 1 — SPLDSL Data)");
    GtkWidget* conn_box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_widget_set_margin_top(conn_box, 10);
    gtk_widget_set_margin_bottom(conn_box, 10);
    gtk_widget_set_margin_start(conn_box, 12);
    gtk_widget_set_margin_end(conn_box, 12);

    st->port_model = gtk_string_list_new(nullptr);
    st->port_dropdown = gtk_drop_down_new(G_LIST_MODEL(st->port_model), nullptr);
    gtk_widget_set_valign(st->port_dropdown, GTK_ALIGN_CENTER);
    gtk_widget_set_hexpand(st->port_dropdown, TRUE);

    GtkWidget* refresh_btn = gtk_button_new_from_icon_name("view-refresh-symbolic");
    gtk_widget_set_valign(refresh_btn, GTK_ALIGN_CENTER);
    gtk_widget_set_tooltip_text(refresh_btn, "Refresh ports");
    g_signal_connect(refresh_btn, "clicked", G_CALLBACK(on_refresh_clicked), st);

    st->connect_btn = gtk_button_new_with_label("Connect");
    gtk_widget_set_valign(st->connect_btn, GTK_ALIGN_CENTER);
    gtk_widget_add_css_class(st->connect_btn, "suggested-action");
    g_signal_connect(st->connect_btn, "clicked", G_CALLBACK(on_connect_clicked), st);

    gtk_box_append(GTK_BOX(conn_box), st->port_dropdown);
    gtk_box_append(GTK_BOX(conn_box), refresh_btn);
    gtk_box_append(GTK_BOX(conn_box), st->connect_btn);

    GtkWidget* conn_list = gtk_list_box_new();
    gtk_widget_add_css_class(conn_list, "boxed-list");
    GtkWidget* conn_row = gtk_list_box_row_new();
    gtk_list_box_row_set_selectable(GTK_LIST_BOX_ROW(conn_row), FALSE);
    gtk_list_box_row_set_activatable(GTK_LIST_BOX_ROW(conn_row), FALSE);
    gtk_list_box_row_set_child(GTK_LIST_BOX_ROW(conn_row), conn_box);
    gtk_list_box_append(GTK_LIST_BOX(conn_list), conn_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(conn_group), conn_list);
    gtk_box_append(GTK_BOX(box), conn_group);

    // Call status group
    GtkWidget* call_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(call_group), "Voice Call");
    st->call_state_row = make_action_row("Call State", "Disconnected");
    st->codec_row = make_action_row("Active Codec", "none");
    st->policy_row = make_action_row("Codec Policy (Master)", "auto");
    st->voice_link_row = make_action_row("Line Status", "Offline");
    st->voice_pkts_row = make_action_row("Voice Packets", "TX 0  /  RX 0");
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(call_group), st->call_state_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(call_group), st->codec_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(call_group), st->policy_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(call_group), st->voice_link_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(call_group), st->voice_pkts_row);
    gtk_box_append(GTK_BOX(box), call_group);

    // Call action buttons
    GtkWidget* btn_box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 12);
    gtk_widget_set_halign(btn_box, GTK_ALIGN_CENTER);

    st->call_btn = gtk_button_new_with_label("Call");
    gtk_widget_add_css_class(st->call_btn, "suggested-action");
    gtk_widget_add_css_class(st->call_btn, "pill");
    gtk_widget_set_size_request(st->call_btn, 110, 42);
    g_signal_connect(st->call_btn, "clicked", G_CALLBACK(on_call_clicked), st);

    st->answer_btn = gtk_button_new_with_label("Answer");
    gtk_widget_add_css_class(st->answer_btn, "suggested-action");
    gtk_widget_add_css_class(st->answer_btn, "pill");
    gtk_widget_set_size_request(st->answer_btn, 110, 42);
    g_signal_connect(st->answer_btn, "clicked", G_CALLBACK(on_answer_clicked), st);

    st->hangup_btn = gtk_button_new_with_label("Hang Up");
    gtk_widget_add_css_class(st->hangup_btn, "destructive-action");
    gtk_widget_add_css_class(st->hangup_btn, "pill");
    gtk_widget_set_size_request(st->hangup_btn, 110, 42);
    g_signal_connect(st->hangup_btn, "clicked", G_CALLBACK(on_hangup_clicked), st);

    gtk_box_append(GTK_BOX(btn_box), st->call_btn);
    gtk_box_append(GTK_BOX(btn_box), st->answer_btn);
    gtk_box_append(GTK_BOX(btn_box), st->hangup_btn);
    gtk_box_append(GTK_BOX(box), btn_box);

    // PipeWire level meters
    GtkWidget* meter_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(meter_group), "PipeWire Audio Levels");

    GtkWidget* mic_row = adw_action_row_new();
    adw_preferences_row_set_title(ADW_PREFERENCES_ROW(mic_row), "Microphone");
    st->mic_meter = gtk_level_bar_new_for_interval(0.0, 1.0);
    gtk_widget_set_size_request(st->mic_meter, 200, 10);
    gtk_widget_set_valign(st->mic_meter, GTK_ALIGN_CENTER);
    adw_action_row_add_suffix(ADW_ACTION_ROW(mic_row), st->mic_meter);

    GtkWidget* spk_row = adw_action_row_new();
    adw_preferences_row_set_title(ADW_PREFERENCES_ROW(spk_row), "Speaker");
    st->spk_meter = gtk_level_bar_new_for_interval(0.0, 1.0);
    gtk_widget_set_size_request(st->spk_meter, 200, 10);
    gtk_widget_set_valign(st->spk_meter, GTK_ALIGN_CENTER);
    adw_action_row_add_suffix(ADW_ACTION_ROW(spk_row), st->spk_meter);

    adw_preferences_group_add(ADW_PREFERENCES_GROUP(meter_group), mic_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(meter_group), spk_row);
    gtk_box_append(GTK_BOX(box), meter_group);

    adw_clamp_set_child(ADW_CLAMP(clamp), box);
    GtkWidget* scroll = gtk_scrolled_window_new();
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroll), GTK_POLICY_NEVER, GTK_POLICY_AUTOMATIC);
    gtk_scrolled_window_set_child(GTK_SCROLLED_WINDOW(scroll), clamp);
    return scroll;
}

GtkWidget* build_messages_page(AppState* st) {
    GtkWidget* box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 8);
    gtk_widget_set_margin_top(box, 12);
    gtk_widget_set_margin_bottom(box, 12);
    gtk_widget_set_margin_start(box, 12);
    gtk_widget_set_margin_end(box, 12);

    st->msg_scroll = gtk_scrolled_window_new();
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(st->msg_scroll), GTK_POLICY_NEVER, GTK_POLICY_AUTOMATIC);
    gtk_widget_set_vexpand(st->msg_scroll, TRUE);
    st->msg_list = gtk_list_box_new();
    gtk_widget_add_css_class(st->msg_list, "boxed-list");
    gtk_scrolled_window_set_child(GTK_SCROLLED_WINDOW(st->msg_scroll), st->msg_list);
    gtk_box_append(GTK_BOX(box), st->msg_scroll);

    GtkWidget* entry_box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    st->msg_entry = gtk_entry_new();
    gtk_entry_set_placeholder_text(GTK_ENTRY(st->msg_entry), "Send ARQ message (max 64 bytes)...");
    gtk_entry_set_max_length(GTK_ENTRY(st->msg_entry), static_cast<int>(kMaxTextPayload));
    gtk_widget_set_hexpand(st->msg_entry, TRUE);
    g_signal_connect(st->msg_entry, "activate", G_CALLBACK(on_entry_activate), st);

    st->msg_send_btn = gtk_button_new_with_label("Send");
    gtk_widget_add_css_class(st->msg_send_btn, "suggested-action");
    g_signal_connect(st->msg_send_btn, "clicked", G_CALLBACK(on_send_clicked), st);

    gtk_box_append(GTK_BOX(entry_box), st->msg_entry);
    gtk_box_append(GTK_BOX(entry_box), st->msg_send_btn);
    gtk_box_append(GTK_BOX(box), entry_box);
    return box;
}

GtkWidget* build_files_page(AppState* st) {
    GtkWidget* clamp = adw_clamp_new();
    adw_clamp_set_maximum_size(ADW_CLAMP(clamp), 560);

    GtkWidget* box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 16);
    gtk_widget_set_margin_top(box, 16);
    gtk_widget_set_margin_bottom(box, 16);
    gtk_widget_set_margin_start(box, 16);
    gtk_widget_set_margin_end(box, 16);

    GtkWidget* xfer_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(xfer_group), "File Transfer (ARQ BulkData)");

    st->file_name_row = make_action_row("Active File", "None");
    st->file_status_row = make_action_row("Status", "Waiting for Showtime");
    st->file_dir_row = make_action_row("Save Folder", st->files.download_dir().c_str());

    GtkWidget* open_btn = gtk_button_new_with_label("Open Folder");
    gtk_widget_set_valign(open_btn, GTK_ALIGN_CENTER);
    g_signal_connect(open_btn, "clicked", G_CALLBACK(on_open_folder_clicked), st);
    adw_action_row_add_suffix(ADW_ACTION_ROW(st->file_dir_row), open_btn);

    adw_preferences_group_add(ADW_PREFERENCES_GROUP(xfer_group), st->file_name_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(xfer_group), st->file_status_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(xfer_group), st->file_dir_row);
    gtk_box_append(GTK_BOX(box), xfer_group);

    st->file_progress = gtk_progress_bar_new();
    gtk_progress_bar_set_show_text(GTK_PROGRESS_BAR(st->file_progress), TRUE);
    gtk_box_append(GTK_BOX(box), st->file_progress);

    GtkWidget* btn_box = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 12);
    gtk_widget_set_halign(btn_box, GTK_ALIGN_CENTER);

    st->file_send_btn = gtk_button_new_with_label("Send File…");
    gtk_widget_add_css_class(st->file_send_btn, "suggested-action");
    gtk_widget_add_css_class(st->file_send_btn, "pill");
    gtk_widget_set_size_request(st->file_send_btn, 140, 42);
    g_signal_connect(st->file_send_btn, "clicked", G_CALLBACK(on_send_file_clicked), st);

    st->file_cancel_btn = gtk_button_new_with_label("Cancel");
    gtk_widget_add_css_class(st->file_cancel_btn, "destructive-action");
    gtk_widget_add_css_class(st->file_cancel_btn, "pill");
    gtk_widget_set_size_request(st->file_cancel_btn, 110, 42);
    g_signal_connect(st->file_cancel_btn, "clicked", G_CALLBACK(on_cancel_file_clicked), st);

    gtk_box_append(GTK_BOX(btn_box), st->file_send_btn);
    gtk_box_append(GTK_BOX(btn_box), st->file_cancel_btn);
    gtk_box_append(GTK_BOX(box), btn_box);

    GtkWidget* hist_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(hist_group), "Recent Transfers");
    st->file_history_list = gtk_list_box_new();
    gtk_widget_add_css_class(st->file_history_list, "boxed-list");
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(hist_group), st->file_history_list);
    gtk_box_append(GTK_BOX(box), hist_group);

    adw_clamp_set_child(ADW_CLAMP(clamp), box);
    GtkWidget* scroll = gtk_scrolled_window_new();
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroll), GTK_POLICY_NEVER, GTK_POLICY_AUTOMATIC);
    gtk_scrolled_window_set_child(GTK_SCROLLED_WINDOW(scroll), clamp);
    return scroll;
}

GtkWidget* build_line_page(AppState* st) {
    GtkWidget* clamp = adw_clamp_new();
    adw_clamp_set_maximum_size(ADW_CLAMP(clamp), 560);

    GtkWidget* box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 16);
    gtk_widget_set_margin_top(box, 16);
    gtk_widget_set_margin_bottom(box, 16);
    gtk_widget_set_margin_start(box, 16);
    gtk_widget_set_margin_end(box, 16);

    GtkWidget* group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(group), "DSL Line Telemetry");
    st->line_state_row = make_action_row("Link State", "Offline");
    st->line_phy_row = make_action_row("PHY Mode", "--");
    st->line_rate_row = make_action_row("Raw Rate (TX / RX)", "--");
    st->line_snr_row = make_action_row("SNR", "--");
    st->line_atten_row = make_action_row("Attenuation", "--");
    st->line_rtt_row = make_action_row("RTT", "--");
    st->line_tones_row = make_action_row("Loaded Tones", "--");
    st->line_err_row = make_action_row("Errors", "--");
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_state_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_phy_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_rate_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_snr_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_atten_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_rtt_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_tones_row);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(group), st->line_err_row);
    gtk_box_append(GTK_BOX(box), group);

    GtkWidget* chart_group = adw_preferences_group_new();
    adw_preferences_group_set_title(ADW_PREFERENCES_GROUP(chart_group), "Per-Tone SNR &amp; Bit-Loading (T02..T29)");
    st->tone_chart = gtk_drawing_area_new();
    gtk_widget_set_size_request(st->tone_chart, -1, 180);
    gtk_drawing_area_set_draw_func(GTK_DRAWING_AREA(st->tone_chart), draw_tone_chart, st, nullptr);
    GtkWidget* frame = gtk_frame_new(nullptr);
    gtk_frame_set_child(GTK_FRAME(frame), st->tone_chart);
    adw_preferences_group_add(ADW_PREFERENCES_GROUP(chart_group), frame);
    gtk_box_append(GTK_BOX(box), chart_group);

    adw_clamp_set_child(ADW_CLAMP(clamp), box);
    GtkWidget* scroll = gtk_scrolled_window_new();
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroll), GTK_POLICY_NEVER, GTK_POLICY_AUTOMATIC);
    gtk_scrolled_window_set_child(GTK_SCROLLED_WINDOW(scroll), clamp);
    return scroll;
}

void on_activate(GtkApplication* app, gpointer user) {
    auto* st = static_cast<AppState*>(user);

    std::string aerr;
    if (!st->audio.init(st->input_node, st->output_node, &aerr)) {
        g_warning("PipeWire init failed: %s", aerr.c_str());
    }
    st->files.set_callbacks(
        [st](uint16_t seq, const uint8_t* data, size_t len) {
            return st->connected && st->link.send_bulk(seq, data, len);
        },
        [st](const TransferHistoryItem& item) {
            append_file_history_row(st, item);
            std::string toast = item.filename + ": " + item.note;
            show_toast(st, toast.c_str());
            update_ui_state(st);
        });

    st->window = adw_application_window_new(app);
    gtk_window_set_title(GTK_WINDOW(st->window), "SPLDSL");
    gtk_window_set_default_size(GTK_WINDOW(st->window), 680, 700);

    GtkWidget* toolbar = adw_toolbar_view_new();
    GtkWidget* header = adw_header_bar_new();
    GtkWidget* stack = adw_view_stack_new();
    GtkWidget* switcher = adw_view_switcher_new();
    adw_view_switcher_set_stack(ADW_VIEW_SWITCHER(switcher), ADW_VIEW_STACK(stack));
    adw_view_switcher_set_policy(ADW_VIEW_SWITCHER(switcher), ADW_VIEW_SWITCHER_POLICY_WIDE);
    adw_header_bar_set_title_widget(ADW_HEADER_BAR(header), switcher);
    adw_toolbar_view_add_top_bar(ADW_TOOLBAR_VIEW(toolbar), header);

    st->ring_banner = adw_banner_new("Incoming voice call");
    adw_banner_set_button_label(ADW_BANNER(st->ring_banner), "Answer");
    g_signal_connect(st->ring_banner, "button-clicked", G_CALLBACK(on_answer_clicked), st);
    adw_toolbar_view_add_top_bar(ADW_TOOLBAR_VIEW(toolbar), st->ring_banner);

    AdwViewStackPage* p_voice = adw_view_stack_add_titled_with_icon(
        ADW_VIEW_STACK(stack), build_voice_page(st), "voice", "Voice", "call-start-symbolic");
    (void)p_voice;
    adw_view_stack_add_titled_with_icon(
        ADW_VIEW_STACK(stack), build_messages_page(st), "messages", "Messages", "mail-message-new-symbolic");
    adw_view_stack_add_titled_with_icon(
        ADW_VIEW_STACK(stack), build_files_page(st), "files", "Files", "folder-documents-symbolic");
    adw_view_stack_add_titled_with_icon(
        ADW_VIEW_STACK(stack), build_line_page(st), "line", "Line", "network-transmit-receive-symbolic");

    st->toast_overlay = adw_toast_overlay_new();
    adw_toast_overlay_set_child(ADW_TOAST_OVERLAY(st->toast_overlay), stack);
    adw_toolbar_view_set_content(ADW_TOOLBAR_VIEW(toolbar), st->toast_overlay);
    adw_application_window_set_content(ADW_APPLICATION_WINDOW(st->window), toolbar);

    refresh_ports(st, st->initial_port);
    if (!st->initial_port.empty()) {
        connect_to_path(st, st->initial_port);
    } else if (!st->codec.has_codec2()) {
        show_toast(st, "Built without libcodec2 (falls back to Opus 6k)");
    }

    update_ui_state(st);
    st->poll_timer_id = g_timeout_add(15, on_poll_tick, st);
    gtk_window_present(GTK_WINDOW(st->window));
}

void on_shutdown(GApplication*, gpointer user) {
    auto* st = static_cast<AppState*>(user);
    if (st->poll_timer_id) {
        g_source_remove(st->poll_timer_id);
        st->poll_timer_id = 0;
    }
    st->audio.shutdown();
    st->link.close();
}

} // namespace

int main(int argc, char** argv) {
    AppState st;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--port" && i + 1 < argc) {
            st.initial_port = argv[++i];
        } else if (a == "--input-node" && i + 1 < argc) {
            st.input_node = argv[++i];
        } else if (a == "--output-node" && i + 1 < argc) {
            st.output_node = argv[++i];
        } else if (a == "--help" || a == "-h") {
            std::printf("SPLDSL Host Companion (GTK4 + libadwaita + PipeWire)\n"
                        "Usage: %s [--port /dev/ttyACM1] [--input-node <name>] [--output-node <name>]\n",
                        argv[0]);
            return 0;
        }
    }

    AdwApplication* app = adw_application_new("win.splatink.spldsl", G_APPLICATION_NON_UNIQUE);
    g_signal_connect(app, "activate", G_CALLBACK(on_activate), &st);
    g_signal_connect(app, "shutdown", G_CALLBACK(on_shutdown), &st);
    int status = g_application_run(G_APPLICATION(app), 1, argv);
    g_object_unref(app);
    return status;
}
