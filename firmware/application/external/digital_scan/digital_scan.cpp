// SPDX-License-Identifier: GPL-2.0-or-later
#include "digital_scan.hpp"

#include <cstdio>
#include <cstring>

using namespace portapack;

namespace {

constexpr ui::DigitalScanView::BandPreset kBands[] = {
    {"Cur+2M",  0LL,           2'000'000LL,   true},
    {"VHF Ham", 144'000'000LL, 148'000'000LL, false},
    {"VHF Com", 148'000'000LL, 174'000'000LL, false},
    {"UHF Ham", 430'000'000LL, 440'000'000LL, false},
    {"UHF Com", 450'000'000LL, 470'000'000LL, false},
};
constexpr uint8_t kNumBands = static_cast<uint8_t>(sizeof(kBands) / sizeof(kBands[0]));

constexpr int64_t kStepsHz[] = {12'500LL, 6'250LL, 25'000LL};
constexpr const char* kStepLabels[] = {"12.5k", "6.25k", "25k"};
constexpr uint8_t kNumSteps = static_cast<uint8_t>(sizeof(kStepsHz) / sizeof(kStepsHz[0]));

const char* proto_short_name(uint8_t proto) {
    switch (proto) {
        case DigitalScanIPC::PROTO_DMR:  return "DMR";
        case DigitalScanIPC::PROTO_P25:  return "P25";
        case DigitalScanIPC::PROTO_YSF:  return "YSF";
        case DigitalScanIPC::PROTO_NXDN: return "NXDN";
        case DigitalScanIPC::PROTO_M17:  return "M17";
        default:                         return "----";
    }
}

ui::Color proto_color(uint8_t proto) {
    switch (proto) {
        case DigitalScanIPC::PROTO_DMR:  return ui::Color::cyan();
        case DigitalScanIPC::PROTO_P25:  return ui::Color::green();
        case DigitalScanIPC::PROTO_YSF:  return ui::Color::yellow();
        case DigitalScanIPC::PROTO_NXDN: return ui::Color::orange();
        case DigitalScanIPC::PROTO_M17:  return ui::Color::magenta();
        default:                         return ui::Color::light_grey();
    }
}

const char* dmr_subtype_name(uint8_t st) {
    switch (st) {
        case 0: return "BS VOICE";
        case 1: return "BS DATA";
        case 2: return "MS VOICE";
        case 3: return "MS DATA";
        case 4: return "DMO1 VOX";
        case 5: return "DMO1 DAT";
        case 6: return "DMO2 VOX";
        case 7: return "DMO2 DAT";
        default: return "SYNC";
    }
}

const char* dmr_dt_name(uint8_t dt) {
    switch (dt) {
        case 0:  return "PI";
        case 1:  return "VLC";
        case 2:  return "TLC";
        case 3:  return "CSBK";
        case 4:  return "MBCH";
        case 5:  return "MBCC";
        case 6:  return "DHDR";
        case 7:  return "R1/2";
        case 8:  return "R3/4";
        case 9:  return "IDLE";
        case 10: return "R1/1";
        default: return "DAT";
    }
}

const char* p25_duid_name(uint8_t duid) {
    switch (duid) {
        case 0x0: return "HDU";
        case 0x3: return "TDU";
        case 0x5: return "LDU1";
        case 0x7: return "TSDU";
        case 0xA: return "LDU2";
        case 0xC: return "PDU";
        case 0xF: return "TDULC";
        default:  return "FRM";
    }
}

const char* nxdn_ch_name(uint8_t st) {
    const uint8_t rfch = (st >> 2) & 0x03U;
    switch (rfch) {
        case 0: return "RCCH";
        case 1: return "RTCH";
        case 2: return "RDCH";
        case 3: return "RTCH_C";
        default: return "CH";
    }
}

const char* m17_subtype_name(uint8_t st) {
    switch (st) {
        case 0: return "LSF";
        case 1: return "STREAM";
        case 2: return "PACKET";
        default: return "SYNC";
    }
}

void format_freq_mhz(int64_t freq_hz, char* out, size_t n) {
    const int64_t mhz = freq_hz / 1'000'000LL;
    const int64_t rem = (freq_hz % 1'000'000LL) / 100LL;  // 4 casas decimais
    std::snprintf(out, n, "%3lld.%04lld",
                  static_cast<long long>(mhz),
                  static_cast<long long>(rem < 0 ? -rem : rem));
}

void format_detail(const ui::DigitalHitEntry& e, char* out, size_t n) {
    switch (e.proto) {
        case DigitalScanIPC::PROTO_DMR:
            if (e.param2 != 0xFFU) {
                std::snprintf(out, n, "CC:%02u %-4s",
                              static_cast<unsigned>(e.param1 & 0x0FU),
                              dmr_dt_name(e.param2));
            } else {
                std::snprintf(out, n, "%-8s", dmr_subtype_name(e.subtype));
            }
            break;

        case DigitalScanIPC::PROTO_P25:
            std::snprintf(out, n, "NAC:%03X %-4s",
                          static_cast<unsigned>(e.param1 & 0xFFFU),
                          p25_duid_name(e.subtype));
            break;

        case DigitalScanIPC::PROTO_YSF:
            std::snprintf(out, n, "C4FM 4FSK");
            break;

        case DigitalScanIPC::PROTO_NXDN:
            std::snprintf(out, n, "%-4s %s",
                          nxdn_ch_name(e.subtype),
                          (e.subtype & 0x10U) ? "UL" : "DL");
            break;

        case DigitalScanIPC::PROTO_M17:
            std::snprintf(out, n, "%-6s", m17_subtype_name(e.subtype));
            break;

        default:
            std::snprintf(out, n, "--");
            break;
    }
}

}  // namespace

namespace ui {

DigitalScanIPC DigitalScanView::ipc_{};

// ======================== DigitalScanDashboard ========================

void DigitalScanDashboard::set_live_state(uint8_t rssi,
                                          uint8_t squelch,
                                          uint8_t fsk4_act,
                                          bool carrier,
                                          bool scanning,
                                          bool hold,
                                          bool bb_ok,
                                          const char* band_label,
                                          const char* step_label,
                                          const char* scan_state_label) {
    rssi_       = rssi;
    squelch_    = squelch;
    fsk4_act_   = fsk4_act;
    carrier_    = carrier;
    scanning_   = scanning;
    hold_       = hold;
    bb_ok_      = bb_ok;
    band_label_ = band_label;
    step_label_ = step_label;
    scan_state_ = scan_state_label;
    set_dirty();
}

void DigitalScanDashboard::on_detection(const DigitalHitEntry& entry) {
    active_     = entry;
    has_active_ = true;

    if (entry.proto < 6U) {
        ++proto_counts_[entry.proto];
    }

    // Atualiza entrada existente se mesma frequência + mesmo protocolo
    for (size_t i = 0; i < history_count_; ++i) {
        if (history_[i].freq_hz == entry.freq_hz &&
            history_[i].proto == entry.proto) {
            DigitalHitEntry updated = entry;
            updated.hit_count       = static_cast<uint16_t>(history_[i].hit_count + 1U);
            // Preserva Color Code caso a detecção atual seja Voice burst (param2 == 0xFF)
            if (entry.proto == DigitalScanIPC::PROTO_DMR &&
                entry.param2 == 0xFFU &&
                history_[i].param2 != 0xFFU) {
                updated.param1 = history_[i].param1;
                updated.param2 = history_[i].param2;
            }
            for (size_t j = i; j > 0; --j) {
                history_[j] = history_[j - 1];
            }
            history_[0] = updated;
            set_dirty();
            return;
        }
    }

    // Insere no topo do histórico
    const size_t limit = (history_count_ < kMaxHistory) ? history_count_ : (kMaxHistory - 1U);
    for (size_t j = limit; j > 0; --j) {
        history_[j] = history_[j - 1];
    }
    history_[0] = entry;
    if (history_count_ < kMaxHistory) {
        ++history_count_;
    }
    set_dirty();
}

void DigitalScanDashboard::clear_active_only() {
    has_active_ = false;
    set_dirty();
}

void DigitalScanDashboard::clear_all() {
    has_active_    = false;
    history_count_ = 0U;
    for (size_t i = 0; i < 6U; ++i) {
        proto_counts_[i] = 0U;
    }
    set_dirty();
}

void DigitalScanDashboard::paint(Painter& painter) {
    const Rect r = screen_rect();
    painter.fill_rectangle(r, Color::black());

    const Coord card_h = 84;
    const Coord cnt_h  = 16;

    const Rect card_rect{r.left() + 2, r.top() + 2, r.width() - 4, card_h};
    const Rect cnt_rect{r.left() + 2, card_rect.bottom() + 2, r.width() - 4, cnt_h};
    const Rect hist_rect{r.left() + 2, cnt_rect.bottom() + 2, r.width() - 4,
                         r.bottom() - (cnt_rect.bottom() + 4)};

    draw_main_card(painter, card_rect);
    draw_counters_bar(painter, cnt_rect);
    if (hist_rect.height() >= 20) {
        draw_history(painter, hist_rect);
    }
}

void DigitalScanDashboard::draw_main_card(Painter& painter, Rect area) {
    const Color border = has_active_ ? proto_color(active_.proto)
                                     : (carrier_ ? Color::yellow() : Color::dark_grey());
    painter.fill_rectangle(area, Color{12, 16, 24});
    painter.draw_rectangle(area, border);

    const Style st_big{font::fixed_8x16, Color{12, 16, 24},
                       has_active_ ? proto_color(active_.proto) : Color::light_grey()};
    const Style st_sub{font::fixed_8x16, Color{12, 16, 24}, Color::white()};
    const Style st_sm{font::fixed_5x8, Color{12, 16, 24}, Color::light_grey()};
    const Style st_hi{font::fixed_5x8, Color{12, 16, 24}, Color::cyan()};

    char line1[40]{};
    char line2[48]{};

    if (!bb_ok_) {
        painter.draw_string({area.left() + 6, area.top() + 6}, st_big, "BASEBAND ERR");
        painter.draw_string({area.left() + 6, area.top() + 26}, st_sm,
                            "Requires Mayhem n_261231+ (API v5)");
    } else if (has_active_) {
        const char* pname = proto_short_name(active_.proto);
        const char* sub   = "";
        switch (active_.proto) {
            case DigitalScanIPC::PROTO_DMR:  sub = dmr_subtype_name(active_.subtype); break;
            case DigitalScanIPC::PROTO_P25:  sub = p25_duid_name(active_.subtype); break;
            case DigitalScanIPC::PROTO_YSF:  sub = "C4FM"; break;
            case DigitalScanIPC::PROTO_NXDN: sub = nxdn_ch_name(active_.subtype); break;
            case DigitalScanIPC::PROTO_M17:  sub = m17_subtype_name(active_.subtype); break;
            default: break;
        }
        std::snprintf(line1, sizeof(line1), "%-4s %s", pname, sub);
        painter.draw_string({area.left() + 6, area.top() + 5}, st_big, line1);

        // Metadados detalhados
        switch (active_.proto) {
            case DigitalScanIPC::PROTO_DMR:
                if (active_.param2 != 0xFFU) {
                    std::snprintf(line2, sizeof(line2), "CC:%02u DT:%-4s POL:%c SYNC:%u%%",
                                  static_cast<unsigned>(active_.param1 & 0x0FU),
                                  dmr_dt_name(active_.param2),
                                  (active_.polarity >= 0) ? '+' : '-',
                                  static_cast<unsigned>(active_.score));
                } else {
                    std::snprintf(line2, sizeof(line2), "VOICE BURST   POL:%c SYNC:%u%%",
                                  (active_.polarity >= 0) ? '+' : '-',
                                  static_cast<unsigned>(active_.score));
                }
                break;

            case DigitalScanIPC::PROTO_P25:
                std::snprintf(line2, sizeof(line2), "NAC:0x%03X DUID:%X POL:%c SYNC:%u%%",
                              static_cast<unsigned>(active_.param1 & 0xFFFU),
                              static_cast<unsigned>(active_.subtype & 0x0FU),
                              (active_.polarity >= 0) ? '+' : '-',
                              static_cast<unsigned>(active_.score));
                break;

            case DigitalScanIPC::PROTO_YSF:
                std::snprintf(line2, sizeof(line2), "YAESU FUSION  POL:%c SYNC:%u%%",
                              (active_.polarity >= 0) ? '+' : '-',
                              static_cast<unsigned>(active_.score));
                break;

            case DigitalScanIPC::PROTO_NXDN:
                std::snprintf(line2, sizeof(line2), "LICH:0x%02X %s  POL:%c SYNC:%u%%",
                              static_cast<unsigned>(active_.param1 & 0xFFU),
                              (active_.subtype & 0x10U) ? "UL" : "DL",
                              (active_.polarity >= 0) ? '+' : '-',
                              static_cast<unsigned>(active_.score));
                break;

            case DigitalScanIPC::PROTO_M17:
                std::snprintf(line2, sizeof(line2), "M17 4FSK      POL:%c SYNC:%u%%",
                              (active_.polarity >= 0) ? '+' : '-',
                              static_cast<unsigned>(active_.score));
                break;

            default:
                break;
        }
        painter.draw_string({area.left() + 6, area.top() + 25}, st_hi, line2);
    } else {
        std::snprintf(line1, sizeof(line1), "%s",
                      scanning_ ? "SCANNING 4FSK..." : (carrier_ ? "CARRIER (NO SYNC)" : "MONITORING 4FSK"));
        painter.draw_string({area.left() + 6, area.top() + 5}, st_sub, line1);
        painter.draw_string({area.left() + 6, area.top() + 25}, st_sm,
                            "DMR | P25 | YSF | NXDN | M17");
    }

    // Linha de estado do scanner (Band / Step / State / Hold)
    char scan_info[56]{};
    std::snprintf(scan_info, sizeof(scan_info), "BND:%-7s STP:%-5s %s%s",
                  band_label_, step_label_, scan_state_, hold_ ? " [HOLD]" : "");
    painter.draw_string({area.left() + 6, area.top() + 40}, st_sm, scan_info);

    // Barra de RSSI + marcador de Squelch + atividade 4FSK
    const Coord bar_x = area.left() + 6;
    const Coord bar_y = area.top() + 54;
    const Coord bar_w = area.width() - 12;
    const Coord bar_h = 10;

    painter.fill_rectangle({bar_x, bar_y, bar_w, bar_h}, Color{28, 32, 42});
    const Coord fill_w = static_cast<Coord>((static_cast<int32_t>(bar_w) * rssi_) / 100);
    if (fill_w > 0) {
        const Color bar_col = has_active_ ? proto_color(active_.proto)
                                          : (carrier_ ? Color::green() : Color::dark_cyan());
        painter.fill_rectangle({bar_x, bar_y, fill_w, bar_h}, bar_col);
    }
    const Coord sq_x = bar_x + static_cast<Coord>((static_cast<int32_t>(bar_w) * squelch_) / 100);
    painter.fill_rectangle({sq_x, bar_y - 1, 2, bar_h + 2}, Color::red());

    char rssi_txt[48]{};
    std::snprintf(rssi_txt, sizeof(rssi_txt), "RSSI:%3u%%  SQ:%2u%%  MOD:%3u%%",
                  static_cast<unsigned>(rssi_),
                  static_cast<unsigned>(squelch_),
                  static_cast<unsigned>(fsk4_act_));
    painter.draw_string({area.left() + 6, area.top() + 68}, st_sm, rssi_txt);
}

void DigitalScanDashboard::draw_counters_bar(Painter& painter, Rect area) {
    painter.fill_rectangle(area, Color{18, 22, 30});
    const Style st{font::fixed_5x8, Color{18, 22, 30}, Color::white()};

    char buf[64]{};
    std::snprintf(buf, sizeof(buf), "DMR:%lu P25:%lu YSF:%lu NXD:%lu M17:%lu",
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_DMR]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_P25]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_YSF]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_NXDN]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_M17]));
    painter.draw_string({area.left() + 4, area.top() + 4}, st, buf);
}

void DigitalScanDashboard::draw_history(Painter& painter, Rect area) {
    painter.draw_rectangle(area, Color::dark_grey());
    const Style st_hdr{font::fixed_5x8, Color::black(), Color::light_grey()};

    const bool wide = (area.width() >= 280);
    painter.draw_string({area.left() + 4, area.top() + 3}, st_hdr,
                        wide ? "FREQ(MHz)  MODE  DETAIL       RSSI HIT"
                             : "FREQ(MHz) MODE DETAIL     S");
    painter.draw_hline({area.left() + 1, area.top() + 13}, area.width() - 2, Color::dark_grey());

    const Coord row_h    = 11;
    const Coord start_y  = area.top() + 16;
    const int32_t avail  = (area.bottom() - start_y - 2) / row_h;
    const size_t max_vis = (avail > 0) ? static_cast<size_t>(avail) : 0U;

    for (size_t i = 0; i < history_count_ && i < max_vis; ++i) {
        const DigitalHitEntry& e = history_[i];
        char fbuf[16]{};
        char dbuf[20]{};
        char row[64]{};

        format_freq_mhz(e.freq_hz, fbuf, sizeof(fbuf));
        format_detail(e, dbuf, sizeof(dbuf));

        if (wide) {
            std::snprintf(row, sizeof(row), "%-9s %-4s %-12s %3u%% %3u",
                          fbuf, proto_short_name(e.proto), dbuf,
                          static_cast<unsigned>(e.rssi),
                          static_cast<unsigned>(e.hit_count));
        } else {
            std::snprintf(row, sizeof(row), "%-9s %-4s %-10.10s %2u",
                          fbuf, proto_short_name(e.proto), dbuf,
                          static_cast<unsigned>(e.rssi));
        }

        const Style st_row{font::fixed_5x8, Color::black(), proto_color(e.proto)};
        painter.draw_string({area.left() + 4, start_y + static_cast<Coord>(i) * row_h}, st_row, row);
    }
}

// ======================== DigitalScanView ========================

DigitalScanView::DigitalScanView(NavigationView& nav)
    : nav_{nav} {
    const Coord sw = static_cast<Coord>(UI_POS_MAXWIDTH);
    const Coord sh = static_cast<Coord>(UI_POS_MAXHEIGHT - 16);

    // Layout responsivo para 320x480 (PortaRF) e 240x320 (H2/H4M)
    if (sw >= 300) {
        btn_scan.set_parent_rect({50, 19, 52, 18});
        btn_band.set_parent_rect({106, 19, 56, 18});
        btn_step.set_parent_rect({166, 19, 48, 18});
        btn_hold.set_parent_rect({218, 19, 48, 18});
        btn_clear.set_parent_rect({270, 19, 48, 18});
        add_children({
            &field_frequency, &top_labels, &field_rf_amp, &field_lna, &field_vga,
            &field_squelch, &btn_scan, &btn_band, &btn_step, &btn_hold, &btn_clear,
            &dashboard,
        });
    } else {
        btn_scan.set_parent_rect({46, 19, 46, 18});
        btn_band.set_parent_rect({94, 19, 48, 18});
        btn_step.set_parent_rect({144, 19, 46, 18});
        btn_hold.set_parent_rect({192, 19, 46, 18});
        add_children({
            &field_frequency, &top_labels, &field_rf_amp, &field_lna, &field_vga,
            &field_squelch, &btn_scan, &btn_band, &btn_step, &btn_hold,
            &dashboard,
        });
    }

    dashboard.set_parent_rect({0, 40, sw, static_cast<Coord>(sh - 40)});

    // Inicializa IPC em memória estática (BSS)
    std::memset(&ipc_, 0, sizeof(ipc_));
    ipc_.squelch_threshold = 28U;
    ipc_.tune_seq          = tune_seq_;

    // Configura rádio (usa deslocamento padrão -fs/4 para o decimador FS4)
    receiver_model.set_use_quarter_rate_offset(true);
    receiver_model.set_sampling_rate(DigitalScanIPC::kBasebandSampleRate);
    receiver_model.set_baseband_bandwidth(DigitalScanIPC::kBasebandBandwidth);

    field_frequency.set_value(DigitalScanIPC::kDefaultFrequencyHz);
    field_rf_amp.set_value(0);
    field_lna.set_value(32);
    field_vga.set_value(30);

    field_frequency.on_change = [this](rf::Frequency f) {
        current_freq_hz_ = f;
        if (kBands[band_idx_].relative_to_current && !scanning_) {
            scan_start_hz_ = f;
            scan_end_hz_   = f + kBands[band_idx_].end_hz;
        }
        ++tune_seq_;
        ipc_.tune_seq = tune_seq_;
        __DMB();
        baseband::signal();
    };

    field_squelch.set_value(28);
    field_squelch.on_change = [this](int32_t v) {
        apply_squelch(v);
    };

    btn_scan.on_select  = [this](Button&) { toggle_scan(); };
    btn_band.on_select  = [this](Button&) { cycle_band(); };
    btn_step.on_select  = [this](Button&) { cycle_step(); };
    btn_hold.on_select  = [this](Button&) { toggle_hold(); };
    btn_clear.on_select = [this](Button&) { clear_log(); };

    // Inicia baseband M4 embutido no .ppmp
    bb_ok_ = baseband::run_image(ipc_);
    if (bb_ok_) {
        receiver_model.enable();
    }

    dashboard.set_live_state(0, 28, 0, false, false, false, bb_ok_,
                             kBands[band_idx_].name, kStepLabels[step_idx_],
                             scan_state_text());
}

DigitalScanView::~DigitalScanView() {
    receiver_model.disable();
    baseband::shutdown();
    Theme::destroy();
}

void DigitalScanView::focus() {
    field_frequency.focus();
}

void DigitalScanView::apply_squelch(int32_t value) {
    if (value < 0) value = 0;
    if (value > 99) value = 99;
    ipc_.squelch_threshold = static_cast<uint8_t>(value);
    __DMB();
    baseband::signal();
}

void DigitalScanView::tune_to(int64_t freq_hz, bool update_field) {
    current_freq_hz_ = freq_hz;
    if (update_field) {
        field_frequency.set_value(freq_hz);
    } else {
        receiver_model.set_target_frequency(freq_hz);
    }
    ++tune_seq_;
    ipc_.tune_seq = tune_seq_;
    __DMB();
    baseband::signal();
}

void DigitalScanView::toggle_scan() {
    scanning_ = !scanning_;
    btn_scan.set_text(scanning_ ? "Stop" : "Scan");

    if (scanning_) {
        const BandPreset& b = kBands[band_idx_];
        if (b.relative_to_current) {
            scan_start_hz_ = current_freq_hz_;
            scan_end_hz_   = current_freq_hz_ + b.end_hz;
        } else {
            scan_start_hz_ = b.start_hz;
            scan_end_hz_   = b.end_hz;
            if (current_freq_hz_ < scan_start_hz_ || current_freq_hz_ > scan_end_hz_) {
                tune_to(scan_start_hz_, true);
            }
        }
        scan_state_  = ScanState::Stepping;
        state_ticks_ = 0U;
    } else {
        scan_state_  = ScanState::Idle;
        state_ticks_ = 0U;
    }
}

void DigitalScanView::cycle_band() {
    band_idx_ = static_cast<uint8_t>((band_idx_ + 1U) % kNumBands);
    const BandPreset& b = kBands[band_idx_];
    if (b.relative_to_current) {
        scan_start_hz_ = current_freq_hz_;
        scan_end_hz_   = current_freq_hz_ + b.end_hz;
    } else {
        scan_start_hz_ = b.start_hz;
        scan_end_hz_   = b.end_hz;
        tune_to(scan_start_hz_, true);
    }
}

void DigitalScanView::cycle_step() {
    step_idx_ = static_cast<uint8_t>((step_idx_ + 1U) % kNumSteps);
    btn_step.set_text(kStepLabels[step_idx_]);
}

void DigitalScanView::toggle_hold() {
    hold_ = !hold_;
    btn_hold.set_text(hold_ ? "HOLD*" : "Hold");
    // No ecrã 240x320 sem botão Clear dedicado, sair do Hold limpa apenas a trava se sem sinal
    if (!hold_ && !ipc_.carrier_active) {
        dashboard.clear_active_only();
    }
}

void DigitalScanView::clear_log() {
    dashboard.clear_all();
}

const char* DigitalScanView::scan_state_text() const {
    if (!scanning_) return "MON";
    switch (scan_state_) {
        case ScanState::Stepping:      return "STEP";
        case ScanState::DwellCarrier:  return "DWELL";
        case ScanState::LockedDigital: return "LOCK!";
        default:                       return "MON";
    }
}

void DigitalScanView::on_baseband_event() {
    uint32_t rd = ipc_.read_idx;
    const uint32_t wr = ipc_.write_idx;
    __DMB();

    while (rd != wr) {
        const DigitalScanIPC::Detection det = ipc_.ring[rd & (DigitalScanIPC::kRingSize - 1U)];
        ++rd;

        // Ignora pacotes que ainda eram do canal anterior antes da sintonia assentar
        if (det.tune_seq != tune_seq_) {
            continue;
        }

        DigitalHitEntry entry{};
        entry.freq_hz   = current_freq_hz_;
        entry.proto     = det.proto;
        entry.subtype   = det.subtype;
        entry.rssi      = det.rssi;
        entry.score     = det.score;
        entry.param1    = det.param1;
        entry.param2    = det.param2;
        entry.polarity  = det.polarity;
        entry.hit_count = 1U;

        dashboard.on_detection(entry);
        active_timeout_ticks_ = 180U;  // ~3 segundos a 60 Hz

        if (scanning_) {
            scan_state_  = ScanState::LockedDigital;
            state_ticks_ = 0U;
        }
    }

    __DMB();
    ipc_.read_idx = rd;
}

void DigitalScanView::tick_scanner() {
    if (!scanning_ || hold_) {
        return;
    }

    const bool carrier = (ipc_.carrier_active != 0U);
    ++state_ticks_;

    switch (scan_state_) {
        case ScanState::Stepping:
            // Espera ~50 ms (3 ticks) para o sintetizador e RSSI assentarem no canal
            if (state_ticks_ >= 3U) {
                if (carrier) {
                    scan_state_  = ScanState::DwellCarrier;
                    state_ticks_ = 0U;
                } else {
                    int64_t next_f = current_freq_hz_ + kStepsHz[step_idx_];
                    if (next_f > scan_end_hz_) {
                        next_f = scan_start_hz_;
                    }
                    tune_to(next_f, true);
                    state_ticks_ = 0U;
                }
            }
            break;

        case ScanState::DwellCarrier:
            // Aguarda até ~800 ms (48 ticks) tentando fechar SYNC digital
            if (!carrier || state_ticks_ >= 48U) {
                int64_t next_f = current_freq_hz_ + kStepsHz[step_idx_];
                if (next_f > scan_end_hz_) {
                    next_f = scan_start_hz_;
                }
                tune_to(next_f, true);
                scan_state_  = ScanState::Stepping;
                state_ticks_ = 0U;
            }
            break;

        case ScanState::LockedDigital:
            // Segura o canal por 3 s (180 ticks) após o último quadro digital
            if (state_ticks_ >= 180U && !carrier) {
                int64_t next_f = current_freq_hz_ + kStepsHz[step_idx_];
                if (next_f > scan_end_hz_) {
                    next_f = scan_start_hz_;
                }
                tune_to(next_f, true);
                scan_state_  = ScanState::Stepping;
                state_ticks_ = 0U;
            }
            break;

        default:
            break;
    }
}

void DigitalScanView::on_framesync() {
    if (!bb_ok_) {
        return;
    }

    tick_scanner();

    if (active_timeout_ticks_ > 0U) {
        --active_timeout_ticks_;
        if (active_timeout_ticks_ == 0U && !hold_) {
            dashboard.clear_active_only();
        }
    }

    // Atualiza tela a ~15 Hz para manter o LCD suave
    if ((++ui_div_ & 3U) == 0U) {
        dashboard.set_live_state(
            ipc_.rssi,
            ipc_.squelch_threshold,
            ipc_.fsk4_activity,
            ipc_.carrier_active != 0U,
            scanning_,
            hold_,
            bb_ok_,
            kBands[band_idx_].name,
            kStepLabels[step_idx_],
            scan_state_text());
    }
}

}  // namespace ui

extern "C" void initialize(const standalone_application_api_t& api) {
    _api = &api;
    context = new ui::Context();
    standaloneViewMirror = new ui::StandaloneViewMirror(
        *context,
        {0, 16, static_cast<ui::Coord>(UI_POS_MAXWIDTH), static_cast<ui::Coord>(UI_POS_MAXHEIGHT - 16)});
    standaloneViewMirror->push<ui::DigitalScanView>();
}
