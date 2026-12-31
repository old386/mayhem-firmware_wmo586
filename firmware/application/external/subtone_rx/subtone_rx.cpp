// SPDX-License-Identifier: GPL-2.0-or-later
#include "subtone_rx.hpp"

#include <cstring>
#include <string_view>

using namespace portapack;

namespace ui {

namespace {

size_t append_str(char* dst, size_t max_len, size_t pos, const char* src) {
    while (*src != '\0' && (pos + 1U) < max_len) {
        dst[pos++] = *src++;
    }
    dst[pos] = '\0';
    return pos;
}

size_t append_uint(char* dst, size_t max_len, size_t pos, uint32_t value, uint8_t min_digits = 1U) {
    char tmp[12];
    size_t n = 0;
    do {
        tmp[n++] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value > 0U && n < sizeof(tmp));

    while (n < min_digits && n < sizeof(tmp)) {
        tmp[n++] = '0';
    }
    while (n > 0U && (pos + 1U) < max_len) {
        dst[pos++] = tmp[--n];
    }
    dst[pos] = '\0';
    return pos;
}

size_t format_ctcss(uint16_t tenths, char* out, size_t max_len) {
    size_t p = 0;
    if (tenths == 0U) {
        return append_str(out, max_len, p, "SEM SUBTOM");
    }
    p = append_str(out, max_len, p, "CTCSS ");
    p = append_uint(out, max_len, p, static_cast<uint32_t>(tenths / 10U));
    p = append_str(out, max_len, p, ".");
    p = append_uint(out, max_len, p, static_cast<uint32_t>(tenths % 10U));
    p = append_str(out, max_len, p, " Hz");
    return p;
}

size_t format_freq_mhz(int64_t hz, char* out, size_t max_len) {
    if (hz < 0) hz = 0;
    const uint32_t mhz = static_cast<uint32_t>(hz / 1'000'000LL);
    const uint32_t khz = static_cast<uint32_t>((hz % 1'000'000LL) / 1'000LL);
    size_t p = 0;
    if (mhz < 100U) p = append_str(out, max_len, p, " ");
    if (mhz < 10U)  p = append_str(out, max_len, p, " ");
    p = append_uint(out, max_len, p, mhz);
    p = append_str(out, max_len, p, ".");
    p = append_uint(out, max_len, p, khz, 3U);
    return p;
}

}  // namespace

/* SubtoneDashboard ******************************************************/

void SubtoneDashboard::set_live_state(uint8_t rssi,
                                      uint8_t squelch,
                                      bool carrier,
                                      uint16_t ctcss_tenths,
                                      bool hold,
                                      bool bb_ok) {
    rssi_         = rssi;
    squelch_      = squelch;
    carrier_      = carrier;
    hold_         = hold;
    bb_ok_        = bb_ok;
    active_ctcss_ = ctcss_tenths;
    if (ctcss_tenths != 0U) {
        held_ctcss_ = ctcss_tenths;
    }
    set_dirty();
}

void SubtoneDashboard::push_dtmf(char digit) {
    if (dtmf_len_ >= kMaxDtmf) {
        std::memmove(dtmf_buf_, dtmf_buf_ + 1, kMaxDtmf - 1);
        dtmf_len_ = kMaxDtmf - 1;
    }
    dtmf_buf_[dtmf_len_++] = digit;
    dtmf_buf_[dtmf_len_]   = '\0';
    set_dirty();
}

void SubtoneDashboard::push_history(const SubtoneHistoryEntry& entry) {
    const size_t move_n = (history_count_ < kMaxHistory) ? history_count_ : (kMaxHistory - 1U);
    if (move_n > 0U) {
        std::memmove(&history_[1], &history_[0], move_n * sizeof(SubtoneHistoryEntry));
    }
    history_[0] = entry;
    if (history_count_ < kMaxHistory) {
        history_count_++;
    }
    set_dirty();
}

void SubtoneDashboard::clear() {
    held_ctcss_    = 0U;
    dtmf_len_      = 0U;
    dtmf_buf_[0]   = '\0';
    history_count_ = 0U;
    set_dirty();
}

void SubtoneDashboard::draw_main_card(Painter& painter, Rect area) {
    const Coord x0 = area.left();
    const Coord y0 = area.top();
    const Coord w  = area.width();
    const Coord h  = area.height();

    const Color bg_card  = Color(20, 24, 34);
    const Color border_c = Color(56, 64, 84);
    const Color cyan_c   = Color(0, 220, 255);
    const Color blue_c   = Color(48, 120, 220);

    const uint16_t shown_ctcss = (active_ctcss_ != 0U)
                                     ? active_ctcss_
                                     : (hold_ ? held_ctcss_ : 0U);

    Color status_col       = Color::light_grey();
    const char* status_txt = "AGUARDANDO";

    if (!bb_ok_) {
        status_col = Color::red();
        status_txt = "ERRO BB";
    } else if (active_ctcss_ != 0U) {
        status_col = Color::green();
        status_txt = "SUBTOM OK";
    } else if (carrier_) {
        status_col = Color::yellow();
        status_txt = "PORTADORA";
    } else if (hold_ && held_ctcss_ != 0U) {
        status_col = cyan_c;
        status_txt = "HOLD";
    }

    painter.fill_rectangle(area, bg_card);
    painter.draw_rectangle(area, (active_ctcss_ != 0U) ? Color::green() : border_c);

    // Etiqueta de estado no canto superior esquerdo
    const Style badge_style{font::fixed_8x16(), status_col, Color::black()};
    painter.fill_rectangle({static_cast<Coord>(x0 + 4), static_cast<Coord>(y0 + 4), 96, 18}, status_col);
    painter.draw_string({static_cast<Coord>(x0 + 8), static_cast<Coord>(y0 + 5)}, badge_style, status_txt);

    // Indicação de modo HOLD e RSSI no canto superior direito
    const std::string rssi_txt = (hold_ ? "H " : "") + std::string{"S"} + to_string_dec_uint(rssi_);
    const Style s5_info{font::fixed_5x8(), bg_card, hold_ ? cyan_c : Color::light_grey()};
    const Coord info_x = static_cast<Coord>(x0 + w - static_cast<Coord>(rssi_txt.size() * 5) - 6);
    painter.draw_string({info_x, static_cast<Coord>(y0 + 8)}, s5_info, rssi_txt);

    // Leitura principal do subtom
    char tone_buf[24];
    const size_t tone_len = format_ctcss(shown_ctcss, tone_buf, sizeof(tone_buf));
    const Color tone_col  = (shown_ctcss != 0U) ? Color::white() : Color(110, 118, 136);
    const Style tone_style{font::fixed_8x16(), bg_card, tone_col};
    painter.draw_string({static_cast<Coord>(x0 + 6), static_cast<Coord>(y0 + 27)},
                        tone_style, std::string_view{tone_buf, tone_len});

    // Barra de RSSI com marcador de squelch
    const Coord bar_x = static_cast<Coord>(x0 + 6);
    const Coord bar_y = static_cast<Coord>(y0 + h - 16);
    const Coord bar_w = static_cast<Coord>(w - 12);
    const Coord bar_h = 10;

    painter.fill_rectangle({bar_x, bar_y, bar_w, bar_h}, Color(36, 40, 54));
    const Coord fill_w = static_cast<Coord>((static_cast<int>(bar_w) * static_cast<int>(rssi_)) / 100);
    if (fill_w > 0) {
        painter.fill_rectangle({bar_x, bar_y, fill_w, bar_h}, carrier_ ? Color::green() : blue_c);
    }
    const Coord sq_x = static_cast<Coord>(bar_x + (static_cast<int>(bar_w) * static_cast<int>(squelch_)) / 100);
    painter.draw_vline({sq_x, static_cast<Coord>(bar_y - 2)}, static_cast<Coord>(bar_h + 4), Color::yellow());
}

void SubtoneDashboard::draw_dtmf_bar(Painter& painter, Rect area) {
    const Coord x0 = area.left();
    const Coord y0 = area.top();
    const Color bg_card  = Color(12, 16, 24);
    const Color border_c = Color(56, 64, 84);
    const Color cyan_c   = Color(0, 220, 255);

    painter.fill_rectangle(area, bg_card);
    painter.draw_rectangle(area, border_c);

    char line[28];
    size_t p = 0;
    p = append_str(line, sizeof(line), p, "DTMF: ");
    p = append_str(line, sizeof(line), p, (dtmf_len_ > 0U) ? dtmf_buf_ : "--");

    const Style dtmf_style{font::fixed_8x16(), bg_card,
                           (dtmf_len_ > 0U) ? cyan_c : Color::light_grey()};
    painter.draw_string({static_cast<Coord>(x0 + 6), static_cast<Coord>(y0 + 4)},
                        dtmf_style, std::string_view{line, p});
}

void SubtoneDashboard::draw_history(Painter& painter, Rect area) {
    const Coord x0 = area.left();
    const Coord y0 = area.top();
    const Coord w  = area.width();
    const Coord h  = area.height();

    const Color bg_darkest = Theme::getInstance()->bg_darkest->background;
    const Color border_c   = Color(56, 64, 84);
    const Color cyan_c     = Color(0, 220, 255);

    painter.fill_rectangle(area, bg_darkest);
    painter.draw_rectangle(area, border_c);

    const Style s5_hdr{font::fixed_5x8(), bg_darkest, Color::yellow()};
    painter.draw_string({static_cast<Coord>(x0 + 5), static_cast<Coord>(y0 + 4)},
                        s5_hdr, "HISTORICO");
    painter.draw_hline({static_cast<Coord>(x0 + 2), static_cast<Coord>(y0 + 14)},
                       static_cast<Coord>(w - 4), border_c);

    const Coord list_top = static_cast<Coord>(y0 + 18);
    const int avail_h    = static_cast<int>(y0 + h - list_top - 2);
    const bool compact   = (avail_h < 120) || (w < 200);
    const int row_h      = compact ? 11 : 16;
    const size_t max_rows = (avail_h > 0) ? static_cast<size_t>(avail_h / row_h) : 0U;

    if (history_count_ == 0U && max_rows > 0U) {
        painter.draw_string({static_cast<Coord>(x0 + 6), static_cast<Coord>(list_top + 2)},
                            *Theme::getInstance()->fg_light, "Sem capturas...");
        return;
    }

    const size_t rows = (history_count_ < max_rows) ? history_count_ : max_rows;
    const bool wide   = (w >= 260);

    for (size_t i = 0; i < rows; ++i) {
        const auto& e = history_[i];
        char fbuf[16];
        char line[40];
        format_freq_mhz(e.freq_hz, fbuf, sizeof(fbuf));

        size_t p = 0;
        p = append_str(line, sizeof(line), p, fbuf);
        if (wide) {
            p = append_str(line, sizeof(line), p, " MHz  ");
        } else {
            p = append_str(line, sizeof(line), p, " ");
        }

        if (e.is_dtmf) {
            p = append_str(line, sizeof(line), p, "DTMF ");
            if ((p + 1U) < sizeof(line)) {
                line[p++] = e.dtmf_char;
                line[p]   = '\0';
            }
            if (wide) {
                p = append_str(line, sizeof(line), p, "      S");
                p = append_uint(line, sizeof(line), p, e.rssi, 2U);
            }
        } else {
            if (wide) {
                p = append_str(line, sizeof(line), p, "CTCSS ");
            }
            p = append_uint(line, sizeof(line), p, static_cast<uint32_t>(e.ctcss_tenths / 10U));
            p = append_str(line, sizeof(line), p, ".");
            p = append_uint(line, sizeof(line), p, static_cast<uint32_t>(e.ctcss_tenths % 10U));
            p = append_str(line, sizeof(line), p, "Hz");
            if (wide) {
                p = append_str(line, sizeof(line), p, " S");
                p = append_uint(line, sizeof(line), p, e.rssi, 2U);
            }
        }

        const Style row_style{compact ? font::fixed_5x8() : font::fixed_8x16(),
                              bg_darkest,
                              e.is_dtmf ? cyan_c : Color::white()};
        const Coord ry = static_cast<Coord>(list_top + static_cast<int>(i) * row_h);
        painter.draw_string({static_cast<Coord>(x0 + 6), ry}, row_style, std::string_view{line, p});
    }
}

void SubtoneDashboard::paint(Painter& painter) {
    const auto r  = screen_rect();
    const Coord x0 = r.left();
    const Coord y0 = r.top();
    const Coord w  = r.width();
    const Coord h  = r.height();

    painter.fill_rectangle(r, Theme::getInstance()->bg_darkest->background);

    const Coord pad      = 4;
    const bool landscape = (w > h);

    if (landscape) {
        // Modo horizontal (ex.: 320x240)
        const Coord left_w = static_cast<Coord>(w / 2 - pad);
        const Rect card_r{static_cast<Coord>(x0 + pad), static_cast<Coord>(y0 + pad), left_w, 68};
        const Rect dtmf_r{static_cast<Coord>(x0 + pad), static_cast<Coord>(y0 + pad + 68 + pad), left_w, 24};
        const Coord hx = static_cast<Coord>(x0 + pad + left_w + pad);
        const Rect hist_r{hx, static_cast<Coord>(y0 + pad),
                          static_cast<Coord>(w - left_w - pad * 3), static_cast<Coord>(h - pad * 2)};
        draw_main_card(painter, card_r);
        draw_dtmf_bar(painter, dtmf_r);
        draw_history(painter, hist_r);
    } else {
        // Modo vertical (320x480 PortaRF e 240x320 H2/H4M)
        const Coord inner_w = static_cast<Coord>(w - pad * 2);
        const Coord card_h  = (h >= 340) ? 72 : 66;
        const Coord dtmf_h  = 24;
        const Coord card_y  = static_cast<Coord>(y0 + pad);
        const Coord dtmf_y  = static_cast<Coord>(card_y + card_h + pad);
        const Coord hist_y  = static_cast<Coord>(dtmf_y + dtmf_h + pad);
        const Coord hist_h  = static_cast<Coord>((y0 + h) - hist_y - pad);

        draw_main_card(painter, {static_cast<Coord>(x0 + pad), card_y, inner_w, card_h});
        draw_dtmf_bar(painter, {static_cast<Coord>(x0 + pad), dtmf_y, inner_w, dtmf_h});
        if (hist_h > 24) {
            draw_history(painter, {static_cast<Coord>(x0 + pad), hist_y, inner_w, hist_h});
        }
    }
}

/* SubtoneRxView *********************************************************/

SubtoneRxIPC SubtoneRxView::ipc_{};

SubtoneRxView::SubtoneRxView(NavigationView& nav)
    : nav_{nav} {
    set_style(Theme::getInstance()->bg_darkest);

    const Coord sw = static_cast<Coord>(UI_POS_MAXWIDTH);
    const Coord sh = static_cast<Coord>(UI_POS_MAXHEIGHT - 16);

    btn_hold.set_parent_rect({static_cast<Coord>(sw - 108), 19, 50, 18});
    btn_clear.set_parent_rect({static_cast<Coord>(sw - 54), 19, 50, 18});
    dashboard.set_parent_rect({0, 40, sw, static_cast<Coord>(sh - 40)});

    add_children({
        &field_frequency,
        &top_labels,
        &field_rf_amp,
        &field_lna,
        &field_vga,
        &field_squelch,
        &btn_hold,
        &btn_clear,
        &dashboard,
    });

    field_squelch.set_value(25);
    field_squelch.on_change = [this](int32_t v) { apply_squelch(v); };
    btn_hold.on_select      = [this](Button&) { toggle_hold(); };
    btn_clear.on_select     = [this](Button&) { clear_all(); };

    // Receção NFM com desvio padrão -fs/4 (evita componente DC)
    receiver_model.set_use_quarter_rate_offset(true);
    receiver_model.set_sampling_rate(SubtoneRxIPC::kBasebandSampleRate);
    receiver_model.set_baseband_bandwidth(SubtoneRxIPC::kBasebandBandwidth);

    field_frequency.set_step(12'500LL);
    field_frequency.set_value(SubtoneRxIPC::kDefaultFrequencyHz);
    field_rf_amp.set_value(0);
    field_lna.set_value(32);
    field_vga.set_value(32);

    ipc_ = {};
    ipc_.squelch_threshold = 25U;

    bb_ok_ = baseband::run_image(ipc_);
    if (bb_ok_) {
        bb_ok_ = receiver_model.enable();
    }

    dashboard.set_live_state(0U, ipc_.squelch_threshold, false, 0U, hold_, bb_ok_);
}

SubtoneRxView::~SubtoneRxView() {
    receiver_model.disable();
    baseband::shutdown();
    Theme::destroy();
}

void SubtoneRxView::focus() {
    field_frequency.focus();
}

void SubtoneRxView::apply_squelch(int32_t value) {
    ipc_.squelch_threshold = static_cast<uint8_t>(value);
    baseband::signal();
}

void SubtoneRxView::toggle_hold() {
    hold_ = !hold_;
    dashboard.set_live_state(ipc_.rssi,
                             ipc_.squelch_threshold,
                             ipc_.carrier_active != 0U,
                             ipc_.active_ctcss_tenths,
                             hold_,
                             bb_ok_);
}

void SubtoneRxView::clear_all() {
    last_logged_ctcss_ = 0U;
    dashboard.clear();
}

void SubtoneRxView::on_baseband_event() {
    if (!baseband::is_image_running()) {
        return;
    }

    uint32_t rd       = ipc_.read_idx;
    const uint32_t wr = ipc_.write_idx;
    while (rd != wr) {
        const SubtoneRxIPC::Event ev = ipc_.ring[rd & (SubtoneRxIPC::kRingSize - 1U)];
        rd++;

        SubtoneHistoryEntry h{};
        h.freq_hz = field_frequency.value();
        h.rssi    = ev.rssi;

        if (ev.type == SubtoneRxIPC::kEventCtcss && ev.ctcss_tenths_hz != 0U) {
            if (ev.ctcss_tenths_hz != last_logged_ctcss_) {
                last_logged_ctcss_ = ev.ctcss_tenths_hz;
                h.is_dtmf          = false;
                h.ctcss_tenths     = ev.ctcss_tenths_hz;
                dashboard.push_history(h);
            }
        } else if (ev.type == SubtoneRxIPC::kEventDtmf && ev.dtmf_char != 0) {
            h.is_dtmf   = true;
            h.dtmf_char = ev.dtmf_char;
            dashboard.push_dtmf(ev.dtmf_char);
            dashboard.push_history(h);
        }
    }
    ipc_.read_idx = rd;
}

void SubtoneRxView::on_framesync() {
    // Atualiza barra de sinal e estado a ~15 Hz (60 Hz / 4)
    if (++frame_div_ < 4U) {
        return;
    }
    frame_div_ = 0U;

    if (!bb_ok_) {
        return;
    }

    const bool carrier   = (ipc_.carrier_active != 0U);
    const uint16_t ctcss = ipc_.active_ctcss_tenths;
    if (!carrier) {
        last_logged_ctcss_ = 0U;
    }

    dashboard.set_live_state(ipc_.rssi,
                             ipc_.squelch_threshold,
                             carrier,
                             ctcss,
                             hold_,
                             true);
}

}  // namespace ui

extern "C" void initialize(const standalone_application_api_t& api) {
    _api = &api;
    context = new ui::Context();
    standaloneViewMirror = new ui::StandaloneViewMirror(
        *context,
        {0, 16, static_cast<ui::Coord>(UI_POS_MAXWIDTH),
         static_cast<ui::Coord>(UI_POS_MAXHEIGHT - 16)});
    standaloneViewMirror->push<ui::SubtoneRxView>();
}
