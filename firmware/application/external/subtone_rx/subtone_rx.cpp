/*
## v1.2.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Adicionado:** áudio do canal ligado junto com a recepção, com controle de volume.

## v1.1.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Corrigido:** a tela não pisca mais; só é redesenhado o que mudou.
- **Adicionado:** leitura de DCS no painel e no histórico, com o código equivalente na polaridade invertida.
- **Alterado:** histórico mostra a frequência com 4 casas (146.5125) e o tipo do subtom também nas telas menores.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
#include "subtone_rx.hpp"

#include <cstring>
#include <string_view>

using namespace portapack;

namespace ui {

namespace {

constexpr Color kCardBg{20, 24, 34};
constexpr Color kDtmfBg{12, 16, 24};
constexpr Color kBorder{56, 64, 84};
constexpr Color kMeterBg{36, 40, 54};
constexpr Color kDimText{110, 118, 136};
constexpr Color kCyan{0, 220, 255};
constexpr Color kBlue{48, 120, 220};
constexpr Color kAmber{255, 190, 60};

size_t append_str(char* dst, size_t max_len, size_t pos, const char* src) {
    while (*src != '\0' && (pos + 1U) < max_len) {
        dst[pos++] = *src++;
    }
    dst[pos] = '\0';
    return pos;
}

size_t append_uint(char* dst, size_t max_len, size_t pos, uint32_t value, uint8_t min_digits = 1U, uint8_t base = 10U) {
    char tmp[12];
    size_t n = 0;
    do {
        tmp[n++] = static_cast<char>('0' + (value % base));
        value /= base;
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

size_t pad_to(char* dst, size_t max_len, size_t pos, size_t column) {
    while (pos < column && (pos + 1U) < max_len) {
        dst[pos++] = ' ';
    }
    dst[pos] = '\0';
    return pos;
}

size_t append_reading(char* dst, size_t max_len, size_t p, const SubtoneReading& r) {
    if (r.type == SubtoneRxIPC::kEventDcs) {
        p = append_str(dst, max_len, p, "DCS ");
        p = append_uint(dst, max_len, p, r.value, 3U, 8U);
        return append_str(dst, max_len, p, "N");
    }
    p = append_str(dst, max_len, p, "CTCSS ");
    p = append_uint(dst, max_len, p, r.value / 10U);
    p = append_str(dst, max_len, p, ".");
    p = append_uint(dst, max_len, p, r.value % 10U);
    return append_str(dst, max_len, p, " Hz");
}

// O mesmo sinal DCS lido por um rádio com a polaridade invertida
size_t append_dcs_alt(char* dst, size_t max_len, size_t p, const SubtoneReading& r) {
    p = append_str(dst, max_len, p, "=");
    p = append_uint(dst, max_len, p, r.dcs_alt, 3U, 8U);
    return append_str(dst, max_len, p, "I");
}

size_t append_freq_mhz(char* dst, size_t max_len, size_t p, int64_t hz) {
    if (hz < 0) hz = 0;
    const uint32_t mhz = static_cast<uint32_t>(hz / 1'000'000LL);
    if (mhz < 100U) p = append_str(dst, max_len, p, " ");
    if (mhz < 10U)  p = append_str(dst, max_len, p, " ");
    p = append_uint(dst, max_len, p, mhz);
    p = append_str(dst, max_len, p, ".");
    return append_uint(dst, max_len, p, static_cast<uint32_t>((hz % 1'000'000LL) / 100LL), 4U);
}

// Escreve por cima do texto anterior com fundo opaco e completa a linha até o fim da
// área. Como nada é apagado antes, a troca de texto não pisca.
void draw_line(Painter& painter, Rect area, const Style& style, std::string_view text) {
    const int    char_w = style.font.char_width();
    const size_t cols   = static_cast<size_t>(area.width() / char_w);
    if (text.size() > cols) text = text.substr(0, cols);

    painter.draw_string(area.location(), style, text);
    const int used = static_cast<int>(text.size()) * char_w;
    if (used < area.width()) {
        painter.fill_rectangle({area.left() + used, area.top(), area.width() - used, style.font.line_height()},
                               style.background);
    }
}

}  // namespace

/* SubtoneDashboard ******************************************************/

void SubtoneDashboard::mark(uint8_t parts) {
    if (parts != 0U) {
        parts_ |= parts;
        set_dirty();
    }
}

void SubtoneDashboard::set_live_state(const SubtoneLiveState& now) {
    uint8_t parts = 0U;
    if (now.rssi != live_.rssi || now.squelch != live_.squelch) {
        parts |= kPartMeter;
    }
    if (now.carrier != live_.carrier || now.hold != live_.hold) {
        parts |= kPartMeter | kPartStatus;
    }
    if (now.bb_ok != live_.bb_ok || !(now.active == live_.active)) {
        parts |= kPartStatus;
    }
    live_ = now;
    if (now.active.type != SubtoneRxIPC::kEventNone) {
        held_ = now.active;
    }
    mark(parts);
}

void SubtoneDashboard::push_dtmf(char digit) {
    if (dtmf_len_ >= kMaxDtmf) {
        std::memmove(dtmf_buf_, dtmf_buf_ + 1, kMaxDtmf - 1);
        dtmf_len_ = kMaxDtmf - 1;
    }
    dtmf_buf_[dtmf_len_++] = digit;
    dtmf_buf_[dtmf_len_]   = '\0';
    mark(kPartDtmf);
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
    mark(kPartHistory);
}

void SubtoneDashboard::clear() {
    held_          = {};
    dtmf_len_      = 0U;
    dtmf_buf_[0]   = '\0';
    history_count_ = 0U;
    mark(kPartStatus | kPartDtmf | kPartHistory);
}

SubtoneDashboard::Layout SubtoneDashboard::layout() const {
    const auto r  = screen_rect();
    const int x0  = r.left();
    const int y0  = r.top();
    const int w   = r.width();
    const int h   = r.height();
    const int pad = 4;
    const int dtmf_h = 24;

    if (w > h) {
        // Modo horizontal (ex.: 320x240)
        const int left_w = w / 2 - pad;
        const int card_h = 68;
        const int hx     = x0 + pad + left_w + pad;
        return {{x0 + pad, y0 + pad, left_w, card_h},
                {x0 + pad, y0 + pad + card_h + pad, left_w, dtmf_h},
                {hx, y0 + pad, w - left_w - pad * 3, h - pad * 2}};
    }

    // Modo vertical (320x480 PortaRF e 240x320 H2/H4M)
    const int inner_w = w - pad * 2;
    const int card_h  = (h >= 340) ? 72 : 66;
    const int dtmf_y  = y0 + pad + card_h + pad;
    const int hist_y  = dtmf_y + dtmf_h + pad;
    return {{x0 + pad, y0 + pad, inner_w, card_h},
            {x0 + pad, dtmf_y, inner_w, dtmf_h},
            {x0 + pad, hist_y, inner_w, y0 + h - hist_y - pad}};
}

// Fundos e molduras: só na abertura ou quando a tela inteira precisa ser refeita
void SubtoneDashboard::draw_frames(Painter& painter, const Layout& l) {
    const Color bg = Theme::getInstance()->bg_darkest->background;

    painter.fill_rectangle(screen_rect(), bg);
    painter.fill_rectangle(l.card, kCardBg);
    painter.fill_rectangle(l.dtmf, kDtmfBg);
    painter.draw_rectangle(l.dtmf, kBorder);
    painter.draw_rectangle(l.history, kBorder);

    const Style s5_hdr{font::fixed_5x8(), bg, Color::yellow()};
    painter.draw_string({l.history.left() + 5, l.history.top() + 4}, s5_hdr, "HISTORICO");
    painter.draw_hline({l.history.left() + 2, l.history.top() + 14}, l.history.width() - 4, kBorder);
}

void SubtoneDashboard::draw_status(Painter& painter, Rect card) {
    const bool has_tone       = live_.active.type != SubtoneRxIPC::kEventNone;
    const bool show_held      = live_.hold && held_.type != SubtoneRxIPC::kEventNone;
    const SubtoneReading shown = has_tone ? live_.active : (show_held ? held_ : SubtoneReading{});

    Color status_col       = Color::light_grey();
    const char* status_txt = "AGUARDANDO";
    if (!live_.bb_ok) {
        status_col = Color::red();
        status_txt = "ERRO BB";
    } else if (has_tone) {
        status_col = Color::green();
        status_txt = "SUBTOM OK";
    } else if (live_.carrier) {
        status_col = Color::yellow();
        status_txt = "PORTADORA";
    } else if (show_held) {
        status_col = kCyan;
        status_txt = "HOLD";
    }
    painter.draw_rectangle(card, has_tone ? Color::green() : kBorder);

    // Etiqueta de estado no canto superior esquerdo
    const Style badge_style{font::fixed_8x16(), status_col, Color::black()};
    painter.fill_rectangle({card.left() + 4, card.top() + 4, 96, 18}, status_col);
    painter.draw_string({card.left() + 8, card.top() + 5}, badge_style, status_txt);

    // Leitura principal do subtom
    Rect line{card.left() + 6, card.top() + 27, card.width() - 12, 16};
    const Style dim{font::fixed_8x16(), kCardBg, kDimText};
    if (shown.type == SubtoneRxIPC::kEventNone) {
        draw_line(painter, line, dim, "SEM SUBTOM");
        return;
    }

    char text[24];
    const Style bright{font::fixed_8x16(), kCardBg, Color::white()};
    size_t len = append_reading(text, sizeof(text), 0U, shown);
    if (shown.type != SubtoneRxIPC::kEventDcs) {
        draw_line(painter, line, bright, std::string_view{text, len});
        return;
    }
    const int used = painter.draw_string(line.location(), bright, std::string_view{text, len});
    len = append_dcs_alt(text, sizeof(text), append_str(text, sizeof(text), 0U, " "), shown);
    draw_line(painter, {line.left() + used, line.top(), line.width() - used, line.height()},
              dim, std::string_view{text, len});
}

void SubtoneDashboard::draw_meter(Painter& painter, Rect card) {
    // Modo HOLD e nível de sinal no canto superior direito
    char text[8];
    size_t len = append_str(text, sizeof(text), 0U, live_.hold ? "H S" : "  S");
    len = pad_to(text, sizeof(text), append_uint(text, sizeof(text), len, live_.rssi), 6U);
    const Style s5_info{font::fixed_5x8(), kCardBg, live_.hold ? kCyan : Color::light_grey()};
    painter.draw_string({card.right() - 36, card.top() + 8}, s5_info, std::string_view{text, len});

    // Barra de sinal com o marcador do squelch, em faixas que não se sobrepõem
    const int x    = card.left() + 6;
    const int y    = card.bottom() - 16;
    const int w    = card.width() - 12;
    const int h    = 10;
    const int fill = (w * live_.rssi) / 100;
    const int sq   = (w * live_.squelch) / 100;

    const auto band = [&](int from, int to, int top, int height, Color color) {
        if (to > from) painter.fill_rectangle({x + from, top, to - from, height}, color);
    };
    const auto side = [&](int from, int to) {
        const int mid = (fill < from) ? from : (fill > to) ? to : fill;
        band(from, mid, y, h, live_.carrier ? Color::green() : kBlue);
        band(mid, to, y, h, kMeterBg);
        band(from, to, y - 2, 2, kCardBg);
        band(from, to, y + h, 2, kCardBg);
    };
    side(0, sq);
    side(sq + 1, w);
    painter.draw_vline({x + sq, y - 2}, h + 4, Color::yellow());
}

void SubtoneDashboard::draw_dtmf(Painter& painter, Rect area) {
    // Se não couber tudo, mostra os dígitos mais novos
    const size_t cols  = static_cast<size_t>((area.width() - 12) / 8);
    const size_t room  = (cols > 6U) ? (cols - 6U) : 0U;
    const char* digits = (dtmf_len_ > room) ? (dtmf_buf_ + (dtmf_len_ - room)) : dtmf_buf_;

    char text[kMaxDtmf + 8U];
    size_t len = append_str(text, sizeof(text), 0U, "DTMF: ");
    len = append_str(text, sizeof(text), len, (dtmf_len_ > 0U) ? digits : "--");

    const Style style{font::fixed_8x16(), kDtmfBg, (dtmf_len_ > 0U) ? kCyan : Color::light_grey()};
    draw_line(painter, {area.left() + 6, area.top() + 4, area.width() - 12, 16}, style, std::string_view{text, len});
}

void SubtoneDashboard::draw_history(Painter& painter, Rect area) {
    const Color bg        = Theme::getInstance()->bg_darkest->background;
    const int   list_top  = area.top() + 18;
    const int   avail_h   = area.bottom() - list_top - 2;
    const bool  compact   = (avail_h < 120) || (area.width() < 200);
    const bool  wide      = area.width() >= 260;
    const int   row_h     = compact ? 11 : 16;
    const Font& row_font  = compact ? font::fixed_5x8() : font::fixed_8x16();
    const size_t max_rows = (avail_h > 0) ? static_cast<size_t>(avail_h / row_h) : 0U;
    const size_t rows     = (history_count_ < max_rows) ? history_count_ : max_rows;

    const auto row = [&](size_t i, Color color, std::string_view text) {
        draw_line(painter, {area.left() + 6, list_top + static_cast<int>(i) * row_h, area.width() - 12, row_h},
                  Style{row_font, bg, color}, text);
    };

    for (size_t i = 0; i < rows; ++i) {
        const auto& e = history_[i];
        char text[48];
        size_t p = append_freq_mhz(text, sizeof(text), 0U, e.freq_hz);
        p = append_str(text, sizeof(text), p, wide ? " MHz  " : " ");

        const size_t level_column = p + 14U;
        Color color = Color::white();
        if (e.reading.type == SubtoneRxIPC::kEventDtmf) {
            const char digit[2] = {e.dtmf_char, '\0'};
            color = kCyan;
            p = append_str(text, sizeof(text), p, "DTMF ");
            p = append_str(text, sizeof(text), p, digit);
        } else {
            p = append_reading(text, sizeof(text), p, e.reading);
            if (e.reading.type == SubtoneRxIPC::kEventDcs) {
                color = kAmber;
                p = append_dcs_alt(text, sizeof(text), p, e.reading);
            }
        }
        p = pad_to(text, sizeof(text), p, level_column);
        p = append_str(text, sizeof(text), p, " S");
        p = append_uint(text, sizeof(text), p, e.rssi, 2U);
        row(i, color, std::string_view{text, p});
    }

    if (rows == 0U && max_rows > 0U) {
        row(0U, Theme::getInstance()->fg_light->foreground, "Sem capturas...");
    }
    for (size_t i = (rows > 0U) ? rows : 1U; i < rows_on_screen_; ++i) {
        row(i, bg, {});  // Linhas que sobraram depois do Clear
    }
    rows_on_screen_ = rows;
}

void SubtoneDashboard::paint(Painter& painter) {
    // A tela é refeita inteira na abertura ou ao voltar de outra janela
    const bool full     = (parts_ == 0U) || (parent() && parent()->dirty());
    const uint8_t parts = full ? 0xFFU : parts_;
    parts_ = 0U;

    const Layout l = layout();
    if (full) {
        rows_on_screen_ = 0U;
        draw_frames(painter, l);
    }
    if (parts & kPartStatus)  draw_status(painter, l.card);
    if (parts & kPartMeter)   draw_meter(painter, l.card);
    if (parts & kPartDtmf)    draw_dtmf(painter, l.dtmf);
    if (parts & kPartHistory) draw_history(painter, l.history);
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
        &field_volume,
        &field_squelch,
        &btn_hold,
        &btn_clear,
        &dashboard,
    });

    field_squelch.set_value(25);
    field_squelch.on_change = [this](int32_t v) { apply_squelch(v); };
    btn_hold.on_select      = [this](Button&) { toggle_hold(); };
    btn_clear.on_select     = [this](Button&) { clear_all(); };

    // Recepção NFM com desvio padrão -fs/4 (evita componente DC)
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
    if (bb_ok_) {
        audio::set_rate(audio::Rate::Hz_48000);
        audio::output::start();
    }

    refresh_live_state();
}

SubtoneRxView::~SubtoneRxView() {
    audio::output::stop();
    receiver_model.disable();
    baseband::shutdown();
    Theme::destroy();
}

void SubtoneRxView::focus() {
    field_frequency.focus();
}

void SubtoneRxView::refresh_live_state() {
    SubtoneLiveState now{};
    now.rssi    = ipc_.rssi;
    now.squelch = ipc_.squelch_threshold;
    now.carrier = (ipc_.carrier_active != 0U);
    now.hold    = hold_;
    now.bb_ok   = bb_ok_;

    const uint16_t dcs   = ipc_.active_dcs;
    const uint16_t ctcss = ipc_.active_ctcss_tenths;
    if (dcs != 0U) {
        now.active = {SubtoneRxIPC::kEventDcs, dcs, ipc_.active_dcs_alt};
    } else if (ctcss != 0U) {
        now.active = {SubtoneRxIPC::kEventCtcss, ctcss, 0U};
    }
    dashboard.set_live_state(now);
}

void SubtoneRxView::apply_squelch(int32_t value) {
    ipc_.squelch_threshold = static_cast<uint8_t>(value);
    baseband::signal();
}

void SubtoneRxView::toggle_hold() {
    hold_ = !hold_;
    refresh_live_state();
}

void SubtoneRxView::clear_all() {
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
        h.freq_hz   = field_frequency.value();
        h.reading   = {ev.type, ev.value, ev.dcs_alt};
        h.dtmf_char = ev.dtmf_char;
        h.rssi      = ev.rssi;
        if (ev.type == SubtoneRxIPC::kEventDtmf) {
            dashboard.push_dtmf(ev.dtmf_char);
        }
        dashboard.push_history(h);
    }
    ipc_.read_idx = rd;
}

void SubtoneRxView::on_framesync() {
    // Atualiza barra de sinal e estado a ~15 Hz (60 Hz / 4)
    if (++frame_div_ < 4U) {
        return;
    }
    frame_div_ = 0U;

    if (bb_ok_) {
        refresh_live_state();
    }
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
