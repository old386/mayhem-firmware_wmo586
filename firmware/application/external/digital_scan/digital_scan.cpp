/*
## v1.1.0 (Claude Opus 5.6 - Max) - 01/01/2027
- **Corrigido:** tela piscando; varredura abandonando rádio DMR em simplex.
- **Adicionado:** frequência certa da estação no histórico e distância dela no painel (OFS).
- **Alterado:** o painel mantém a leitura mais importante do sinal.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
#include "digital_scan.hpp"

#include <cstdio>
#include <cstring>
#include <string_view>

using namespace portapack;

namespace {

inline void mem_barrier() {
    asm volatile("dmb" ::: "memory");
}

struct LocalBandPreset {
    const char* name;
    int64_t     start_hz;
    int64_t     end_hz;
    bool        relative_to_current;
};

constexpr LocalBandPreset kBands[] = {
    {"Cur+2M",  0LL,           2'000'000LL,   true},
    {"VHF Ham", 144'000'000LL, 148'000'000LL, false},
    {"VHF Com", 148'000'000LL, 174'000'000LL, false},
    {"UHF Ham", 430'000'000LL, 440'000'000LL, false},
    {"UHF Com", 450'000'000LL, 470'000'000LL, false},
};
constexpr uint8_t kNumBands = static_cast<uint8_t>(sizeof(kBands) / sizeof(kBands[0]));

constexpr int64_t kStepsHz[] = {12'500LL, 6'250LL, 25'000LL};
constexpr const char* kStepLabels[] = {"12.5k", "6.25k", "25k"};
// Até onde procurar a estação em volta do canal, em centenas de Hz: pouco mais que meio passo
constexpr uint8_t kStepReach[] = {69U, 37U, 69U};
constexpr uint8_t kNumSteps = static_cast<uint8_t>(sizeof(kStepsHz) / sizeof(kStepsHz[0]));

constexpr ui::Color kCardBg{12, 16, 24};
constexpr ui::Color kCounterBg{18, 22, 30};
constexpr ui::Color kMeterBg{28, 32, 42};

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

bool dmr_is_voice(uint8_t subtype) {
    return (subtype & 1U) == 0U;
}

const char* dmr_subtype_name(uint8_t st) {
    switch (st) {
        case 0: return "BS VOICE";
        case 1: return "BS DATA";
        case 2: return "MS VOICE";
        case 3: return "MS DATA";
        case 4: return "DMO1 VOICE";
        case 5: return "DMO1 DATA";
        case 6: return "DMO2 VOICE";
        case 7: return "DMO2 DATA";
        default: return "SYNC";
    }
}

const char* dmr_dt_name(const ui::DigitalHitEntry& e) {
    if (dmr_is_voice(e.subtype)) {
        return "VOICE";
    }
    switch (e.param2) {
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
        default: return "DATA";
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
        default: return "RTCH_C";
    }
}

// Quem está transmitindo: a repetidora (DL) ou um rádio (UL)
const char* nxdn_dir_name(uint8_t st) {
    return (st & 0x10U) ? "DL" : "UL";
}

const char* m17_subtype_name(uint8_t st) {
    switch (st) {
        case 0: return "LSF";
        case 1: return "STREAM";
        case 2: return "PACKET";
        default: return "SYNC";
    }
}

// Color Code ou NAC, com tracinhos quando não deu para ler
void format_code(const ui::DigitalHitEntry& e, char* out, size_t n) {
    const bool known = e.param1 != DigitalScanIPC::kUnknownCode;
    if (e.proto == DigitalScanIPC::PROTO_P25) {
        std::snprintf(out, n, known ? "%03X" : "---", static_cast<unsigned>(e.param1 & 0xFFFU));
    } else {
        std::snprintf(out, n, known ? "%02u" : "--", static_cast<unsigned>(e.param1 & 0x0FU));
    }
}

// Frequência da estação. Perto do centro vale a sintonizada. Mais longe, a medida, levada
// para a grade dos canais: múltiplos de 2,5 kHz ou, se bater muito melhor, de 6,25 kHz.
int64_t station_freq(int64_t tuned_hz, int32_t offset_hz) {
    if (offset_hz > -1900 && offset_hz < 1900) {
        return tuned_hz;
    }
    const auto nearest = [](int64_t f, int64_t grid) { return ((f + grid / 2) / grid) * grid; };
    const auto error   = [](int64_t a, int64_t b) { return (a > b) ? (a - b) : (b - a); };
    const int64_t f    = tuned_hz + offset_hz;
    const int64_t wide = nearest(f, 2'500);
    const int64_t fine = nearest(f, 6'250);
    return (error(f, fine) + 500 < error(f, wide)) ? fine : wide;
}

void format_freq_mhz(int64_t freq_hz, char* out, size_t n) {
    if (freq_hz < 0) freq_hz = 0;
    const uint32_t mhz = static_cast<uint32_t>(freq_hz / 1'000'000LL);
    const uint32_t rem = static_cast<uint32_t>((freq_hz % 1'000'000LL) / 100LL);
    std::snprintf(out, n, "%3lu.%04lu",
                  static_cast<unsigned long>(mhz),
                  static_cast<unsigned long>(rem));
}

// Detalhe da linha do histórico, com até 12 caracteres
void format_detail(const ui::DigitalHitEntry& e, char* out, size_t n) {
    char code[8]{};
    format_code(e, code, sizeof(code));
    switch (e.proto) {
        case DigitalScanIPC::PROTO_DMR:
            std::snprintf(out, n, "CC:%s %s", code, dmr_dt_name(e));
            break;

        case DigitalScanIPC::PROTO_P25:
            std::snprintf(out, n, "NAC:%s %s", code, p25_duid_name(e.subtype));
            break;

        case DigitalScanIPC::PROTO_YSF:
            std::snprintf(out, n, "C4FM 4FSK");
            break;

        case DigitalScanIPC::PROTO_NXDN:
            std::snprintf(out, n, "%-4s %s", nxdn_ch_name(e.subtype), nxdn_dir_name(e.subtype));
            break;

        case DigitalScanIPC::PROTO_M17:
            std::snprintf(out, n, "%s", m17_subtype_name(e.subtype));
            break;

        default:
            std::snprintf(out, n, "--");
            break;
    }
}

bool same_reading(const ui::DigitalHitEntry& a, const ui::DigitalHitEntry& b) {
    return a.proto == b.proto && a.subtype == b.subtype && a.param1 == b.param1 &&
           a.param2 == b.param2 && a.polarity == b.polarity;
}

// Importância da leitura para ficar na tela: voz, depois dados e controle, depois canal
// ocioso. Com o mesmo peso, vale mais a que tem o Color Code ou o NAC lido.
uint8_t reading_rank(const ui::DigitalHitEntry& e) {
    uint8_t rank = 4U;
    switch (e.proto) {
        case DigitalScanIPC::PROTO_DMR:
            if (dmr_is_voice(e.subtype)) {
                rank = 6U;
            } else if (e.param2 == 9U || e.param2 == 0xFFU) {
                rank = 2U;
            }
            break;
        case DigitalScanIPC::PROTO_P25:
            if (e.subtype == 0x5U || e.subtype == 0xAU) {
                rank = 6U;
            } else if (e.subtype == 0xFFU) {
                rank = 2U;
            }
            break;
        case DigitalScanIPC::PROTO_M17:
            if (e.subtype != 0U) rank = 6U;
            break;
        default:
            break;
    }
    return (e.param1 != DigitalScanIPC::kUnknownCode) ? static_cast<uint8_t>(rank + 1U) : rank;
}

// Escreve por cima do texto anterior com fundo opaco e completa a linha até o fim da
// área. Como nada é apagado antes, a troca de texto não pisca.
void draw_line(ui::Painter& painter, ui::Rect area, const ui::Style& style, std::string_view text) {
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

namespace ui {

DigitalScanIPC DigitalScanView::ipc_{};

// ======================== DigitalScanDashboard ========================

void DigitalScanDashboard::mark(uint8_t parts) {
    if (parts != 0U) {
        parts_ |= parts;
        set_dirty();
    }
}

void DigitalScanDashboard::set_live_state(const DigitalLiveState& now) {
    uint8_t parts = 0U;
    if (now.rssi != live_.rssi || now.squelch != live_.squelch) {
        parts |= kPartBar;
        numbers_pending_ = true;
    }
    if (now.activity != live_.activity) {
        numbers_pending_ = true;
    }
    if (now.carrier != live_.carrier || now.scanning != live_.scanning || now.bb_ok != live_.bb_ok) {
        parts |= kPartHead | kPartBar;
    }
    if (now.hold != live_.hold || now.band != live_.band || now.step != live_.step ||
        now.scan_state != live_.scan_state) {
        parts |= kPartInfo;
    }
    live_ = now;
    mark(parts);
}

void DigitalScanDashboard::tick() {
    ++tick_;
    if (tick_ % kNumbersEach != 0U) {
        return;
    }
    uint8_t parts = 0U;
    if (numbers_pending_) {
        numbers_pending_ = false;
        parts |= kPartNumbers;
    }
    if (stats_pending_) {
        stats_pending_ = false;
        parts |= kPartCounters | kPartHistory;
        if (has_active_) parts |= kPartHead;
    }
    mark(parts);
}

// Junta uma leitura nova à que está na tela. Um sinal alterna entre vários tipos de quadro
// dezenas de vezes por segundo: a tela fica com o mais importante, e só troca por outro
// do mesmo peso quando o atual some por meio segundo. Devolve true se o texto mudou.
bool DigitalScanDashboard::merge(DigitalHitEntry& shown, const DigitalHitEntry& entry) const {
    shown.rssi = entry.rssi;
    if (same_reading(shown, entry)) {
        shown.score     = static_cast<uint8_t>((shown.score * 3U + entry.score + 2U) / 4U);
        shown.offset_hz = static_cast<int16_t>((shown.offset_hz * 3 + entry.offset_hz) / 4);
        shown.seen_at   = tick_;
        return false;
    }
    const bool expired = static_cast<uint16_t>(tick_ - shown.seen_at) > kKeepReading;
    const bool better  = shown.proto == entry.proto && reading_rank(entry) > reading_rank(shown);
    if (!expired && !better) {
        return false;
    }
    const uint16_t hits = shown.hit_count;
    shown           = entry;
    shown.hit_count = hits;
    shown.seen_at   = tick_;
    return true;
}

void DigitalScanDashboard::on_detection(const DigitalHitEntry& entry) {
    if (entry.proto < 6U) {
        ++proto_counts_[entry.proto];
    }
    stats_pending_ = true;

    if (!has_active_) {
        active_         = entry;
        active_.seen_at = tick_;
        has_active_     = true;
        mark(kPartHead | kPartBar);
    } else if (merge(active_, entry)) {
        mark(kPartHead | kPartBar);
    }

    // Atualiza a linha existente se for a mesma frequência e o mesmo protocolo
    for (size_t i = 0; i < history_count_; ++i) {
        if (history_[i].freq_hz != entry.freq_hz || history_[i].proto != entry.proto) {
            continue;
        }
        DigitalHitEntry updated = history_[i];
        const bool changed = merge(updated, entry);
        if (updated.hit_count < 0xFFFFU) ++updated.hit_count;
        for (size_t j = i; j > 0; --j) {
            history_[j] = history_[j - 1];
        }
        history_[0] = updated;
        if (rows_changed_ < i + 1U) rows_changed_ = i + 1U;
        if (changed || i > 0U) mark(kPartHistory);
        return;
    }

    // Insere no topo do histórico
    const size_t limit = (history_count_ < kMaxHistory) ? history_count_ : (kMaxHistory - 1U);
    for (size_t j = limit; j > 0; --j) {
        history_[j] = history_[j - 1];
    }
    history_[0]         = entry;
    history_[0].seen_at = tick_;
    if (history_count_ < kMaxHistory) {
        ++history_count_;
    }
    rows_changed_ = history_count_;
    mark(kPartCounters | kPartHistory);
}

void DigitalScanDashboard::clear_active_only() {
    if (has_active_) {
        has_active_ = false;
        mark(kPartHead | kPartBar);
    }
}

void DigitalScanDashboard::clear_all() {
    has_active_    = false;
    history_count_ = 0U;
    rows_changed_  = 0U;
    for (size_t i = 0; i < 6U; ++i) {
        proto_counts_[i] = 0U;
    }
    mark(kPartHead | kPartBar | kPartCounters | kPartHistory);
}

DigitalScanDashboard::Layout DigitalScanDashboard::layout() const {
    const Rect  r      = screen_rect();
    const Coord card_h = 84;
    const Coord cnt_h  = 16;

    const Rect card{r.left() + 2, r.top() + 2, r.width() - 4, card_h};
    const Rect counters{r.left() + 2, card.bottom() + 2, r.width() - 4, cnt_h};
    return {card, counters,
            {r.left() + 2, counters.bottom() + 2, r.width() - 4, r.bottom() - (counters.bottom() + 4)}};
}

Color DigitalScanDashboard::signal_color() const {
    return has_active_ ? proto_color(active_.proto) : (live_.carrier ? Color::yellow() : Color::dark_grey());
}

void DigitalScanDashboard::paint(Painter& painter) {
    // A tela é refeita inteira na abertura ou ao voltar de outra janela
    const bool full     = (parts_ == 0U) || (parent() && parent()->dirty());
    const uint8_t parts = full ? 0xFFU : parts_;
    parts_ = 0U;

    const Layout l = layout();
    if (full) {
        rows_on_screen_ = 0U;
        rows_changed_   = history_count_;
        draw_frames(painter, l);
    }
    if (parts & kPartHead)     draw_head(painter, l.card);
    if (parts & kPartInfo)     draw_info(painter, l.card);
    if (parts & kPartBar)      draw_bar(painter, l.card);
    if (parts & kPartNumbers)  draw_numbers(painter, l.card);
    if (parts & kPartCounters) draw_counters(painter, l.counters);
    if (parts & kPartHistory)  draw_history(painter, l.history);
}

// Fundos, moldura e cabeçalho do histórico: só quando a tela inteira é refeita
void DigitalScanDashboard::draw_frames(Painter& painter, const Layout& l) {
    painter.fill_rectangle(screen_rect(), Color::black());
    painter.fill_rectangle(l.card, kCardBg);
    painter.fill_rectangle(l.counters, kCounterBg);
    painter.draw_rectangle(l.history, Color::dark_grey());

    const Style st_hdr{font::fixed_5x8(), Color::black(), Color::light_grey()};
    painter.draw_string({l.history.left() + 4, l.history.top() + 3}, st_hdr,
                        (l.history.width() >= 280) ? "FREQ(MHz)  MODE  DETAIL       RSSI HIT"
                                                   : "FREQ(MHz) MODE DETAIL       S");
    painter.draw_hline({l.history.left() + 1, l.history.top() + 13}, l.history.width() - 2, Color::dark_grey());
}

void DigitalScanDashboard::draw_head(Painter& painter, Rect card) {
    painter.draw_rectangle(card, signal_color());

    const Rect line_1{card.left() + 6, card.top() + 5, card.width() - 12, 16};
    const Rect line_2{card.left() + 6, card.top() + 25, card.width() - 12, 8};
    char text[56]{};

    if (!live_.bb_ok) {
        draw_line(painter, line_1, {font::fixed_8x16(), kCardBg, Color::light_grey()}, "BASEBAND ERR");
        draw_line(painter, line_2, {font::fixed_5x8(), kCardBg, Color::light_grey()},
                  "Requires Mayhem n_261231+ (API v5)");
        return;
    }
    if (!has_active_) {
        draw_line(painter, line_1, {font::fixed_8x16(), kCardBg, Color::white()},
                  live_.scanning ? "SCANNING 4FSK..."
                                 : (live_.carrier ? "CARRIER (NO SYNC)" : "MONITORING 4FSK"));
        draw_line(painter, line_2, {font::fixed_5x8(), kCardBg, Color::light_grey()},
                  "DMR | P25 | YSF | NXDN | M17");
        return;
    }

    const char* sub = "";
    switch (active_.proto) {
        case DigitalScanIPC::PROTO_DMR:  sub = dmr_subtype_name(active_.subtype); break;
        case DigitalScanIPC::PROTO_P25:  sub = p25_duid_name(active_.subtype); break;
        case DigitalScanIPC::PROTO_YSF:  sub = "C4FM"; break;
        case DigitalScanIPC::PROTO_NXDN: sub = nxdn_ch_name(active_.subtype); break;
        case DigitalScanIPC::PROTO_M17:  sub = m17_subtype_name(active_.subtype); break;
        default: break;
    }
    std::snprintf(text, sizeof(text), "%-4s %s", proto_short_name(active_.proto), sub);
    draw_line(painter, line_1, {font::fixed_8x16(), kCardBg, proto_color(active_.proto)}, text);

    char code[8]{};
    char what[24]{};
    format_code(active_, code, sizeof(code));
    switch (active_.proto) {
        case DigitalScanIPC::PROTO_DMR:
            std::snprintf(what, sizeof(what), "CC:%s DT:%s", code, dmr_dt_name(active_));
            break;
        case DigitalScanIPC::PROTO_P25:
            if (active_.subtype <= 0x0FU) {
                std::snprintf(what, sizeof(what), "NAC:0x%s DUID:%X", code,
                              static_cast<unsigned>(active_.subtype));
            } else {
                std::snprintf(what, sizeof(what), "NAC:0x%s DUID:-", code);
            }
            break;
        case DigitalScanIPC::PROTO_YSF:
            std::snprintf(what, sizeof(what), "YAESU FUSION");
            break;
        case DigitalScanIPC::PROTO_NXDN:
            std::snprintf(what, sizeof(what), "LICH:0x%02X %s",
                          static_cast<unsigned>(active_.param1 & 0xFFU), nxdn_dir_name(active_.subtype));
            break;
        default:
            std::snprintf(what, sizeof(what), "M17 4FSK");
            break;
    }
    const int32_t  ofs = active_.offset_hz;
    const unsigned tenths = static_cast<unsigned>(((ofs < 0) ? -ofs : ofs) + 50) / 100U;
    std::snprintf(text, sizeof(text), "%-16s POL:%c SYNC:%u%% OFS:%c%u.%uk", what,
                  (active_.polarity >= 0) ? '+' : '-', static_cast<unsigned>(active_.score),
                  (ofs < 0) ? '-' : '+', tenths / 10U, tenths % 10U);
    draw_line(painter, line_2, {font::fixed_5x8(), kCardBg, Color::cyan()}, text);
}

void DigitalScanDashboard::draw_info(Painter& painter, Rect card) {
    char text[56]{};
    std::snprintf(text, sizeof(text), "BND:%-7s STP:%-5s %s%s",
                  live_.band, live_.step, live_.scan_state, live_.hold ? " [HOLD]" : "");
    draw_line(painter, {card.left() + 6, card.top() + 40, card.width() - 12, 8},
              {font::fixed_5x8(), kCardBg, Color::light_grey()}, text);
}

// Barra de sinal com o marcador do squelch, em faixas que não se sobrepõem
void DigitalScanDashboard::draw_bar(Painter& painter, Rect card) {
    const Coord x    = card.left() + 6;
    const Coord y    = card.top() + 54;
    const Coord w    = card.width() - 12;
    const Coord h    = 10;
    const Coord fill = static_cast<Coord>((static_cast<int32_t>(w) * live_.rssi) / 100);
    const Coord sq   = static_cast<Coord>((static_cast<int32_t>(w) * live_.squelch) / 100);
    const Color on   = has_active_ ? proto_color(active_.proto)
                                   : (live_.carrier ? Color::green() : Color::dark_cyan());

    const auto band = [&](Coord from, Coord to, Coord top, Coord height, Color color) {
        if (to > from) painter.fill_rectangle({x + from, top, to - from, height}, color);
    };
    const auto side = [&](Coord from, Coord to) {
        const Coord mid = (fill < from) ? from : (fill > to) ? to : fill;
        band(from, mid, y, h, on);
        band(mid, to, y, h, kMeterBg);
        band(from, to, y - 1, 1, kCardBg);
        band(from, to, y + h, 1, kCardBg);
    };
    side(0, sq);
    side(sq + 2, w);
    painter.fill_rectangle({x + sq, y - 1, 2, h + 2}, Color::red());
}

void DigitalScanDashboard::draw_numbers(Painter& painter, Rect card) {
    char text[48]{};
    std::snprintf(text, sizeof(text), "RSSI:%3u%%  SQ:%2u%%  MOD:%3u%%",
                  static_cast<unsigned>(live_.rssi),
                  static_cast<unsigned>(live_.squelch),
                  static_cast<unsigned>(live_.activity));
    draw_line(painter, {card.left() + 6, card.top() + 68, card.width() - 12, 8},
              {font::fixed_5x8(), kCardBg, Color::light_grey()}, text);
}

void DigitalScanDashboard::draw_counters(Painter& painter, Rect area) {
    char text[80]{};
    std::snprintf(text, sizeof(text), "DMR:%lu P25:%lu YSF:%lu NXD:%lu M17:%lu",
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_DMR]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_P25]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_YSF]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_NXDN]),
                  static_cast<unsigned long>(proto_counts_[DigitalScanIPC::PROTO_M17]));
    draw_line(painter, {area.left() + 4, area.top() + 4, area.width() - 8, 8},
              {font::fixed_5x8(), kCounterBg, Color::white()}, text);
}

void DigitalScanDashboard::draw_history(Painter& painter, Rect area) {
    const bool   wide     = area.width() >= 280;
    const Coord  row_h    = 11;
    const Coord  top      = area.top() + 16;
    const int    avail    = (area.bottom() - top - 2) / row_h;
    const size_t max_rows = (avail > 0) ? static_cast<size_t>(avail) : 0U;
    const size_t rows     = (history_count_ < max_rows) ? history_count_ : max_rows;
    const size_t changed  = (rows_changed_ < rows) ? rows_changed_ : rows;

    const auto row = [&](size_t i, Color color, std::string_view text) {
        draw_line(painter, {area.left() + 4, top + static_cast<Coord>(i) * row_h, area.width() - 8, 8},
                  {font::fixed_5x8(), Color::black(), color}, text);
    };

    for (size_t i = 0; i < changed; ++i) {
        const DigitalHitEntry& e = history_[i];
        char freq[16]{};
        char detail[20]{};
        char text[64]{};
        format_freq_mhz(e.freq_hz, freq, sizeof(freq));
        format_detail(e, detail, sizeof(detail));

        if (wide) {
            std::snprintf(text, sizeof(text), "%-9s  %-4s  %-12s %3u%% %3u",
                          freq, proto_short_name(e.proto), detail,
                          static_cast<unsigned>(e.rssi),
                          static_cast<unsigned>(e.hit_count));
        } else {
            std::snprintf(text, sizeof(text), "%-9s %-4s %-12s %2u",
                          freq, proto_short_name(e.proto), detail,
                          static_cast<unsigned>(e.rssi));
        }
        row(i, proto_color(e.proto), text);
    }
    for (size_t i = rows; i < rows_on_screen_; ++i) {
        row(i, Color::black(), {});  // Linhas que sobraram depois do Clear
    }
    rows_on_screen_ = rows;
    rows_changed_   = 0U;
}

// ======================== DigitalScanView ========================

DigitalScanView::DigitalScanView(NavigationView& nav)
    : nav_{nav} {
    set_style(Theme::getInstance()->bg_darkest);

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
    ipc_.max_offset        = kStepReach[step_idx_];
    ipc_.tune_seq          = tune_seq_;

    // Configura rádio (usa deslocamento padrão -fs/4 para o decimador FS4)
    receiver_model.set_use_quarter_rate_offset(true);
    receiver_model.set_sampling_rate(DigitalScanIPC::kBasebandSampleRate);
    receiver_model.set_baseband_bandwidth(DigitalScanIPC::kBasebandBandwidth);

    field_frequency.set_step(kStepsHz[step_idx_]);
    field_frequency.set_value(DigitalScanIPC::kDefaultFrequencyHz);
    field_rf_amp.set_value(0);
    field_lna.set_value(32);
    field_vga.set_value(30);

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
        bb_ok_ = receiver_model.enable();
    }
    refresh_live_state();
}

DigitalScanView::~DigitalScanView() {
    receiver_model.disable();
    baseband::shutdown();
    Theme::destroy();
}

void DigitalScanView::focus() {
    field_frequency.focus();
}

void DigitalScanView::refresh_live_state() {
    DigitalLiveState now{};
    now.rssi       = rssi_peak_.value();
    now.squelch    = ipc_.squelch_threshold;
    now.activity   = activity_peak_.value();
    now.carrier    = carrier();
    now.scanning   = scanning_;
    now.hold       = hold_;
    now.bb_ok      = bb_ok_;
    now.band       = kBands[band_idx_].name;
    now.step       = kStepLabels[step_idx_];
    now.scan_state = scan_state_text();
    dashboard.set_live_state(now);
}

void DigitalScanView::apply_squelch(int32_t value) {
    if (value < 0) value = 0;
    if (value > 99) value = 99;
    ipc_.squelch_threshold = static_cast<uint8_t>(value);
}

// O M4 zera o detector quando vê o número novo, e o M0 ignora o que veio do canal antigo
void DigitalScanView::on_retuned() {
    ++tune_seq_;
    ipc_.tune_seq = tune_seq_;
    mem_barrier();
    baseband::signal();

    rssi_peak_     = {};
    activity_peak_ = {};
    peak_ticks_    = 0U;
    carrier_ticks_ = 0U;
    just_tuned_    = true;
}

void DigitalScanView::tune_to(int64_t freq_hz, bool update_field) {
    current_freq_hz_ = freq_hz;
    if (update_field) {
        field_frequency.set_value(freq_hz);
    } else {
        receiver_model.set_target_frequency(freq_hz);
    }
    on_retuned();
}

void DigitalScanView::step_to_next() {
    int64_t next_f = current_freq_hz_ + kStepsHz[step_idx_];
    if (next_f > scan_end_hz_) {
        next_f = scan_start_hz_;
    }
    tune_to(next_f, true);
    scan_state_  = ScanState::Stepping;
    state_ticks_ = 0U;
}

void DigitalScanView::toggle_scan() {
    scanning_ = !scanning_;
    btn_scan.set_text(scanning_ ? "Stop" : "Scan");

    if (scanning_) {
        const LocalBandPreset& b = kBands[band_idx_];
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
    const LocalBandPreset& b = kBands[band_idx_];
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
    ipc_.max_offset = kStepReach[step_idx_];
    field_frequency.set_step(kStepsHz[step_idx_]);
}

void DigitalScanView::toggle_hold() {
    hold_ = !hold_;
    btn_hold.set_text(hold_ ? "HOLD*" : "Hold");
    if (!hold_ && !carrier()) {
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
    uint32_t rd       = ipc_.read_idx;
    const uint32_t wr = ipc_.write_idx;
    mem_barrier();

    while (rd != wr) {
        const DigitalScanIPC::Detection det = ipc_.ring[rd & (DigitalScanIPC::kRingSize - 1U)];
        ++rd;

        if (det.tune_seq != tune_seq_) {
            continue;
        }

        DigitalHitEntry entry{};
        entry.freq_hz   = station_freq(current_freq_hz_, det.offset_hz);
        entry.proto     = det.proto;
        entry.subtype   = det.subtype;
        entry.rssi      = det.rssi;
        entry.score     = det.score;
        entry.param1    = det.param1;
        entry.param2    = det.param2;
        entry.polarity  = det.polarity;
        entry.offset_hz = det.offset_hz;
        entry.hit_count = 1U;

        dashboard.on_detection(entry);
        active_timeout_ticks_ = 180U;  // ~3 segundos a 60 Hz

        if (scanning_) {
            scan_state_  = ScanState::LockedDigital;
            state_ticks_ = 0U;
        }
    }

    mem_barrier();
    ipc_.read_idx = rd;
}

void DigitalScanView::sample_level() {
    // No primeiro quadro depois da troca de canal ainda pode haver o nível do canal antigo
    if (just_tuned_) {
        just_tuned_ = false;
        return;
    }
    const uint8_t rssi     = ipc_.rssi;
    const uint8_t activity = ipc_.fsk4_activity;
    if (rssi > rssi_peak_.now)         rssi_peak_.now = rssi;
    if (activity > activity_peak_.now) activity_peak_.now = activity;
    if (++peak_ticks_ >= kHoldTicks) {
        peak_ticks_         = 0U;
        rssi_peak_.last     = rssi_peak_.now;
        rssi_peak_.now      = rssi;
        activity_peak_.last = activity_peak_.now;
        activity_peak_.now  = activity;
    }

    if (ipc_.carrier_active != 0U) {
        carrier_ticks_ = kHoldTicks;
    } else if (carrier_ticks_ > 0U) {
        --carrier_ticks_;
    }
}

void DigitalScanView::tick_scanner() {
    if (!scanning_ || hold_) {
        return;
    }
    ++state_ticks_;

    switch (scan_state_) {
        case ScanState::Stepping:
            if (state_ticks_ >= 3U) {
                if (carrier()) {
                    scan_state_  = ScanState::DwellCarrier;
                    state_ticks_ = 0U;
                } else {
                    step_to_next();
                }
            }
            break;

        case ScanState::DwellCarrier:
            if (!carrier() || state_ticks_ >= 48U) {
                step_to_next();
            }
            break;

        case ScanState::LockedDigital:
            if (state_ticks_ >= 180U && !carrier()) {
                step_to_next();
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

    // Deteta mudança manual de frequência no RxFrequencyField
    const int64_t field_f = field_frequency.value();
    if (field_f != current_freq_hz_) {
        current_freq_hz_ = field_f;
        if (kBands[band_idx_].relative_to_current && !scanning_) {
            scan_start_hz_ = field_f;
            scan_end_hz_   = field_f + kBands[band_idx_].end_hz;
        }
        on_retuned();
        if (!hold_) {
            dashboard.clear_active_only();
        }
    }

    sample_level();
    tick_scanner();

    if (active_timeout_ticks_ > 0U) {
        --active_timeout_ticks_;
        if (active_timeout_ticks_ == 0U && !hold_) {
            dashboard.clear_active_only();
        }
    }

    dashboard.tick();
    if ((++ui_div_ & 3U) == 0U) {  // Barra e estado a ~15 Hz
        refresh_live_state();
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
