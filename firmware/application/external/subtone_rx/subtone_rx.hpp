/*
## v1.2.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Adicionado:** campo de volume (Vol) na linha de cima.

## v1.1.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Corrigido:** a tela não pisca mais; só é redesenhado o que mudou.
- **Adicionado:** leitura de DCS no painel e no histórico.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "standalone_application.hpp"
#include "standaloneviewmirror.hpp"
#include "ui/portapack.hpp"
#include "ui/audio.hpp"
#include "ui/baseband_api.hpp"
#include "ui/ui_receiver.hpp"
#include "ui/ui_freq_field.hpp"
#include "ui/ui_navigation.hpp"
#include "ui/ui_helper.hpp"
#include "ui/ui_font_fixed_5x8.hpp"
#include "ui/ui_font_fixed_8x16.hpp"
#include "subtone_rx_ipc.hpp"

#include <cstddef>
#include <cstdint>

namespace ui {

// CTCSS em décimos de Hz ou código DCS em octal; type é um dos SubtoneRxIPC::kEvent*
struct SubtoneReading {
    uint8_t  type{SubtoneRxIPC::kEventNone};
    uint16_t value{0};
    uint16_t dcs_alt{0};

    bool operator==(const SubtoneReading& o) const {
        return type == o.type && value == o.value && dcs_alt == o.dcs_alt;
    }
};

struct SubtoneHistoryEntry {
    int64_t        freq_hz{0};
    SubtoneReading reading{};
    char           dtmf_char{0};
    uint8_t        rssi{0};
};

struct SubtoneLiveState {
    uint8_t        rssi{0};
    uint8_t        squelch{25};
    bool           carrier{false};
    bool           hold{false};
    bool           bb_ok{false};
    SubtoneReading active{};
};

class SubtoneDashboard : public Widget {
   public:
    static constexpr size_t kMaxHistory = 24U;
    static constexpr size_t kMaxDtmf    = 16U;

    explicit SubtoneDashboard(Rect parent_rect)
        : Widget{parent_rect} {
    }

    void paint(Painter& painter) override;

    void set_live_state(const SubtoneLiveState& now);
    void push_dtmf(char digit);
    void push_history(const SubtoneHistoryEntry& entry);
    void clear();

   private:
    // Partes do painel que podem ser redesenhadas sozinhas
    static constexpr uint8_t kPartStatus  = 1U;
    static constexpr uint8_t kPartMeter   = 2U;
    static constexpr uint8_t kPartDtmf    = 4U;
    static constexpr uint8_t kPartHistory = 8U;

    struct Layout {
        Rect card;
        Rect dtmf;
        Rect history;
    };

    uint8_t          parts_{0};
    SubtoneLiveState live_{};
    SubtoneReading   held_{};

    char   dtmf_buf_[kMaxDtmf + 1]{};
    size_t dtmf_len_{0};

    SubtoneHistoryEntry history_[kMaxHistory]{};
    size_t              history_count_{0};
    size_t              rows_on_screen_{0};

    void   mark(uint8_t parts);
    Layout layout() const;
    void   draw_frames(Painter& painter, const Layout& l);
    void   draw_status(Painter& painter, Rect card);
    void   draw_meter(Painter& painter, Rect card);
    void   draw_dtmf(Painter& painter, Rect area);
    void   draw_history(Painter& painter, Rect area);
};

class SubtoneRxView : public View {
   public:
    explicit SubtoneRxView(NavigationView& nav);
    ~SubtoneRxView() override;

    SubtoneRxView(const SubtoneRxView&) = delete;
    SubtoneRxView& operator=(const SubtoneRxView&) = delete;

    void focus() override;
    void on_framesync() override;
    void on_baseband_event() override;

   private:
    static SubtoneRxIPC ipc_;

    NavigationView& nav_;
    bool            hold_{false};
    bool            bb_ok_{false};
    uint8_t         frame_div_{0};

    void refresh_live_state();
    void apply_squelch(int32_t value);
    void toggle_hold();
    void clear_all();

    // Linha 0: Frequência + Amp / LNA / VGA + volume
    RxFrequencyField field_frequency{{0, 0}, nav_};
    Labels top_labels{
        {{11 * 8, 0}, "A", Color::light_grey()},
        {{14 * 8, 0}, "L", Color::light_grey()},
        {{18 * 8, 0}, "V", Color::light_grey()},
        {{22 * 8, 0}, "Vol", Color::light_grey()},
        {{0, 20}, "SQ:", Color::light_grey()},
    };
    RFAmpField       field_rf_amp{{12 * 8, 0}};
    LNAGainField     field_lna{{15 * 8, 0}};
    VGAGainField     field_vga{{19 * 8, 0}};
    AudioVolumeField field_volume{{26 * 8, 0}};

    // Linha 1: Squelch + Hold / Limpar (posicionados dinamicamente no construtor)
    NumberField field_squelch{{3 * 8 + 2, 20}, 2, {0, 99}, 1, ' '};
    Button      btn_hold{{128, 19, 50, 18}, "Hold"};
    Button      btn_clear{{184, 19, 52, 18}, "Clear"};

    // Painel principal adaptável (320x480 PortaRF, 240x320 H2/H4M, 320x240)
    SubtoneDashboard dashboard{{0, 40, 240, 264}};
};

}  // namespace ui
