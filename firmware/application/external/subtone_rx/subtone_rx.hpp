// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "standalone_application.hpp"
#include "standaloneviewmirror.hpp"
#include "ui/portapack.hpp"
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

struct SubtoneHistoryEntry {
    int64_t  freq_hz{0};
    uint16_t ctcss_tenths{0};
    char     dtmf_char{0};
    uint8_t  rssi{0};
    bool     is_dtmf{false};
};

class SubtoneDashboard : public Widget {
   public:
    static constexpr size_t kMaxHistory = 24U;
    static constexpr size_t kMaxDtmf    = 16U;

    explicit SubtoneDashboard(Rect parent_rect)
        : Widget{parent_rect} {
    }

    void paint(Painter& painter) override;

    void set_live_state(uint8_t rssi,
                        uint8_t squelch,
                        bool carrier,
                        uint16_t ctcss_tenths,
                        bool hold,
                        bool bb_ok);
    void push_dtmf(char digit);
    void push_history(const SubtoneHistoryEntry& entry);
    void clear();

   private:
    uint8_t  rssi_{0};
    uint8_t  squelch_{25};
    bool     carrier_{false};
    bool     hold_{false};
    bool     bb_ok_{false};
    uint16_t active_ctcss_{0};
    uint16_t held_ctcss_{0};

    char   dtmf_buf_[kMaxDtmf + 1]{};
    size_t dtmf_len_{0};

    SubtoneHistoryEntry history_[kMaxHistory]{};
    size_t              history_count_{0};

    void draw_main_card(Painter& painter, Rect area);
    void draw_dtmf_bar(Painter& painter, Rect area);
    void draw_history(Painter& painter, Rect area);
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
    uint16_t        last_logged_ctcss_{0};

    void apply_squelch(int32_t value);
    void toggle_hold();
    void clear_all();

    // Linha 0: Frequência + Amp / LNA / VGA
    RxFrequencyField field_frequency{{0, 0}, nav_};
    Labels top_labels{
        {{11 * 8, 0}, "A", Color::light_grey()},
        {{14 * 8, 0}, "L", Color::light_grey()},
        {{18 * 8, 0}, "V", Color::light_grey()},
        {{0, 20}, "SQ:", Color::light_grey()},
    };
    RFAmpField   field_rf_amp{{12 * 8, 0}};
    LNAGainField field_lna{{15 * 8, 0}};
    VGAGainField field_vga{{19 * 8, 0}};

    // Linha 1: Squelch + Hold / Limpar (posicionados dinamicamente no construtor)
    NumberField field_squelch{{3 * 8 + 2, 20}, 2, {0, 99}, 1, ' '};
    Button      btn_hold{{128, 19, 50, 18}, "Hold"};
    Button      btn_clear{{184, 19, 52, 18}, "Clear"};

    // Painel principal adaptável (320x480 PortaRF, 240x320 H2/H4M, 320x240)
    SubtoneDashboard dashboard{{0, 40, 240, 264}};
};

}  // namespace ui
