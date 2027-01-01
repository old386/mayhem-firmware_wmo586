/*
## v1.1.0 (Claude Opus 5.6 - Max) - 01/01/2027
- **Corrigido:** tela piscando.
- **Adicionado:** distância da estação até a frequência sintonizada.
- **Alterado:** o painel mantém a leitura mais importante do sinal.
*/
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
#include "digital_scan_ipc.hpp"

#include <cstddef>
#include <cstdint>

namespace ui {

struct DigitalHitEntry {
    int64_t  freq_hz{0};
    uint8_t  proto{DigitalScanIPC::PROTO_NONE};
    uint8_t  subtype{0};
    uint8_t  rssi{0};
    uint8_t  score{0};
    uint16_t param1{0};
    uint8_t  param2{0xFF};
    int8_t   polarity{1};
    int16_t  offset_hz{0};  // Distância entre a estação e a frequência sintonizada
    uint16_t hit_count{1};
    uint16_t seen_at{0};    // Quadro de tela em que esta mesma leitura apareceu por último
};

struct DigitalLiveState {
    uint8_t     rssi{0};
    uint8_t     squelch{28};
    uint8_t     activity{0};
    bool        carrier{false};
    bool        scanning{false};
    bool        hold{false};
    bool        bb_ok{false};
    const char* band{""};
    const char* step{""};
    const char* scan_state{""};
};

class DigitalScanDashboard : public Widget {
   public:
    static constexpr size_t kMaxHistory = 32U;

    explicit DigitalScanDashboard(Rect parent_rect)
        : Widget{parent_rect} {
    }

    void paint(Painter& painter) override;

    void tick();  // Um quadro de tela (~60 Hz)
    void set_live_state(const DigitalLiveState& now);
    void on_detection(const DigitalHitEntry& entry);
    void clear_active_only();
    void clear_all();

   private:
    // Partes do painel que podem ser redesenhadas sozinhas
    static constexpr uint8_t kPartHead     = 1U;   // Moldura, modo e detalhes
    static constexpr uint8_t kPartInfo     = 2U;   // Faixa, passo e estado da varredura
    static constexpr uint8_t kPartBar      = 4U;
    static constexpr uint8_t kPartNumbers  = 8U;   // RSSI, SQ e MOD
    static constexpr uint8_t kPartCounters = 16U;
    static constexpr uint8_t kPartHistory  = 32U;

    static constexpr uint16_t kKeepReading = 30U;  // 0,5 s: cobre o intervalo entre quadros de voz
    static constexpr uint8_t  kNumbersEach = 12U;  // Números mudam até 5 vezes por segundo

    struct Layout {
        Rect card;
        Rect counters;
        Rect history;
    };

    uint8_t          parts_{0};
    uint16_t         tick_{0};
    DigitalLiveState live_{};
    bool             numbers_pending_{false};
    bool             stats_pending_{false};

    DigitalHitEntry active_{};
    bool            has_active_{false};

    uint32_t proto_counts_[6]{};  // indexado por DigitalScanIPC::Proto

    DigitalHitEntry history_[kMaxHistory]{};
    size_t          history_count_{0};
    size_t          rows_changed_{0};    // Linhas de cima que precisam ser redesenhadas
    size_t          rows_on_screen_{0};

    void   mark(uint8_t parts);
    bool   merge(DigitalHitEntry& shown, const DigitalHitEntry& entry) const;
    Layout layout() const;
    Color  signal_color() const;

    void draw_frames(Painter& painter, const Layout& l);
    void draw_head(Painter& painter, Rect card);
    void draw_info(Painter& painter, Rect card);
    void draw_bar(Painter& painter, Rect card);
    void draw_numbers(Painter& painter, Rect card);
    void draw_counters(Painter& painter, Rect area);
    void draw_history(Painter& painter, Rect area);
};

class DigitalScanView : public View {
   public:
    explicit DigitalScanView(NavigationView& nav);
    ~DigitalScanView() override;

    DigitalScanView(const DigitalScanView&) = delete;
    DigitalScanView& operator=(const DigitalScanView&) = delete;

    void focus() override;
    void on_framesync() override;
    void on_baseband_event() override;

   private:
    enum class ScanState : uint8_t {
        Idle = 0,
        Stepping,
        DwellCarrier,
        LockedDigital,
    };

    static DigitalScanIPC ipc_;

    NavigationView& nav_;
    bool            bb_ok_{false};
    bool            scanning_{false};
    bool            hold_{false};
    ScanState       scan_state_{ScanState::Idle};

    uint8_t  band_idx_{0};
    uint8_t  step_idx_{0};
    int64_t  scan_start_hz_{DigitalScanIPC::kDefaultFrequencyHz};
    int64_t  scan_end_hz_{DigitalScanIPC::kDefaultFrequencyHz + 2'000'000LL};
    int64_t  current_freq_hz_{DigitalScanIPC::kDefaultFrequencyHz};
    uint32_t tune_seq_{1};

    // Temporizadores baseados em on_framesync (~60 Hz)
    uint16_t state_ticks_{0};
    uint16_t active_timeout_ticks_{0};
    uint8_t  ui_div_{0};

    // Um rádio DMR em simplex liga e desliga a cada 30 ms. O nível mostrado é o maior dos
    // últimos 100 a 200 ms, e a portadora só some depois de 100 ms sem sinal.
    static constexpr uint8_t kHoldTicks = 6U;
    struct Peak {
        uint8_t now{0};
        uint8_t last{0};
        uint8_t value() const { return (now > last) ? now : last; }
    };
    Peak    rssi_peak_{};
    Peak    activity_peak_{};
    uint8_t peak_ticks_{0};
    uint8_t carrier_ticks_{0};
    bool    just_tuned_{false};

    bool carrier() const { return carrier_ticks_ > 0U; }

    void on_retuned();
    void tune_to(int64_t freq_hz, bool update_field);
    void step_to_next();
    void sample_level();
    void refresh_live_state();
    void apply_squelch(int32_t value);
    void toggle_scan();
    void cycle_band();
    void cycle_step();
    void toggle_hold();
    void clear_log();
    void tick_scanner();
    const char* scan_state_text() const;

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

    // Linha 1: Squelch + controles do scanner (posicionados dinamicamente no construtor)
    NumberField field_squelch{{26, 20}, 2, {0, 99}, 1, ' '};
    Button      btn_scan{{48, 19, 44, 18}, "Scan"};
    Button      btn_band{{94, 19, 48, 18}, "Band"};
    Button      btn_step{{144, 19, 44, 18}, "12.5k"};
    Button      btn_hold{{190, 19, 48, 18}, "Hold"};
    Button      btn_clear{{260, 19, 54, 18}, "Clear"};

    DigitalScanDashboard dashboard{{0, 40, 240, 264}};
};

}  // namespace ui
