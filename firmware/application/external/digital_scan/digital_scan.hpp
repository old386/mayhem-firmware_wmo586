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
    uint16_t hit_count{1};
};

class DigitalScanDashboard : public Widget {
   public:
    static constexpr size_t kMaxHistory = 32U;

    explicit DigitalScanDashboard(Rect parent_rect)
        : Widget{parent_rect} {
    }

    void paint(Painter& painter) override;

    void set_live_state(uint8_t rssi,
                        uint8_t squelch,
                        uint8_t fsk4_act,
                        bool carrier,
                        bool scanning,
                        bool hold,
                        bool bb_ok,
                        const char* band_label,
                        const char* step_label,
                        const char* scan_state_label);

    void on_detection(const DigitalHitEntry& entry);
    void clear_active_only();
    void clear_all();

   private:
    uint8_t     rssi_{0};
    uint8_t     squelch_{25};
    uint8_t     fsk4_act_{0};
    bool        carrier_{false};
    bool        scanning_{false};
    bool        hold_{false};
    bool        bb_ok_{false};
    const char* band_label_{"Cur+2M"};
    const char* step_label_{"12.5k"};
    const char* scan_state_{"IDLE"};

    DigitalHitEntry active_{};
    bool            has_active_{false};

    uint32_t proto_counts_[6]{};  // indexado por DigitalScanIPC::Proto

    DigitalHitEntry history_[kMaxHistory]{};
    size_t          history_count_{0};

    void draw_main_card(Painter& painter, Rect area);
    void draw_counters_bar(Painter& painter, Rect area);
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

    struct BandPreset {
        const char* name;
        int64_t     start_hz;
        int64_t     end_hz;
        bool        relative_to_current;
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

    void tune_to(int64_t freq_hz, bool update_field);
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
