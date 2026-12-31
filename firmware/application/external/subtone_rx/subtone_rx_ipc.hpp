// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <cstdint>

struct SubtoneRxIPC {
    static constexpr int64_t  kDefaultFrequencyHz = 146'520'000LL;  // VHF NFM (editável no ecrã)
    static constexpr uint32_t kBasebandSampleRate = 3'072'000U;     // 3.072 Msps (/128 = 24 kHz)
    static constexpr uint32_t kBasebandBandwidth  = 1'750'000U;
    static constexpr uint32_t kRingSize           = 16U;            // Potência de 2

    static constexpr uint8_t kEventNone  = 0U;
    static constexpr uint8_t kEventCtcss = 1U;
    static constexpr uint8_t kEventDtmf  = 2U;

    struct Event {
        uint8_t  type;             // kEventCtcss ou kEventDtmf
        uint8_t  rssi;             // 0..100
        uint16_t ctcss_tenths_hz;  // Ex.: 885 = 88.5 Hz
        char     dtmf_char;        // '0'-'9', 'A'-'D', '*', '#'
        uint8_t  reserved[3];
    };

    // --- M0 -> M4 ---
    volatile uint8_t squelch_threshold;  // 0..99
    uint8_t          pad0[3];

    // --- M4 -> M0 (telemetria em tempo real) ---
    volatile uint8_t  rssi;                 // 0..100
    volatile uint8_t  carrier_active;       // 0 ou 1
    volatile uint16_t active_ctcss_tenths;  // 0 se não houver subtom
    volatile uint32_t total_blocks;

    // --- M4 -> M0 (ringbuffer SPSC lock-free) ---
    volatile uint32_t write_idx;
    volatile uint32_t read_idx;
    Event             ring[kRingSize];
};
