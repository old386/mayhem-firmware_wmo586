/*
## v1.1.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Adicionado:** campos e evento de DCS na memória compartilhada entre a tela e o baseband.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <cstdint>

struct SubtoneRxIPC {
    static constexpr int64_t  kDefaultFrequencyHz = 146'520'000LL;  // VHF NFM (editável na tela)
    static constexpr uint32_t kBasebandSampleRate = 3'072'000U;     // 3,072 Msps (/128 = 24 kHz)
    static constexpr uint32_t kBasebandBandwidth  = 1'750'000U;
    static constexpr uint32_t kRingSize           = 16U;            // Potência de 2

    static constexpr uint8_t kEventNone  = 0U;
    static constexpr uint8_t kEventCtcss = 1U;
    static constexpr uint8_t kEventDtmf  = 2U;
    static constexpr uint8_t kEventDcs   = 3U;

    struct Event {
        uint8_t  type;       // kEventCtcss, kEventDtmf ou kEventDcs
        uint8_t  rssi;       // 0..100
        uint16_t value;      // CTCSS em décimos de Hz (885 = 88.5 Hz) ou código DCS (octal)
        uint16_t dcs_alt;    // DCS: o mesmo sinal lido com a polaridade invertida
        char     dtmf_char;  // '0'-'9', 'A'-'D', '*', '#'
        uint8_t  reserved;
    };

    // --- M0 -> M4 ---
    volatile uint8_t squelch_threshold;  // 0..99
    uint8_t          pad0[3];

    // --- M4 -> M0 (telemetria em tempo real) ---
    volatile uint8_t  rssi;                 // 0..100
    volatile uint8_t  carrier_active;       // 0 ou 1
    volatile uint16_t active_ctcss_tenths;  // 0 se não houver CTCSS
    volatile uint16_t active_dcs;           // 0 se não houver DCS (código em octal, polaridade normal)
    volatile uint16_t active_dcs_alt;       // Código equivalente na polaridade invertida
    volatile uint32_t total_blocks;

    // --- M4 -> M0 (ringbuffer SPSC lock-free) ---
    volatile uint32_t write_idx;
    volatile uint32_t read_idx;
    Event             ring[kRingSize];
};
