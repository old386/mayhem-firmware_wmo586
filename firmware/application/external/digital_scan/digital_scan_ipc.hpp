/*
## v1.1.0 (Claude Opus 5.6 - Max) - 01/01/2027
- **Corrigido:** sentido do NXDN (DL e UL) trocado.
- **Adicionado:** distância da estação, limite dela e valor para código não lido.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <cstdint>

struct DigitalScanIPC {
    static constexpr int64_t  kDefaultFrequencyHz = 433'920'000LL;
    static constexpr uint32_t kBasebandSampleRate = 3'072'000U;  // /128 = 24 kHz (5 amostras por símbolo)
    static constexpr uint32_t kBasebandBandwidth  = 1'750'000U;
    static constexpr uint32_t kRingSize           = 16U;         // Potência de 2
    static constexpr uint16_t kUnknownCode        = 0xFFFFU;     // param1 quando não deu para ler

    enum Proto : uint8_t {
        PROTO_NONE = 0,
        PROTO_DMR  = 1,
        PROTO_P25  = 2,
        PROTO_YSF  = 3,
        PROTO_NXDN = 4,
        PROTO_M17  = 5,
    };

    // Subtipos por protocolo:
    // DMR : 0=BS_V, 1=BS_D, 2=MS_V, 3=MS_D, 4=DMO1_V, 5=DMO1_D, 6=DMO2_V, 7=DMO2_D
    // P25 : DUID (0=HDU, 3=TDU, 5=LDU1, 7=TSDU, 10=LDU2, 12=PDU, 15=TDULC) ou 0xFF se não deu para ler
    // YSF : 0=C4FM
    // NXDN: bits[3:2]=RFCH, bits[1:0]=FUNC, bit[4]=DIR (1=repetidora/DL, 0=rádio/UL)
    // M17 : 0=LSF, 1=STREAM, 2=PACKET
    struct Detection {
        uint8_t  proto;     // Proto
        uint8_t  subtype;   // Subtipo do protocolo
        uint8_t  rssi;      // 0..100
        uint8_t  score;     // Qualidade da correlação 0..100%
        uint16_t param1;    // DMR: CC (0..15) | P25: NAC (0..0xFFF) | NXDN: LICH | outros: 0
        uint8_t  param2;    // DMR: DataType (0..15) ou 0xFF em voz | outros: 0xFF
        int8_t   polarity;  // +1 normal, -1 invertida
        uint32_t tune_seq;  // Eco da sequência de sintonia para descartar quadros obsoletos
        int16_t  offset_hz; // Distância entre a estação e a frequência sintonizada
        uint16_t reserved;
    };

    // --- M0 -> M4 ---
    volatile uint8_t  squelch_threshold;  // 0..99
    volatile uint8_t  max_offset;         // Maior distância aceita, em centenas de Hz (0 = a maior possível)
    uint8_t           pad0[2];
    volatile uint32_t tune_seq;           // Incrementado pelo M0 ao mudar frequência

    // --- M4 -> M0 (telemetria em tempo real) ---
    volatile uint8_t  rssi;               // 0..100
    volatile uint8_t  carrier_active;     // 0 ou 1
    volatile uint8_t  fsk4_activity;      // 0..100 (indicador de modulação ativa)
    volatile uint8_t  pad1;
    volatile uint32_t total_syncs;

    // --- M4 -> M0 (ringbuffer SPSC lock-free) ---
    volatile uint32_t write_idx;
    volatile uint32_t read_idx;
    Detection         ring[kRingSize];
};
