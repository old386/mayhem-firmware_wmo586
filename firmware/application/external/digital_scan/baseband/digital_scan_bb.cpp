// SPDX-License-Identifier: GPL-2.0-or-later
// Standalone Cortex-M4 Multi-4FSK (4800 sym/s) Sync & Metadata Detector
// Protocolos: DMR, P25 Phase I (C4FM), YSF (C4FM), NXDN 9600, M17

#include "digital_scan_ipc.hpp"
#include "standalone_baseband.hpp"
#include "hal.h"

#include <cstddef>
#include <cstdint>

namespace {

constexpr float kPi = 3.14159265f;

// Mapeamento comum de dibits 4FSK (DMR, P25, YSF, NXDN, M17):
// 01 -> +3, 00 -> +1, 10 -> -1, 11 -> -3
constexpr int8_t kDibitToSym[4] = {+1, +3, -1, -3};

inline uint8_t sym_to_dibit(float s) {
    if (s >= 2.0f)  return 1U;  // 01 (+3)
    if (s >= 0.0f)  return 0U;  // 00 (+1)
    if (s >= -2.0f) return 2U;  // 10 (-1)
    return 3U;                  // 11 (-3)
}

float fast_atan2f(float y, float x) {
    const float ay  = (y < 0.0f) ? -y : y;
    const float ax  = (x < 0.0f) ? -x : x;
    const float eps = 1e-10f;
    float angle;

    if (ax >= ay) {
        const float r  = ay / (ax + eps);
        const float r2 = r * r;
        angle = r * (0.999866f + r2 * (-0.3302995f + r2 * 0.180141f));
    } else {
        const float r  = ax / (ay + eps);
        const float r2 = r * r;
        angle = (kPi * 0.5f) - r * (0.999866f + r2 * (-0.3302995f + r2 * 0.180141f));
    }

    if (x < 0.0f) angle = kPi - angle;
    if (y < 0.0f) angle = -angle;
    return angle;
}

// ---------- Padrões de sincronismo oficiais (MSB primeiro) ----------

// DMR: 48 bits = 24 símbolos (todos externos +3/-3)
constexpr uint64_t kDmrSyncs[8] = {
    0x755FD7DF75F7ULL,  // 0: BS Voice
    0xDFF57D75DF5DULL,  // 1: BS Data
    0x7F7D5DD57DFDULL,  // 2: MS Voice
    0xD5D7F77FD757ULL,  // 3: MS Data
    0x5D577F7757FFULL,  // 4: DMO TS1 Voice
    0xF7FDD5DDFD55ULL,  // 5: DMO TS1 Data
    0x7DFFD5F55D5FULL,  // 6: DMO TS2 Voice
    0xD7557F5FF7F5ULL,  // 7: DMO TS2 Data
};

// P25 Phase I (C4FM): 48 bits = 24 símbolos
constexpr uint64_t kP25Sync = 0x5575F5FF77FFULL;

// YSF (Yaesu System Fusion C4FM): 40 bits = 20 símbolos
constexpr uint64_t kYsfSync = 0xD471C9634DULL;

// NXDN 9600 FSW: 20 bits = 10 símbolos
constexpr uint32_t kNxdnFsw = 0xCDF59U;

// M17: 16 bits = 8 símbolos (LSF, Stream, Packet)
constexpr uint16_t kM17Syncs[3] = {
    0x55F7U,  // 0: LSF
    0xFF5DU,  // 1: Stream
    0x75FFU,  // 2: Packet
};

struct SyncPattern {
    int8_t syms[24];
    float  energy;
    uint8_t len;
};

void build_pattern(SyncPattern& dst, uint64_t hex_bits, uint8_t num_syms) {
    dst.len    = num_syms;
    dst.energy = 0.0f;
    for (uint8_t i = 0; i < num_syms; ++i) {
        const uint8_t shift = static_cast<uint8_t>((num_syms - 1U - i) * 2U);
        const uint8_t dibit = static_cast<uint8_t>((hex_bits >> shift) & 0x3U);
        const int8_t  s     = kDibitToSym[dibit];
        dst.syms[i]         = s;
        dst.energy         += static_cast<float>(s * s);
    }
}

class Multi4FskProcessor : public standalone_bb::Processor {
   public:
    Multi4FskProcessor() {
        for (uint8_t i = 0; i < 8U; ++i) {
            build_pattern(pat_dmr_[i], kDmrSyncs[i], 24U);
        }
        build_pattern(pat_p25_, kP25Sync, 24U);
        build_pattern(pat_ysf_, kYsfSync, 20U);
        build_pattern(pat_nxdn_, kNxdnFsw, 10U);
        for (uint8_t i = 0; i < 3U; ++i) {
            build_pattern(pat_m17_[i], kM17Syncs[i], 8U);
        }
    }

    void on_signal() override {
        auto* ipc = standalone_bb::ipc<DigitalScanIPC>();
        if (!ipc) return;

        squelch_ = ipc->squelch_threshold;
        const uint32_t seq = ipc->tune_seq;
        if (seq != active_tune_seq_) {
            active_tune_seq_ = seq;
            reset_channel_state();
        }
    }

    void execute(const buffer_c8_t& buffer) override {
        auto* ipc = standalone_bb::ipc<DigitalScanIPC>();
        if (!ipc) return;

        squelch_ = ipc->squelch_threshold;
        const uint32_t seq = ipc->tune_seq;
        if (seq != active_tune_seq_) {
            active_tune_seq_ = seq;
            reset_channel_state();
        }

        bool pushed_any = false;

        for (size_t k = 0; k < buffer.count; ++k) {
            const int32_t raw_i = buffer.p[k].real();
            const int32_t raw_q = buffer.p[k].imag();

            // 1. Translação +fs/4 -> DC
            int32_t si = 0, sq = 0;
            switch (fs4_phase_ & 3U) {
                case 0U: si =  raw_i; sq =  raw_q; break;
                case 1U: si =  raw_q; sq = -raw_i; break;
                case 2U: si = -raw_i; sq = -raw_q; break;
                case 3U: si = -raw_q; sq =  raw_i; break;
            }
            ++fs4_phase_;

            // Decimação /4 (3.072 Msps -> 768 kHz)
            dec4_i_ += si;
            dec4_q_ += sq;
            if ((fs4_phase_ & 3U) != 0U) {
                continue;
            }

            // 2. CIC 2.ª ordem /16 (768 kHz -> 48 kHz = 10 amostras/símbolo a 4800 baud)
            int1_i_ += static_cast<uint32_t>(dec4_i_);
            int1_q_ += static_cast<uint32_t>(dec4_q_);
            int2_i_ += int1_i_;
            int2_q_ += int1_q_;
            dec4_i_ = 0;
            dec4_q_ = 0;

            if (++cic_cnt_ < 16U) {
                continue;
            }
            cic_cnt_ = 0U;

            const uint32_t c1_i = int2_i_ - comb1_i_;
            const uint32_t c1_q = int2_q_ - comb1_q_;
            comb1_i_ = int2_i_;
            comb1_q_ = int2_q_;

            const int32_t c2_i = static_cast<int32_t>(c1_i - comb2_i_);
            const int32_t c2_q = static_cast<int32_t>(c1_q - comb2_q_);
            comb2_i_ = c1_i;
            comb2_q_ = c1_q;

            constexpr float kScale = 1.0f / (4.0f * 16.0f * 16.0f * 128.0f);
            if (process_48k_iq(*ipc,
                               static_cast<float>(c2_i) * kScale,
                               static_cast<float>(c2_q) * kScale)) {
                pushed_any = true;
            }
        }

        if (pushed_any || ((++blocks_ & 127U) == 0U)) {
            standalone_bb::signal_host();
        }
    }

   private:
    static constexpr uint32_t kSymBufSize  = 256U;  // Potência de 2
    static constexpr uint32_t kSymBufMask  = kSymBufSize - 1U;
    static constexpr uint32_t kLookahead   = 10U;   // Permite ler SlotType/NID/LICH após SYNC

    SyncPattern pat_dmr_[8]{};
    SyncPattern pat_p25_{};
    SyncPattern pat_ysf_{};
    SyncPattern pat_nxdn_{};
    SyncPattern pat_m17_[3]{};

    uint8_t  squelch_{28U};
    uint32_t active_tune_seq_{0U};
    uint32_t blocks_{0U};

    // Estado da decimação RF -> 48 kHz
    uint32_t fs4_phase_{0U};
    int32_t  dec4_i_{0}, dec4_q_{0};
    uint32_t int1_i_{0U}, int1_q_{0U};
    uint32_t int2_i_{0U}, int2_q_{0U};
    uint32_t comb1_i_{0U}, comb1_q_{0U};
    uint32_t comb2_i_{0U}, comb2_q_{0U};
    uint32_t cic_cnt_{0U};

    // Filtro de canal I/Q + FM + RRC-like LPF
    float i_lpf1_{0.0f}, q_lpf1_{0.0f};
    float i_lpf2_{0.0f}, q_lpf2_{0.0f};
    float prev_i_{1.0f}, prev_q_{0.0f};
    float fm_lpf1_{0.0f}, fm_lpf2_{0.0f};
    float prev_fm_{0.0f};
    float rssi_avg_{0.0f};

    // Recuperação de relógio Gardner (10 amostras/símbolo) + AGC 4FSK
    float    sym_phase_{0.0f};
    float    mid_sample_{0.0f};
    bool     mid_captured_{false};
    float    prev_sym_{0.0f};
    float    dc_avg_{0.0f};
    float    env_avg_{0.15f};

    // Buffer circular de símbolos suaves normalizados (-3..+3)
    float    sym_ring_[kSymBufSize]{};
    uint32_t sym_count_{0U};

    // Cooldown anti-duplicação + confirmação M17/NXDN
    uint32_t last_emit_sym_{0U};
    uint32_t last_m17_sym_{0U};
    uint8_t  last_m17_type_{0xFFU};

    void reset_channel_state() {
        i_lpf1_ = q_lpf1_ = i_lpf2_ = q_lpf2_ = 0.0f;
        prev_i_ = 1.0f;
        prev_q_ = 0.0f;
        fm_lpf1_ = fm_lpf2_ = prev_fm_ = 0.0f;
        rssi_avg_     = 0.0f;
        sym_phase_    = 0.0f;
        mid_sample_   = 0.0f;
        mid_captured_ = false;
        prev_sym_     = 0.0f;
        dc_avg_       = 0.0f;
        env_avg_      = 0.15f;
        sym_count_    = 0U;
        last_emit_sym_ = 0U;
        last_m17_sym_  = 0U;
        last_m17_type_ = 0xFFU;
        for (uint32_t i = 0; i < kSymBufSize; ++i) {
            sym_ring_[i] = 0.0f;
        }
    }

    uint8_t compute_rssi_pct() const {
        float p = rssi_avg_;
        if (p < 1e-7f) return 0U;
        int32_t score = 0;
        while (p < 1.0f && score < 100) {
            p *= 1.26f;
            score += 2;
        }
        int32_t pct = 100 - score;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        return static_cast<uint8_t>(pct);
    }

    bool push_detection(DigitalScanIPC& ipc,
                        uint8_t proto,
                        uint8_t subtype,
                        uint8_t rssi_pct,
                        uint8_t score_pct,
                        uint16_t param1,
                        uint8_t param2,
                        int8_t polarity) {
        const uint32_t wr = ipc.write_idx;
        const uint32_t rd = ipc.read_idx;
        if ((wr - rd) >= DigitalScanIPC::kRingSize) {
            return false;
        }
        DigitalScanIPC::Detection& d = ipc.ring[wr & (DigitalScanIPC::kRingSize - 1U)];
        d.proto    = proto;
        d.subtype  = subtype;
        d.rssi     = rssi_pct;
        d.score    = score_pct;
        d.param1   = param1;
        d.param2   = param2;
        d.polarity = polarity;
        d.tune_seq = active_tune_seq_;
        __DMB();
        ipc.write_idx   = wr + 1U;
        ipc.total_syncs = ipc.total_syncs + 1U;
        return true;
    }

    // Correlação normalizada ao quadrado: retorna cos^2 (0..1) e preenche polarity (+1/-1)
    float correlate(const SyncPattern& pat, uint32_t sync_end_idx, int8_t& out_pol) const {
        const uint32_t start = sync_end_idx + 1U - pat.len;
        float dot   = 0.0f;
        float e_sig = 0.0f;

        for (uint8_t i = 0; i < pat.len; ++i) {
            const float s = sym_ring_[(start + i) & kSymBufMask];
            dot   += s * static_cast<float>(pat.syms[i]);
            e_sig += s * s;
        }

        if (e_sig < pat.energy * 0.35f) {
            out_pol = 1;
            return 0.0f;
        }

        out_pol = (dot >= 0.0f) ? 1 : -1;
        const float denom = e_sig * pat.energy;
        return (dot * dot) / (denom + 1e-6f);
    }

    // Extrai N símbolos a partir de start_idx aplicando polaridade (+1 ou -1)
    uint32_t read_dibits(uint32_t start_idx, uint8_t num_syms, int8_t pol) const {
        uint32_t bits = 0U;
        const float fp = static_cast<float>(pol);
        for (uint8_t i = 0; i < num_syms; ++i) {
            const float s = sym_ring_[(start_idx + i) & kSymBufMask] * fp;
            bits = (bits << 2) | sym_to_dibit(s);
        }
        return bits;
    }

    // Valida 8 símbolos externos do LICH NXDN logo após o FSW (paridade par)
    bool decode_nxdn_lich(uint32_t lich_start, int8_t pol, uint8_t& out_lich) const {
        const float fp = static_cast<float>(pol);
        uint8_t lich   = 0U;
        uint8_t parity = 0U;
        uint8_t inner_cnt = 0U;

        for (uint8_t i = 0; i < 8U; ++i) {
            const float s  = sym_ring_[(lich_start + i) & kSymBufMask] * fp;
            const float as = (s < 0.0f) ? -s : s;
            if (as < 1.35f) {
                ++inner_cnt;
            }
            const uint8_t bit = (s < 0.0f) ? 1U : 0U;  // -3 -> 1, +3 -> 0
            lich = static_cast<uint8_t>((lich << 1) | bit);
            if (i < 7U) parity ^= bit;
        }

        const uint8_t rx_par = lich & 1U;
        if (inner_cnt > 1U || parity != rx_par) {
            return false;
        }
        // RFCH (2b) | FUNC (2b) | OPT (2b) | DIR (1b) | P (1b)
        const uint8_t rfch = (lich >> 6) & 0x03U;
        if (rfch == 3U) {
            return false;  // Combinação reservada ajuda a filtrar falsos positivos
        }
        out_lich = lich;
        return true;
    }

    bool check_m17_preamble(uint32_t sync_start, int8_t pol) const {
        // Verifica 8 símbolos alternados (+3, -3, +3, -3...) imediatamente antes do SYNC M17
        const float fp = static_cast<float>(pol);
        uint8_t ok = 0U;
        for (uint8_t i = 1; i <= 8U; ++i) {
            const float s1 = sym_ring_[(sync_start - i) & kSymBufMask] * fp;
            const float s2 = sym_ring_[(sync_start - i - 1U) & kSymBufMask] * fp;
            if ((s1 * s2) < -2.2f) {
                ++ok;
            }
        }
        return (ok >= 6U);
    }

    bool process_48k_iq(DigitalScanIPC& ipc, float i_in, float q_in) {
        // Filtro de canal I/Q 2 polos (~6 kHz em Fs=48 kHz)
        constexpr float kAlphaIq = 0.45f;
        i_lpf1_ += kAlphaIq * (i_in - i_lpf1_);
        q_lpf1_ += kAlphaIq * (q_in - q_lpf1_);
        i_lpf2_ += kAlphaIq * (i_lpf1_ - i_lpf2_);
        q_lpf2_ += kAlphaIq * (q_lpf1_ - q_lpf2_);

        const float pwr = i_lpf2_ * i_lpf2_ + q_lpf2_ * q_lpf2_;
        rssi_avg_ += 0.004f * (pwr - rssi_avg_);

        const uint8_t rssi_pct = compute_rssi_pct();
        const bool    carrier  = (rssi_pct >= squelch_);

        ipc.rssi           = rssi_pct;
        ipc.carrier_active = carrier ? 1U : 0U;

        // Discriminador polar FM
        const float num = prev_i_ * q_lpf2_ - prev_q_ * i_lpf2_;
        const float den = prev_i_ * i_lpf2_ + prev_q_ * q_lpf2_;
        prev_i_ = i_lpf2_;
        prev_q_ = q_lpf2_;

        const float fm_raw = fast_atan2f(num, den);

        // Suavização baseband (aproximação leve de filtro casado RRC para 4800 baud)
        constexpr float kAlphaFm = 0.38f;
        fm_lpf1_ += kAlphaFm * (fm_raw - fm_lpf1_);
        fm_lpf2_ += kAlphaFm * (fm_lpf1_ - fm_lpf2_);

        if (!carrier) {
            ipc.fsk4_activity = 0U;
            prev_fm_ = fm_lpf2_;
            return false;
        }

        // Indicador visual de atividade de desvio (~±1.9 a ±2.4 kHz em Fs=48 kHz -> 0.25..0.32 rad)
        int32_t mod_pct = static_cast<int32_t>(env_avg_ * 320.0f);
        if (mod_pct > 100) mod_pct = 100;
        if (mod_pct < 0) mod_pct = 0;
        ipc.fsk4_activity = static_cast<uint8_t>(mod_pct);

        // Recuperação de relógio Gardner (10.0 amostras/símbolo)
        sym_phase_ += 1.0f;

        if (!mid_captured_ && sym_phase_ >= 5.0f) {
            mid_sample_   = fm_lpf2_ - dc_avg_;
            mid_captured_ = true;
        }

        bool emitted = false;
        if (sym_phase_ >= 10.0f) {
            const float frac = sym_phase_ - 10.0f;
            const float cur_raw = fm_lpf2_ - frac * (fm_lpf2_ - prev_fm_);

            // Rastreamento lento de DC (AFC) e amplitude 4FSK
            dc_avg_ += 0.0025f * (cur_raw - dc_avg_);
            const float cur = cur_raw - dc_avg_;
            const float ac  = (cur < 0.0f) ? -cur : cur;
            env_avg_ += 0.006f * (ac - env_avg_);
            if (env_avg_ < 0.03f) env_avg_ = 0.03f;

            // Erro de temporização Gardner
            const float inv_e = 1.0f / (env_avg_ * env_avg_ + 1e-4f);
            float err = mid_sample_ * (cur - prev_sym_) * inv_e * 0.14f;
            if (err > 0.35f)  err = 0.35f;
            if (err < -0.35f) err = -0.35f;

            sym_phase_    = sym_phase_ - 10.0f + err;
            mid_captured_ = false;
            prev_sym_     = cur;

            // Normaliza símbolo para escala nominal {-3, -1, +1, +3} (média |s| ≈ 2.0)
            float norm = cur * (2.0f / env_avg_);
            if (norm > 3.5f)  norm = 3.5f;
            if (norm < -3.5f) norm = -3.5f;

            sym_ring_[sym_count_ & kSymBufMask] = norm;
            ++sym_count_;

            if (sym_count_ >= 40U) {
                emitted = inspect_sync_window(ipc, rssi_pct);
            }
        }

        prev_fm_ = fm_lpf2_;
        return emitted;
    }

    bool inspect_sync_window(DigitalScanIPC& ipc, uint8_t rssi_pct) {
        // Analisa o fim do SYNC 10 símbolos atrás para já ter os símbolos posteriores no buffer
        const uint32_t sync_end = sym_count_ - 1U - kLookahead;

        // Evita disparar múltiplos eventos na mesma janela de pico
        if ((sync_end - last_emit_sym_) < 16U) {
            return false;
        }

        float   best_c2    = 0.0f;
        uint8_t best_proto = DigitalScanIPC::PROTO_NONE;
        uint8_t best_sub   = 0U;
        uint16_t best_p1   = 0U;
        uint8_t best_p2    = 0xFFU;
        int8_t  best_pol   = 1;

        // 1. DMR (8 padrões de 24 símbolos, limiar cos >= 0.80 -> cos^2 >= 0.64)
        for (uint8_t i = 0; i < 8U; ++i) {
            int8_t pol = 1;
            const float c2 = correlate(pat_dmr_[i], sync_end, pol);
            if (c2 >= 0.64f && c2 > best_c2) {
                best_c2    = c2;
                best_proto = DigitalScanIPC::PROTO_DMR;
                best_sub   = i;
                best_pol   = pol;
                best_p1    = 0U;
                best_p2    = 0xFFU;

                // Para bursts de Dados (índices ímpares: 1, 3, 5, 7), lê Slot Type (bits 0..7 sistemáticos)
                if ((i & 1U) != 0U) {
                    // 5 símbolos imediatamente antes do SYNC contêm os 10 primeiros bits do Golay(20,8):
                    // bits [9:6] = Color Code (4b), bits [5:2] = Data Type (4b)
                    const uint32_t st1 = read_dibits(sync_end - 23U - 5U, 5U, pol);
                    best_p1 = static_cast<uint16_t>((st1 >> 6) & 0x0FU);  // CC 0..15
                    best_p2 = static_cast<uint8_t>((st1 >> 2) & 0x0FU);   // Data Type 0..15
                }
            }
        }

        // 2. P25 Phase I (24 símbolos, limiar cos^2 >= 0.64)
        {
            int8_t pol = 1;
            const float c2 = correlate(pat_p25_, sync_end, pol);
            if (c2 >= 0.64f && c2 > best_c2) {
                // Primeiros 8 símbolos após Frame Sync = 12b NAC + 4b DUID (antes do status symbol #35)
                const uint32_t nid_head = read_dibits(sync_end + 1U, 8U, pol);
                best_c2    = c2;
                best_proto = DigitalScanIPC::PROTO_P25;
                best_p1    = static_cast<uint16_t>((nid_head >> 4) & 0xFFFU);  // NAC
                best_sub   = static_cast<uint8_t>(nid_head & 0x0FU);           // DUID
                best_p2    = 0xFFU;
                best_pol   = pol;
            }
        }

        // 3. YSF / C4FM (20 símbolos, limiar cos^2 >= 0.68)
        {
            int8_t pol = 1;
            const float c2 = correlate(pat_ysf_, sync_end, pol);
            if (c2 >= 0.68f && c2 > best_c2) {
                best_c2    = c2;
                best_proto = DigitalScanIPC::PROTO_YSF;
                best_sub   = 0U;
                best_p1    = 0U;
                best_p2    = 0xFFU;
                best_pol   = pol;
            }
        }

        // 4. NXDN 9600 (10 símbolos FSW + validação rigorosa do LICH de 8 símbolos externos)
        if (best_proto == DigitalScanIPC::PROTO_NONE) {
            int8_t pol = 1;
            const float c2 = correlate(pat_nxdn_, sync_end, pol);
            if (c2 >= 0.76f) {
                uint8_t lich = 0U;
                if (decode_nxdn_lich(sync_end + 1U, pol, lich)) {
                    best_c2    = c2;
                    best_proto = DigitalScanIPC::PROTO_NXDN;
                    best_p1    = lich;
                    const uint8_t rfch = (lich >> 6) & 0x03U;
                    const uint8_t func = (lich >> 4) & 0x03U;
                    const uint8_t dir  = (lich >> 1) & 0x01U;
                    best_sub   = static_cast<uint8_t>((dir << 4) | (rfch << 2) | func);
                    best_p2    = 0xFFU;
                    best_pol   = pol;
                }
            }
        }

        // 5. M17 (8 símbolos + confirmação por preâmbulo alternado ou periodicidade 192 símbolos)
        if (best_proto == DigitalScanIPC::PROTO_NONE) {
            for (uint8_t i = 0; i < 3U; ++i) {
                int8_t pol = 1;
                const float c2 = correlate(pat_m17_[i], sync_end, pol);
                if (c2 >= 0.80f) {
                    const uint32_t sync_start = sync_end + 1U - 8U;
                    const uint32_t delta      = sync_end - last_m17_sym_;
                    const bool periodic_ok    = (last_m17_type_ == i) &&
                                                (delta >= 190U && delta <= 194U);
                    const bool preamble_ok    = check_m17_preamble(sync_start, pol);

                    last_m17_sym_  = sync_end;
                    last_m17_type_ = i;

                    if (periodic_ok || preamble_ok) {
                        best_c2    = c2;
                        best_proto = DigitalScanIPC::PROTO_M17;
                        best_sub   = i;
                        best_p1    = 0U;
                        best_p2    = 0xFFU;
                        best_pol   = pol;
                        break;
                    }
                }
            }
        }

        if (best_proto == DigitalScanIPC::PROTO_NONE) {
            return false;
        }

        last_emit_sym_ = sync_end;
        uint8_t score_pct = static_cast<uint8_t>(best_c2 * 100.0f);
        if (score_pct > 100U) score_pct = 100U;

        return push_detection(ipc, best_proto, best_sub, rssi_pct, score_pct,
                              best_p1, best_p2, best_pol);
    }
};

}  // namespace

int main() {
    static Multi4FskProcessor processor;
    standalone_bb::run(processor, baseband::Direction::Receive,
                       DigitalScanIPC::kBasebandSampleRate, true);
    return 0;
}
