/*
## v1.2.1 (Claude Opus 5.6 - Max) - 01/01/2027
- **Corrigido:** "ERRO BB" ao abrir o app compilado pelo GitHub.

## v1.2.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Adicionado:** áudio do canal no alto-falante, sem o ronco do subtom e mudo quando o squelch fecha.

## v1.1.0 (Claude Opus 5.6 - Max) - 30/12/2026
- **Corrigido:** canal vizinho (12,5 kHz) não abre mais o squelch nem mostra o subtom dele; DTMF rápido não perde dígitos com subtom ligado.
- **Adicionado:** detector de DCS com os 104 códigos, normal e invertido.
- **Alterado:** filtros do kit no lugar dos antigos, com menos carga estimada no processador; squelch com folga no limite; cada subtom é avisado uma vez por transmissão.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
// Baseband Cortex-M4 independente: NFM de 12,5 kHz com detector de
// CTCSS (50 tons EIA/TIA), DCS (104 códigos) e DTMF, com áudio a 48 kHz.

#include "subtone_rx_ipc.hpp"
#include "standalone_baseband.hpp"

#include "audio_dma.hpp"
#include "dsp_decimate.hpp"
#include "dsp_fir_taps.hpp"
#include "hal.h"

#include <array>
#include <cstddef>
#include <cstdint>

#if defined(__arm__)
// O crt0 do kit enche as pilhas com um padrão antes do main(), e o compilador troca
// esse laço por memset(). A memset() de alguns compiladores (como o do Debian, usado no
// GitHub Actions) guarda o endereço de volta na própria pilha que está enchendo, e o M4
// trava ali. Esta versão não usa a pilha.
extern "C" __attribute__((naked, used)) void* memset(void*, int, size_t) {
    asm volatile(
        "mov  r3, r0        \n"
        "cbz  r2, 2f        \n"
        "1:                 \n"
        "strb r1, [r3], #1  \n"
        "subs r2, r2, #1    \n"
        "bne  1b            \n"
        "2:                 \n"
        "bx   lr            \n");
}
#endif

namespace {

constexpr float kPi    = 3.14159265f;
constexpr float kTwoPi = 6.28318530f;

constexpr uint32_t kNumCtcss = 50U;
constexpr uint16_t kCtcssTenths[kNumCtcss] = {
     670,  693,  719,  744,  770,  797,  825,  854,  885,  915,
     948,  974, 1000, 1035, 1072, 1109, 1148, 1188, 1230, 1273,
    1318, 1365, 1413, 1462, 1514, 1567, 1598, 1622, 1655, 1679,
    1713, 1738, 1773, 1799, 1835, 1862, 1899, 1928, 1966, 1995,
    2035, 2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541
};

constexpr uint32_t kNumDcs = 104U;
constexpr uint16_t kDcsCodes[kNumDcs] = {  // Em octal, como no rádio
    0023, 0025, 0026, 0031, 0032, 0036, 0043, 0047, 0051, 0053, 0054, 0065, 0071,
    0072, 0073, 0074, 0114, 0115, 0116, 0122, 0125, 0131, 0132, 0134, 0143, 0145,
    0152, 0155, 0156, 0162, 0165, 0172, 0174, 0205, 0212, 0223, 0225, 0226, 0243,
    0244, 0245, 0246, 0251, 0252, 0255, 0261, 0263, 0265, 0266, 0271, 0274, 0306,
    0311, 0315, 0325, 0331, 0332, 0343, 0346, 0351, 0356, 0364, 0365, 0371, 0411,
    0412, 0413, 0423, 0431, 0432, 0445, 0446, 0452, 0454, 0455, 0462, 0464, 0465,
    0466, 0503, 0506, 0516, 0523, 0526, 0532, 0546, 0565, 0606, 0612, 0624, 0627,
    0631, 0632, 0654, 0662, 0664, 0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754
};

// Monta a palavra Golay de 23 bits: 9 bits do código, "100" fixo e 11 de paridade
constexpr uint32_t dcs_word(uint16_t code) {
    const uint32_t data = 0x800U | code;
    uint32_t rem = data;
    for (uint32_t i = 0; i < 12U; ++i) {
        rem <<= 1;
        if (rem & 0x1000U) rem ^= 0x08EAU;
    }
    return data | ((rem & 0x0FFEU) << 11);
}

struct DcsTable {
    uint32_t word[kNumDcs]{};
    constexpr DcsTable() {
        for (uint32_t i = 0; i < kNumDcs; ++i) {
            word[i] = dcs_word(kDcsCodes[i]);
        }
    }
};
constexpr DcsTable kDcs{};  // Calculada na compilação, fica na flash

constexpr float kDtmfRows[4] = {697.0f, 770.0f, 852.0f, 941.0f};
constexpr float kDtmfCols[4] = {1209.0f, 1336.0f, 1477.0f, 1633.0f};
constexpr char  kDtmfMap[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'},
};

float fast_cosf(float x) {
    while (x > kPi)  x -= kTwoPi;
    while (x < -kPi) x += kTwoPi;
    if (x < 0.0f) x = -x;

    bool negate = false;
    if (x > kPi * 0.5f) {
        x = kPi - x;
        negate = true;
    }
    const float x2 = x * x;
    const float c  = 1.0f + x2 * (-0.5f + x2 * (0.04166667f - 0.00138889f * x2));
    return negate ? -c : c;
}

float fast_atan2f(float y, float x) {
    const float ay  = (y < 0.0f) ? -y : y;
    const float ax  = (x < 0.0f) ? -x : x;
    const float eps = 1e-10f;
    const bool  swap = ay > ax;

    const float r  = swap ? (ax / (ay + eps)) : (ay / (ax + eps));
    const float r2 = r * r;
    float angle = r * (0.9998660f + r2 * (-0.3302995f + r2 * (0.1801410f + r2 * (-0.0851330f + r2 * 0.0208351f))));

    if (swap)     angle = (kPi * 0.5f) - angle;
    if (x < 0.0f) angle = kPi - angle;
    if (y < 0.0f) angle = -angle;
    return angle;
}

float fast_log2f(float x) {
    union {
        float    f;
        uint32_t u;
    } v{x};
    const float e = static_cast<float>(static_cast<int32_t>(v.u >> 23) - 127);
    v.u = (v.u & 0x007FFFFFU) | 0x3F800000U;
    return e + (v.f * (2.0f - 0.33333333f * v.f) - 1.6666667f);
}

struct Biquad {
    float b0, b1, b2, a1, a2;
    float z1{0.0f}, z2{0.0f};

    float run(float x) {
        const float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }

    void reset() {
        z1 = z2 = 0.0f;
    }
};

/* Filtro de canal: 48 kHz -> 24 kHz, 80 coeficientes simétricos em Q15.
 * Passa até 5,6 kHz e atenua mais de 50 dB a partir de 7,5 kHz, o que separa
 * canais de 12,5 kHz. */
class ChannelFilter {
   public:
    void execute(const complex16_t* in, float& out_i, float& out_q) {
        push(in[0]);
        push(in[1]);

        const int16_t* const a_i = &hist_i_[head_];
        const int16_t* const a_q = &hist_q_[head_];
        int32_t acc_i = 0;
        int32_t acc_q = 0;
        for (size_t k = 0; k < kTaps / 2U; ++k) {
            const int32_t c = kHalfTaps[k];
            acc_i += c * (a_i[k] + a_i[kTaps - 1U - k]);
            acc_q += c * (a_q[k] + a_q[kTaps - 1U - k]);
        }
        out_i = static_cast<float>(acc_i) * kScale;
        out_q = static_cast<float>(acc_q) * kScale;
    }

   private:
    static constexpr size_t kTaps  = 80U;
    static constexpr float  kScale = 1.0f / (32768.0f * 34340.0f);  // 1.0 = conversor no máximo
    static constexpr int16_t kHalfTaps[kTaps / 2U] = {
            7,     0,   -14,   -32,   -43,   -32,     3,    45,    66,    42,
          -24,   -92,  -111,   -49,    68,   167,   165,    36,  -154,  -276,
         -217,    21,   302,   423,   250,  -156,  -544,  -615,  -231,   435,
          954,   882,    88, -1066, -1822, -1404,   518,  3547,  6647,  8602,
    };

    // Cada amostra entra em dobro, para a janela ser sempre contínua
    int16_t hist_i_[kTaps * 2U]{};
    int16_t hist_q_[kTaps * 2U]{};
    size_t  head_{0U};

    void push(const complex16_t s) {
        hist_i_[head_] = hist_i_[head_ + kTaps] = s.real();
        hist_q_[head_] = hist_q_[head_ + kTaps] = s.imag();
        if (++head_ == kTaps) head_ = 0U;
    }
};

/* Áudio do canal a 24 kHz: tira o subtom (40 dB ou mais até 254,1 Hz), corta o chiado
 * acima de 3 kHz e desfaz a pré-ênfase do transmissor. A saída já está na escala de
 * 16 bits: um tom de 1 kHz com desvio de 5 kHz chega à metade do máximo. */
class VoiceFilter {
   public:
    float run(float x) {
        for (auto& stage : stages_) {
            x = stage.run(x);
        }
        deemph_ += kDeemph * (x - deemph_);
        return deemph_ * kGain;
    }

    void reset() {
        for (auto& stage : stages_) {
            stage.reset();
        }
        deemph_ = 0.0f;
    }

   private:
    static constexpr float kDeemph = 0.07553475f;  // -6 dB por oitava a partir de 300 Hz
    static constexpr float kGain   = 43434.0f;

    Biquad stages_[5]{
        // Passa-altas de 300 Hz, 6a ordem
        {0.931988640f, -1.863399885f, 0.931988640f, -1.809118015f, 0.826792533f},
        {0.925710276f, -1.848342863f, 0.925710276f, -1.962717313f, 0.970340127f},
        {0.976171578f, -1.947745561f, 0.976171578f, -1.988917373f, 0.994981456f},
        // Passa-baixas de 3 kHz, 4a ordem
        {0.073878687f, 0.064705521f, 0.073878687f, -1.271120582f, 0.482677818f},
        {0.388310602f, -0.247760832f, 0.388310602f, -1.263420040f, 0.826015517f},
    };
    float deemph_{0.0f};
};

/* DCS: palavra Golay (23,12) repetida sem parar a 134,4 bit/s, bit 0 primeiro e
 * bit 1 = desvio positivo (ETSI TS 103 236). Um código invertido é idêntico a outro
 * código normal (023 invertido = 047 normal), então basta procurar os normais.
 * O 645 de alguns rádios é o mesmo sinal do 526 e aparece como 526.
 *
 * A cada 2 ms os últimos 23 bits são comparados com os 104 códigos. A nota vai de 0 a 1
 * e considera a onda inteira: um tom puro de CTCSS não passa de 0,55 e voz não passa
 * de 0,35. O código só vale se reaparecer um período (171 ms) depois. */
class DcsDecoder {
   public:
    DcsDecoder() {
        for (uint32_t i = 0; i < kBits; ++i) {
            offset_[i] = static_cast<uint16_t>(static_cast<float>(kBits - 1U - i) * kSamplesPerBit + 0.5f);
        }
        reset();
    }

    void reset() {
        clear_hits();
        peak_[0] = peak_[1] = Peak{};
        pos_    = 0U;
        locked_ = kNone;
    }

    bool     locked() const { return locked_ != kNone; }
    uint16_t code() const { return locked() ? kDcsCodes[locked_] : 0U; }

    // Código que o mesmo sinal representa com a polaridade invertida
    uint16_t alt_code() const {
        if (!locked()) return 0U;
        uint32_t w = ~kDcs.word[locked_] & kWordMask;
        for (uint32_t r = 0; r < kBits; ++r) {
            w = (w >> 1) | ((w & 1U) << (kBits - 1U));
            for (uint32_t i = 0; i < kNumDcs; ++i) {
                if (kDcs.word[i] == w) return kDcsCodes[i];
            }
        }
        return 0U;
    }

    // Recebe uma amostra a 1,5 kHz. Devolve true quando trava em um código novo.
    bool feed(float x) {
        ring_[pos_ & kRingMask] = x;
        ++pos_;
        if (pos_ < kWindow || (pos_ % kHop) != 0U) {
            return false;
        }

        const uint32_t hop = pos_ / kHop;
        uint32_t index = kNone;
        const float grade = search(index);

        if (hop % kPeriodHops == 0U) {
            peak_[1] = peak_[0];
            peak_[0] = Peak{};
        }
        if (grade > peak_[0].grade) {
            peak_[0] = Peak{grade, index};
        }

        bool fresh = false;
        if (index == locked_) {
            if (grade > kHoldGrade * kHoldGrade) locked_hop_ = hop;
        } else if (grade > kLockGrade * kLockGrade) {
            fresh = confirm(index, hop, grade);
        }
        if (locked() && (hop - locked_hop_) > kReleaseHops) {
            locked_ = kNone;
        }
        return fresh;
    }

   private:
    static constexpr uint32_t kNone          = 0xFFFFFFFFU;
    static constexpr uint32_t kBits          = 23U;
    static constexpr uint32_t kWordMask      = 0x7FFFFFU;
    static constexpr float    kSamplesPerBit = 1500.0f / 134.4f;  // 11,16
    static constexpr uint32_t kIntegrate     = 11U;               // Média sobre um bit
    static constexpr uint32_t kRingSize      = 512U;              // Potência de 2
    static constexpr uint32_t kRingMask      = kRingSize - 1U;
    static constexpr uint32_t kWindow        = 257U;              // 23 bits em amostras
    static constexpr uint32_t kHop           = 3U;                // Uma busca a cada 2 ms
    static constexpr uint32_t kPeriodHops    = 86U;               // 23 bits / 2 ms = 85,6
    static constexpr uint32_t kSlackHops     = 2U;
    static constexpr uint32_t kReleaseHops   = 215U;              // Solta após 2,5 períodos
    static constexpr float    kLockGrade     = 0.65f;             // Nota para travar
    static constexpr float    kHoldGrade     = 0.40f;             // Nota para continuar travado
    static constexpr float    kMinEnergy     = 0.02f;             // Desvio de uns 30 Hz

    struct Peak {
        float    grade{0.0f};
        uint32_t index{kNone};
    };

    uint16_t offset_[kBits]{};
    float    ring_[kRingSize]{};
    uint32_t pos_{0U};
    uint32_t last_hop_[kNumDcs]{};  // Última vez que cada código apareceu (0 = nunca)
    Peak     peak_[2]{};            // Melhor código do período atual e do anterior
    uint32_t locked_{kNone};
    uint32_t locked_hop_{0U};

    void clear_hits() {
        for (uint32_t i = 0; i < kNumDcs; ++i) {
            last_hop_[i] = 0U;
        }
    }

    // Procura o código mais parecido com a janela atual. Devolve o quadrado da nota.
    float search(uint32_t& index) const {
        float sum    = 0.0f;
        float energy = 0.0f;
        for (uint32_t k = 1U; k <= kWindow; ++k) {
            const float v = ring_[(pos_ - k) & kRingMask];
            sum += v;
            energy += v * v;
        }
        energy -= sum * sum * (1.0f / static_cast<float>(kWindow));
        if (energy < kMinEnergy) {
            return 0.0f;
        }

        float bit[kBits + 1U];
        float mean = 0.0f;
        for (uint32_t i = 0; i < kBits; ++i) {
            const uint32_t end = pos_ - 1U - offset_[i];
            float s = 0.0f;
            for (uint32_t k = 0; k < kIntegrate; ++k) {
                s += ring_[(end - k) & kRingMask];
            }
            bit[i] = s;
            mean += s;
        }
        mean *= 1.0f / static_cast<float>(kBits);
        for (uint32_t i = 0; i < kBits; ++i) {
            bit[i] -= mean;
        }
        bit[kBits] = 0.0f;

        // Somas prontas para cada grupo de 4 bits: cada código vira 6 consultas
        float part[6][16];
        for (uint32_t g = 0; g < 6U; ++g) {
            part[g][0] = 0.0f;
            for (uint32_t m = 1U; m < 16U; ++m) {
                const uint32_t low = (m & 1U) ? 0U : (m & 2U) ? 1U : (m & 4U) ? 2U : 3U;
                part[g][m] = part[g][m & (m - 1U)] + bit[g * 4U + low];
            }
        }

        float best = 0.0f;
        for (uint32_t i = 0; i < kNumDcs; ++i) {
            const uint32_t w = kDcs.word[i];
            const float s = part[0][w & 15U] + part[1][(w >> 4) & 15U] + part[2][(w >> 8) & 15U] +
                            part[3][(w >> 12) & 15U] + part[4][(w >> 16) & 15U] + part[5][(w >> 20) & 15U];
            if (s > best) {
                best  = s;
                index = i;
            }
        }

        // Toda palavra da tabela tem 11 ou 12 bits em 1, então a norma é a mesma para todas
        constexpr float kNorm = 11.0f * 12.0f / 23.0f * static_cast<float>(kIntegrate);
        return (best * best) / (kNorm * energy);
    }

    // O código precisa reaparecer um ou dois períodos depois para travar, sem que
    // outro código tenha combinado melhor com o sinal nesse tempo
    bool confirm(uint32_t index, uint32_t hop, float grade) {
        const uint32_t last  = last_hop_[index];
        const uint32_t delta = hop - last;
        if (last != 0U && delta <= 3U) {
            return false;  // Ainda é o mesmo pico
        }
        last_hop_[index] = hop;

        const bool one_period  = (delta >= kPeriodHops - kSlackHops) && (delta <= kPeriodHops + kSlackHops);
        const bool two_periods = (delta >= 2U * kPeriodHops - 3U) && (delta <= 2U * kPeriodHops + kSlackHops);
        if (last == 0U || !(one_period || two_periods)) {
            return false;
        }
        for (const auto& p : peak_) {
            if (p.index != index && p.grade > grade) return false;
        }
        locked_     = index;
        locked_hop_ = hop;
        clear_hits();
        return true;
    }
};

class SubtoneProcessor : public standalone_bb::Processor {
   public:
    SubtoneProcessor() {
        decim_0_.configure(taps_12k5_decim_0.taps);
        decim_1_.configure(taps_12k5_decim_1.taps);
        init_goertzel_coeffs();
    }

    void execute(const buffer_c8_t& buffer) override {
        auto* ipc = standalone_bb::ipc<SubtoneRxIPC>();
        if (!ipc) {
            return;
        }

        // 3,072 Msps (+fs/4 -> DC) -> 384 kHz -> 48 kHz com os filtros do kit
        const auto iq_384k = decim_0_.execute(buffer, work_buffer_);
        const auto iq_48k  = decim_1_.execute(iq_384k, work_buffer_);

        // 48 kHz -> 24 kHz com o filtro de canal: 16 amostras por bloco
        const size_t n = (iq_48k.count / 2U < kBlock) ? (iq_48k.count / 2U) : kBlock;
        float i_24k[kBlock];
        float q_24k[kBlock];
        float power = 0.0f;
        for (size_t k = 0; k < n; ++k) {
            channel_.execute(&iq_48k.p[k * 2U], i_24k[k], q_24k[k]);
            power += i_24k[k] * i_24k[k] + q_24k[k] * q_24k[k];
        }
        if (n == 0U) {
            return;
        }
        power /= static_cast<float>(n);
        update_squelch(*ipc, power);

        bool  pushed_any = false;
        float voice[kBlock];
        for (size_t k = 0; k < n; ++k) {
            if (process_24k_iq(*ipc, i_24k[k], q_24k[k], voice[k])) {
                pushed_any = true;
            }
        }
        play(voice, n, power);

        ++blocks_;
        if (pushed_any || (blocks_ & 255U) == 0U) {
            standalone_bb::signal_host();
        }
    }

   private:
    static constexpr size_t   kBlock     = 16U;
    static constexpr float    kCtcssFs   = 1500.0f;  // 24 kHz / 16
    static constexpr uint32_t kCtcssN    = 600U;     // 400 ms (resolução de 2,5 Hz)
    static constexpr float    kDtmfFs    = 8000.0f;  // 24 kHz / 3
    static constexpr uint32_t kDtmfN     = 160U;     // 20 ms, com uma janela nova a cada 10 ms
    static constexpr uint8_t  kDtmfHits  = 3U;       // Janelas seguidas para aceitar um dígito
    static constexpr uint8_t  kDtmfGap   = 3U;       // Janelas sem tom para aceitar o próximo
    static constexpr uint8_t  kCtcssGap  = 2U;       // Janelas ruins seguidas para soltar o CTCSS
    static constexpr uint32_t kDcSettle  = 1000U;    // 42 ms de acerto rápido do centro
    static constexpr uint32_t kVoiceWait = 480U;     // 20 ms mudo enquanto o centro se acerta
    static constexpr uint8_t  kSqMargin  = 3U;       // Folga para o squelch fechar

    uint32_t blocks_{0U};

    // Decimação e filtro de canal
    std::array<complex16_t, 256> work_{};
    const buffer_c16_t work_buffer_{work_.data(), work_.size()};
    dsp::decimate::FIRC8xR16x24FS4Decim8 decim_0_{};
    dsp::decimate::FIRC16xR16x32Decim8   decim_1_{};
    ChannelFilter channel_{};

    // Discriminador FM + RSSI
    float    prev_i_{1.0f}, prev_q_{0.0f};
    float    power_avg_{0.0f};
    float    dc_avg_{0.0f};
    uint32_t dc_count_{0U};
    uint8_t  rssi_{0U};
    uint8_t  close_at_{0U};
    bool     carrier_{false};

    // Áudio (24 kHz -> 48 kHz)
    VoiceFilter voice_{};
    float       power_fast_{0.0f};
    float       gate_{0.0f};  // 0 = mudo, 1 = aberto
    float       last_voice_{0.0f};

    // Subtom (1,5 kHz): passa-baixas de 4a ordem em 300 Hz antes da decimação
    Biquad     sub_lpf1_{0.000002151f, 0.000004301f, 0.000002151f, -1.859076266f, 0.864824899f};
    Biquad     sub_lpf2_{1.0f, 2.0f, 1.0f, -1.935714837f, 0.941700452f};
    uint32_t   sub_dec_{0U};
    DcsDecoder dcs_{};
    uint32_t   last_sub_{0U};  // Último subtom avisado nesta transmissão

    // Estado CTCSS
    uint32_t ctcss_idx_{0U};
    float    ctcss_energy_{0.0f};
    float    ctcss_coeff_[kNumCtcss]{};
    float    ctcss_s1_[kNumCtcss]{};
    float    ctcss_s2_[kNumCtcss]{};
    uint16_t ctcss_cand_{0U};
    uint8_t  ctcss_hits_{0U};
    uint8_t  ctcss_gap_{0U};
    uint16_t ctcss_locked_{0U};

    // Estado DTMF (8 kHz): o passa-altas tira o subtom antes da detecção
    struct DtmfWindow {
        uint32_t idx{0U};
        float    energy{0.0f};
        float    s1[8]{};
        float    s2[8]{};
    };
    Biquad     dtmf_hpf_{0.920066158f, -1.840132317f, 0.920066158f, -1.833732659f, 0.846531975f};
    Biquad     dtmf_lpf_{0.058236712f, 0.116473425f, 0.058236712f, -1.210973499f, 0.443920348f};
    uint32_t   dtmf_dec_{0U};
    float      dtmf_coeff_[8]{};  // 4 linhas e 4 colunas
    DtmfWindow dtmf_win_[2]{};    // Defasadas em meia janela
    char       dtmf_cand_{0};
    uint8_t    dtmf_hits_{0U};
    uint8_t    dtmf_gap_{0U};
    char       dtmf_latched_{0};

    void init_goertzel_coeffs() {
        for (uint32_t i = 0; i < kNumCtcss; ++i) {
            const float freq = static_cast<float>(kCtcssTenths[i]) * 0.1f;
            ctcss_coeff_[i]  = 2.0f * fast_cosf(kTwoPi * freq / kCtcssFs);
        }
        for (uint32_t i = 0; i < 4U; ++i) {
            dtmf_coeff_[i]      = 2.0f * fast_cosf(kTwoPi * kDtmfRows[i] / kDtmfFs);
            dtmf_coeff_[i + 4U] = 2.0f * fast_cosf(kTwoPi * kDtmfCols[i] / kDtmfFs);
        }
    }

    bool push_event(SubtoneRxIPC& ipc, uint8_t type, uint16_t value, uint16_t dcs_alt, char dtmf) {
        const uint32_t wr = ipc.write_idx;
        const uint32_t rd = ipc.read_idx;
        if ((wr - rd) >= SubtoneRxIPC::kRingSize) {
            return false;
        }
        SubtoneRxIPC::Event& slot = ipc.ring[wr & (SubtoneRxIPC::kRingSize - 1U)];
        slot.type      = type;
        slot.rssi      = rssi_;
        slot.value     = value;
        slot.dcs_alt   = dcs_alt;
        slot.dtmf_char = dtmf;
        __DMB();
        ipc.write_idx = wr + 1U;
        return true;
    }

    // Avisa cada subtom uma vez por transmissão, mesmo que a leitura falhe e volte
    bool push_sub(SubtoneRxIPC& ipc, uint8_t type, uint16_t value, uint16_t dcs_alt) {
        const uint32_t key = (static_cast<uint32_t>(type) << 16) | value;
        if (key == last_sub_) {
            return false;
        }
        last_sub_ = key;
        return push_event(ipc, type, value, dcs_alt, 0);
    }

    void reset_ctcss_window() {
        for (uint32_t i = 0; i < kNumCtcss; ++i) {
            ctcss_s1_[i] = 0.0f;
            ctcss_s2_[i] = 0.0f;
        }
        ctcss_idx_    = 0U;
        ctcss_energy_ = 0.0f;
    }

    void reset_detectors() {
        dc_count_ = 0U;
        dc_avg_   = 0.0f;
        voice_.reset();

        sub_lpf1_.reset();
        sub_lpf2_.reset();
        sub_dec_  = 0U;
        last_sub_ = 0U;
        dcs_.reset();

        reset_ctcss_window();
        ctcss_cand_   = 0U;
        ctcss_hits_   = 0U;
        ctcss_gap_    = 0U;
        ctcss_locked_ = 0U;

        dtmf_hpf_.reset();
        dtmf_lpf_.reset();
        dtmf_dec_        = 0U;
        dtmf_win_[0]     = DtmfWindow{};
        dtmf_win_[1]     = DtmfWindow{};
        dtmf_win_[1].idx = kDtmfN / 2U;
        dtmf_cand_       = 0;
        dtmf_hits_       = 0U;
        dtmf_gap_        = 0U;
        dtmf_latched_    = 0;
    }

    // RSSI de 0 a 100: 2 pontos por dB, 100 = conversor no máximo
    static uint8_t rssi_pct(float power) {
        if (power < 1e-7f) return 0U;
        const float pct = 100.0f + 6.0206f * fast_log2f(power);
        if (pct <= 0.0f) return 0U;
        if (pct >= 100.0f) return 100U;
        return static_cast<uint8_t>(pct + 0.5f);
    }

    void update_squelch(SubtoneRxIPC& ipc, float power) {
        power_avg_ += 0.08f * (power - power_avg_);
        rssi_ = rssi_pct(power_avg_);

        const uint8_t open_at = ipc.squelch_threshold;
        close_at_ = (open_at > kSqMargin) ? static_cast<uint8_t>(open_at - kSqMargin) : 0U;
        const bool active = rssi_ >= (carrier_ ? close_at_ : open_at);

        if (active != carrier_) {
            carrier_ = active;
            reset_detectors();
            ipc.active_ctcss_tenths = 0U;
            ipc.active_dcs          = 0U;
            ipc.active_dcs_alt      = 0U;
        }
        ipc.rssi           = rssi_;
        ipc.carrier_active = active ? 1U : 0U;
    }

    // Manda o bloco para o alto-falante, dobrando a taxa por interpolação linear.
    // O som é cortado assim que a potência despenca, sem esperar a média lenta do
    // squelch: é o que evita o estouro de chiado no fim da transmissão.
    void play(const float* voice, size_t n, float power) {
        power_fast_ += 0.5f * (power - power_fast_);
        const bool  dropped = (power < 0.1f * power_avg_) || (rssi_pct(power_fast_) + kSqMargin < close_at_);
        const bool  open    = carrier_ && !dropped && (dc_count_ >= kVoiceWait);
        const float target  = open ? 1.0f : 0.0f;
        const float speed   = open ? 0.05f : 0.2f;

        const auto out  = audio::dma::tx_empty_buffer();
        const bool fits = (out.p != nullptr) && (out.count == 2U * n);
        for (size_t k = 0; k < n; ++k) {
            gate_ += speed * (target - gate_);
            const float now = voice[k] * gate_;
            if (fits) {
                out.p[2U * k]      = to_frame(0.5f * (last_voice_ + now));
                out.p[2U * k + 1U] = to_frame(now);
            }
            last_voice_ = now;
        }
    }

    static audio::sample_t to_frame(float x) {
        const int16_t v = static_cast<int16_t>(__SSAT(static_cast<int32_t>(x), 16));
        audio::sample_t frame;
        frame.left  = v;
        frame.right = v;
        return frame;
    }

    bool process_24k_iq(SubtoneRxIPC& ipc, float i_in, float q_in, float& voice) {
        const float num = prev_i_ * q_in - prev_q_ * i_in;
        const float den = prev_i_ * i_in + prev_q_ * q_in;
        prev_i_ = i_in;
        prev_q_ = q_in;
        voice   = 0.0f;
        if (!carrier_) {
            return false;
        }

        // Tira o erro de frequência: média rápida no começo, bem lenta depois
        const float raw_audio = fast_atan2f(num, den);
        if (dc_count_ < kDcSettle) {
            ++dc_count_;
            dc_avg_ += (raw_audio - dc_avg_) / static_cast<float>(dc_count_);
        } else {
            dc_avg_ += (1.0f / static_cast<float>(kDcSettle)) * (raw_audio - dc_avg_);
        }
        const float audio = raw_audio - dc_avg_;
        voice = voice_.run(audio);

        bool pushed = false;

        const float sub = sub_lpf2_.run(sub_lpf1_.run(audio));
        if (++sub_dec_ >= 16U) {
            sub_dec_ = 0U;
            if (feed_dcs_sample(ipc, sub)) pushed = true;
            if (feed_ctcss_sample(ipc, sub)) pushed = true;
        }

        const float tone = dtmf_lpf_.run(dtmf_hpf_.run(audio));
        if (++dtmf_dec_ >= 3U) {
            dtmf_dec_ = 0U;
            if (feed_dtmf_sample(ipc, tone)) pushed = true;
        }

        return pushed;
    }

    bool feed_dcs_sample(SubtoneRxIPC& ipc, float x) {
        const bool was_locked = dcs_.locked();
        const bool fresh      = dcs_.feed(x);

        if (fresh) {
            const uint16_t code = dcs_.code();
            const uint16_t alt  = dcs_.alt_code();
            ipc.active_dcs_alt  = alt;
            ipc.active_dcs      = code;

            // Um canal usa CTCSS ou DCS, nunca os dois
            ctcss_cand_             = 0U;
            ctcss_hits_             = 0U;
            ctcss_locked_           = 0U;
            ipc.active_ctcss_tenths = 0U;
            return push_sub(ipc, SubtoneRxIPC::kEventDcs, code, alt);
        }
        if (was_locked && !dcs_.locked()) {
            ipc.active_dcs     = 0U;
            ipc.active_dcs_alt = 0U;
            reset_ctcss_window();
        }
        return false;
    }

    bool feed_ctcss_sample(SubtoneRxIPC& ipc, float x) {
        if (dcs_.locked()) {
            return false;
        }
        ctcss_energy_ += x * x;

        for (uint32_t i = 0; i < kNumCtcss; ++i) {
            const float s0 = x + ctcss_coeff_[i] * ctcss_s1_[i] - ctcss_s2_[i];
            ctcss_s2_[i]   = ctcss_s1_[i];
            ctcss_s1_[i]   = s0;
        }

        if (++ctcss_idx_ < kCtcssN) {
            return false;
        }

        float best_p = 0.0f;
        float sec_p  = 0.0f;
        uint32_t best_i = 0U;

        for (uint32_t i = 0; i < kNumCtcss; ++i) {
            const float s1 = ctcss_s1_[i];
            const float s2 = ctcss_s2_[i];
            const float p  = s1 * s1 + s2 * s2 - ctcss_coeff_[i] * s1 * s2;

            if (p > best_p) {
                sec_p  = best_p;
                best_p = p;
                best_i = i;
            } else if (p > sec_p) {
                sec_p = p;
            }
        }

        const float ref_p = (kCtcssN * 0.5f) * ctcss_energy_;
        const bool  valid = (ctcss_energy_ > 1e-4f) &&
                            (best_p > ref_p * 0.14f) &&
                            (best_p > sec_p * 2.4f);

        reset_ctcss_window();
        ipc.total_blocks = ipc.total_blocks + 1U;

        if (valid) {
            ctcss_gap_ = 0U;
            const uint16_t tone = kCtcssTenths[best_i];
            if (tone == ctcss_cand_) {
                if (ctcss_hits_ < 2U) ++ctcss_hits_;
            } else {
                ctcss_cand_ = tone;
                ctcss_hits_ = 1U;
            }

            if (ctcss_hits_ >= 2U && tone != ctcss_locked_) {
                ctcss_locked_           = tone;
                ipc.active_ctcss_tenths = tone;
                return push_sub(ipc, SubtoneRxIPC::kEventCtcss, tone, 0U);
            }
        } else {
            ctcss_cand_ = 0U;
            ctcss_hits_ = 0U;
            if (ctcss_locked_ != 0U && ++ctcss_gap_ >= kCtcssGap) {
                ctcss_gap_              = 0U;
                ctcss_locked_           = 0U;
                ipc.active_ctcss_tenths = 0U;
            }
        }
        return false;
    }

    bool feed_dtmf_sample(SubtoneRxIPC& ipc, float x) {
        bool ready  = false;
        char symbol = 0;
        for (auto& w : dtmf_win_) {
            w.energy += x * x;
            for (uint32_t i = 0; i < 8U; ++i) {
                const float s0 = x + dtmf_coeff_[i] * w.s1[i] - w.s2[i];
                w.s2[i] = w.s1[i];
                w.s1[i] = s0;
            }
            if (++w.idx >= kDtmfN) {
                symbol = dtmf_symbol(w);
                ready  = true;
                w      = DtmfWindow{};
            }
        }
        if (!ready) {
            return false;
        }

        if (symbol == 0) {
            dtmf_cand_ = 0;
            dtmf_hits_ = 0U;
            if (dtmf_latched_ != 0 && ++dtmf_gap_ >= kDtmfGap) {
                dtmf_latched_ = 0;
            }
            return false;
        }

        dtmf_gap_ = 0U;
        if (symbol != dtmf_cand_) {
            dtmf_cand_ = symbol;
            dtmf_hits_ = 0U;
        }
        if (dtmf_hits_ < kDtmfHits) ++dtmf_hits_;
        if (dtmf_hits_ < kDtmfHits || symbol == dtmf_latched_) {
            return false;
        }
        dtmf_latched_ = symbol;
        return push_event(ipc, SubtoneRxIPC::kEventDtmf, 0U, 0U, symbol);
    }

    // Devolve o dígito da janela, ou 0 se não for DTMF. Os dois tons precisam ter mais
    // da metade da energia: é o que impede a voz de virar dígito.
    char dtmf_symbol(const DtmfWindow& w) const {
        float    best[2]   = {0.0f, 0.0f};
        float    second[2] = {0.0f, 0.0f};
        uint32_t index[2]  = {0U, 0U};
        for (uint32_t i = 0; i < 8U; ++i) {
            const uint32_t g = i >> 2;  // 0 = linhas, 1 = colunas
            const float    p = w.s1[i] * w.s1[i] + w.s2[i] * w.s2[i] - dtmf_coeff_[i] * w.s1[i] * w.s2[i];
            if (p > best[g]) {
                second[g] = best[g];
                best[g]   = p;
                index[g]  = i & 3U;
            } else if (p > second[g]) {
                second[g] = p;
            }
        }

        const float ref_p    = (kDtmfN * 0.5f) * w.energy;
        const bool  twist_ok = (best[0] < best[1] * 6.0f) && (best[1] < best[0] * 16.0f);
        const bool  dom_ok   = (best[0] > second[0] * 4.0f) && (best[1] > second[1] * 4.0f);
        const bool  valid    = (w.energy > 1.5e-4f) && ((best[0] + best[1]) > ref_p * 0.55f) && twist_ok && dom_ok;
        return valid ? kDtmfMap[index[0]][index[1]] : 0;
    }
};

}  // namespace

int main() {
    audio::dma::init_audio_out();

    static SubtoneProcessor processor;
    standalone_bb::run(processor, baseband::Direction::Receive, SubtoneRxIPC::kBasebandSampleRate, true);

    audio::dma::disable();
    return 0;
}
