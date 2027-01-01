/*
## v1.1.0 (Claude Opus 5.6 - Max) - 01/01/2027
- **Corrigido:** leitura de Color Code (DMR), NAC (P25), NXDN e M17; canal vizinho aparecendo no canal sintonizado; "BASEBAND ERR" no app compilado pelo GitHub.
- **Adicionado:** Color Code durante a voz do DMR; correção automática de frequência.
- **Alterado:** filtros mais seletivos e com menos carga no processador.
*/
// SPDX-License-Identifier: GPL-2.0-or-later
// Baseband Cortex-M4 independente: procura os sincronismos 4FSK de 4800 símbolos/s
// (DMR, P25 fase 1, YSF, NXDN 9600 e M17) em um canal de 12,5 kHz.

#include "digital_scan_ipc.hpp"
#include "standalone_baseband.hpp"

#include "dsp_decimate.hpp"
#include "dsp_fir_taps.hpp"
#include "hal.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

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

// Partes que rodam poucas vezes por segundo: compiladas para ocupar pouco espaço
#define COLD __attribute__((noinline, cold))

namespace {

constexpr float kPi = 3.14159265f;

// Depois do filtro de canal o sinal corre a 24 kHz: 5 amostras por símbolo
constexpr int32_t kSps         = 5;
constexpr float   kUnitsPerRad = 4096.0f;
constexpr float   kUnitsPerHz  = kUnitsPerRad * 2.0f * kPi / 24000.0f;

/* Sincronismos *********************************************************/

// Dibits, iguais nos cinco modos: 01 = +3, 00 = +1, 10 = -1, 11 = -3
constexpr int32_t dibit_level(uint32_t dibit) {
    return ((dibit & 1U) ? 3 : 1) * ((dibit & 2U) ? -1 : 1);
}

uint32_t level_dibit(float level) {
    if (level >= 2.0f) return 1U;
    if (level >= 0.0f) return 0U;
    return (level >= -2.0f) ? 2U : 3U;
}

// Cada família tem o seu candidato em análise
enum Family : uint8_t { kFamDmr, kFamP25, kFamLsf, kFamYsf, kFamNxdn, kFamM17, kNumFamilies };

struct Sync {
    uint64_t bits;
    uint8_t  len;        // Símbolos
    uint8_t  family;
    uint8_t  after;      // Símbolos que ainda precisam chegar para ler o resto
    float    min_rho2;   // Semelhança mínima (quadrado da correlação normalizada)
    float    deviation;  // Desvio do nível 3, em Hz
    float    min_dev;    // Menor desvio aceito: separa do D-STAR, que usa 1200 Hz

    // Símbolo i, com 0 = primeiro transmitido
    constexpr int32_t level(size_t i) const {
        return dibit_level(static_cast<uint32_t>(bits >> (2U * (len - 1U - i))) & 3U);
    }
    constexpr int32_t sum() const {
        int32_t acc = 0;
        for (size_t i = 0; i < len; ++i) acc += level(i);
        return acc;
    }
    constexpr float mean() const {
        return static_cast<float>(sum()) / static_cast<float>(len);
    }
    // Energia sem a média
    constexpr float power() const {
        int32_t acc = 0;
        for (size_t i = 0; i < len; ++i) acc += level(i) * level(i);
        return static_cast<float>(acc) - mean() * static_cast<float>(sum());
    }
};

// No DMR o sincronismo de voz é o de dados com o sinal trocado, e no M17 o de STREAM é
// o de LSF com o sinal trocado. Por isso basta um de cada: o sinal da correlação separa.
enum SyncId : uint8_t {
    kDmrBs, kDmrMs, kDmrTs1, kDmrTs2, kP25, kM17Start,  // 24 símbolos, só níveis ±3
    kYsf, kNxdn, kM17Lsf, kM17Packet,
};
constexpr size_t kNumLong = 6U;  // Os primeiros, comparados juntos
constexpr size_t kLongLen = 24U;

constexpr Sync kSyncs[] = {
    {0xDFF57D75DF5DULL, 24U, kFamDmr,  5U,  0.77f, 1944.0f, 1300.0f},  // Repetidora, dados
    {0xD5D7F77FD757ULL, 24U, kFamDmr,  5U,  0.77f, 1944.0f, 1300.0f},  // Rádio, dados
    {0xF7FDD5DDFD55ULL, 24U, kFamDmr,  5U,  0.77f, 1944.0f, 1300.0f},  // Direto TS1, dados
    {0xD7557F5FF7F5ULL, 24U, kFamDmr,  5U,  0.77f, 1944.0f, 1300.0f},  // Direto TS2, dados
    {0x5575F5FF77FFULL, 24U, kFamP25,  33U, 0.74f, 1800.0f, 1300.0f},
    {0x7777777755F7ULL, 24U, kFamLsf,  0U,  0.88f, 2400.0f, 1400.0f},  // Fim do preâmbulo + LSF
    {0x00D471C9634DULL, 20U, kFamYsf,  0U,  0.74f, 2700.0f, 1300.0f},
    {0x0000000CDF59ULL, 10U, kFamNxdn, 8U,  0.81f, 2400.0f, 1400.0f},
    {0x0000000055F7ULL, 8U,  kFamM17,  0U,  0.87f, 2400.0f, 1400.0f},
    {0x0000000075FFULL, 8U,  kFamM17,  0U,  0.87f, 2400.0f, 1400.0f},
};
constexpr size_t kNumSyncs = sizeof(kSyncs) / sizeof(kSyncs[0]);

// Os mesmos sincronismos abertos símbolo a símbolo, calculados na compilação
struct ShapeTable {
    struct Shape {
        int8_t level[kLongLen]{};
        float  sum{0.0f};
        float  mean{0.0f};
        float  power{0.0f};
    };
    Shape of[kNumSyncs]{};

    constexpr ShapeTable() {
        for (size_t s = 0; s < kNumSyncs; ++s) {
            for (size_t i = 0; i < kSyncs[s].len; ++i) {
                of[s].level[i] = static_cast<int8_t>(kSyncs[s].level(i));
            }
            of[s].sum   = static_cast<float>(kSyncs[s].sum());
            of[s].mean  = kSyncs[s].mean();
            of[s].power = kSyncs[s].power();
        }
    }
};
constexpr ShapeTable kShapes{};

/* Códigos de correção **************************************************/

uint32_t count_bits(uint32_t v) {
    v = v - ((v >> 1) & 0x55555555U);
    v = (v & 0x33333333U) + ((v >> 2) & 0x33333333U);
    return (((v + (v >> 4)) & 0x0F0F0F0FU) * 0x01010101U) >> 24;
}

uint32_t count_bits64(uint64_t v) {
    return count_bits(static_cast<uint32_t>(v)) + count_bits(static_cast<uint32_t>(v >> 32));
}

// DMR, Slot Type: Golay (20,8). Devolve a palavra inteira para 8 bits de dados.
constexpr uint32_t golay20(uint32_t data) {
    uint32_t rem = data << 11;
    for (int32_t i = 18; i >= 11; --i) {
        if ((rem >> i) & 1U) rem ^= 0xC75U << (i - 11);
    }
    const uint32_t word = (data << 11) | rem;
    uint32_t parity = 0U;
    for (uint32_t w = word; w != 0U; w >>= 1) parity ^= w & 1U;
    return (word << 1) | parity;
}

struct GolayTable {
    uint32_t word[256]{};
    constexpr GolayTable() {
        for (uint32_t i = 0; i < 256U; ++i) word[i] = golay20(i);
    }
};
constexpr GolayTable kGolay{};  // Calculada na compilação, fica na flash

// DMR, EMB: QR (16,7). Linhas do gerador, do último bit de dados para o primeiro.
constexpr uint16_t kEmbRows[7] = {0x0273, 0x04E5, 0x09C9, 0x11E2, 0x21B7, 0x411E, 0x804F};

bool emb_valid(uint32_t word) {
    uint32_t check = 0U;
    for (uint32_t i = 0; i < 7U; ++i) {
        if ((word >> (9U + i)) & 1U) check ^= kEmbRows[i];
    }
    return check == word;
}

// P25, NID: BCH (63,16), que corrige até 11 bits. Linhas do gerador, do último bit de
// dados (o bit 47 da palavra) para o primeiro (o bit 62).
struct BchTable {
    uint64_t row[16]{};
    constexpr BchTable() {
        constexpr uint64_t kPoly = 0xCD930BDD3B2BULL;
        uint64_t w = kPoly;
        for (uint32_t i = 0; i < 16U; ++i) {
            row[i] = w;
            w <<= 1;
            if ((w >> 47) & 1U) w ^= kPoly;
        }
    }
};
constexpr BchTable kBch{};

// Devolve os 16 bits de dados, ou -1 se a palavra estiver errada demais
COLD int32_t decode_nid(uint64_t word) {
    constexpr uint32_t kMaxErrors = 11U;
    const uint32_t data = static_cast<uint32_t>(word >> 47) & 0xFFFFU;

    uint64_t errors = word;
    for (uint32_t i = 0; i < 16U; ++i) {
        if ((data >> i) & 1U) errors ^= kBch.row[i];
    }
    if (count_bits64(errors) <= kMaxErrors) return static_cast<int32_t>(data);

    // Até dois dos erros podem estar nos próprios dados
    for (uint32_t i = 0; i < 16U; ++i) {
        const uint64_t one = errors ^ kBch.row[i];
        if (count_bits64(one) <= kMaxErrors) return static_cast<int32_t>(data ^ (1U << i));
        for (uint32_t j = i + 1U; j < 16U; ++j) {
            if (count_bits64(one ^ kBch.row[j]) <= kMaxErrors) {
                return static_cast<int32_t>(data ^ (1U << i) ^ (1U << j));
            }
        }
    }
    return -1;
}

/* Filtros **************************************************************/

float fast_atan2f(float y, float x) {
    const float ay   = (y < 0.0f) ? -y : y;
    const float ax   = (x < 0.0f) ? -x : x;
    const float eps  = 1e-10f;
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

float absf(float x) {
    return (x < 0.0f) ? -x : x;
}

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

/* Filtro de símbolo (raiz de cosseno levantado, 0,3), com ganho 1. Serve para os cinco
 * modos: o que falta para o P25 e o NXDN é corrigido na leitura de cada símbolo. */
class SymbolFilter {
   public:
    float run(float x) {
        hist_[head_] = hist_[head_ + kTaps] = x;
        if (++head_ == kTaps) head_ = 0U;

        const float* const a = &hist_[head_];
        float acc = kCenter * a[kHalf];
        for (size_t k = 0; k < kHalf; ++k) {
            acc += kTapsHalf[k] * (a[k] + a[kTaps - 1U - k]);
        }
        return acc;
    }

   private:
    static constexpr size_t kTaps   = 31U;
    static constexpr size_t kHalf   = kTaps / 2U;
    static constexpr float  kCenter = 0.21483911f;
    static constexpr float  kTapsHalf[kHalf] = {
        -0.00657555f, -0.00286349f,  0.00468792f,  0.01271588f,  0.01627071f,
         0.01123802f, -0.00298507f, -0.02193290f, -0.03669505f, -0.03687233f,
        -0.01489250f,  0.03008774f,  0.09051375f,  0.15201047f,  0.19787285f,
    };

    float  hist_[kTaps * 2U]{};
    size_t head_{0U};
};

/* Detector *************************************************************/

class Multi4FskProcessor : public standalone_bb::Processor {
   public:
    Multi4FskProcessor() {
        decim_0_.configure(taps_12k5_decim_0.taps);
        decim_1_.configure(taps_12k5_decim_1.taps);
        reset_channel();
    }

    // Roda sempre na mesma tarefa, que também lê o squelch e a sintonia: assim a troca
    // de canal nunca apaga o estado no meio de uma conta.
    void execute(const buffer_c8_t& buffer) override {
        auto* ipc = standalone_bb::ipc<DigitalScanIPC>();
        if (!ipc) {
            return;
        }
        const uint32_t seq = ipc->tune_seq;
        if (seq != tune_seq_) {
            tune_seq_ = seq;
            reset_channel();
        }
        const float wanted = static_cast<float>(ipc->max_offset) * 100.0f;
        afc_limit_hz_ = (wanted > 0.0f && wanted < kAfcLimitHz) ? wanted : kAfcLimitHz;

        // 3,072 Msps (+fs/4 -> DC) -> 384 kHz -> 48 kHz com os filtros do kit
        const auto iq_384k = decim_0_.execute(buffer, work_buffer_);
        const auto iq_48k  = decim_1_.execute(iq_384k, work_buffer_);

        const size_t n = (iq_48k.count / 2U < kBlock) ? (iq_48k.count / 2U) : kBlock;
        if (n == 0U) {
            return;
        }
        recenter(iq_48k.p, n * 2U);

        // 48 kHz -> 24 kHz com o filtro de canal: 16 amostras por bloco
        float i_24k[kBlock];
        float q_24k[kBlock];
        float power = 0.0f;
        for (size_t k = 0; k < n; ++k) {
            channel_.execute(&iq_48k.p[k * 2U], i_24k[k], q_24k[k]);
            power += i_24k[k] * i_24k[k] + q_24k[k] * q_24k[k];
        }
        update_squelch(*ipc, power / static_cast<float>(n));

        bool  pushed  = false;
        float sum_num = 0.0f;
        float sum_den = 0.0f;
        for (size_t k = 0; k < n; ++k) {
            const float num = prev_i_ * q_24k[k] - prev_q_ * i_24k[k];
            const float den = prev_i_ * i_24k[k] + prev_q_ * q_24k[k];
            prev_i_ = i_24k[k];
            prev_q_ = q_24k[k];
            sum_num += num;
            sum_den += den;

            track_envelope(i_24k[k] * i_24k[k] + q_24k[k] * q_24k[k]);
            push_sample(symbol_.run(fast_atan2f(num, den) * kUnitsPerRad));
            if (carrier_) {
                search();
            }
            if (decide(*ipc)) {
                pushed = true;
            }
        }
        track_frequency(sum_num, sum_den);
        ipc->fsk4_activity = activity_pct();

        ++blocks_;
        if (pushed || (blocks_ & 127U) == 0U) {
            standalone_bb::signal_host();
        }
    }

   private:
    static constexpr size_t  kBlock     = 16U;
    static constexpr uint8_t kSqMargin  = 3U;     // Folga para o squelch fechar
    static constexpr float   kMaxSample = 13377.0f;  // 24 x kMaxSample² ainda cabe em 32 bits
    static constexpr float   kMaxOffset = 3200.0f * kUnitsPerHz;
    static constexpr float   kMinEnergy = 120.0f * 120.0f;  // Abaixo disso não há modulação

    // Histórico do sinal demodulado. A parte guardada alcança o burst DMR anterior do
    // mesmo slot (288 símbolos antes do sincronismo).
    static constexpr size_t kHistSize = 2048U;
    static constexpr size_t kHistKeep = 1600U;

    // Correção de frequência: a estação pode estar até meio passo de 12,5 kHz fora do
    // canal sintonizado. Mais longe que isso, é do canal vizinho.
    static constexpr float    kAfcLimitHz  = 6900.0f;
    static constexpr float    kAfcMarginHz = 300.0f;
    static constexpr uint32_t kAfcFast     = 4U;    // Primeiras medidas: 5 ms cada
    static constexpr uint32_t kAfcForget   = 150U;  // Blocos sem sinal (100 ms) para recomeçar
    static constexpr uint32_t kFilterDelay = 35U;   // Amostras até a correção chegar ao histórico

    static constexpr float    kLevelSpeed = 1.0f / 240.0f;
    static constexpr uint8_t  kM17Sure    = 6U;

    static constexpr uint32_t kSecond     = 24000U;  // Amostras
    static constexpr uint32_t kDmrBurst   = 144U * kSps;
    static constexpr uint32_t kYsfFrame   = 480U * kSps;
    static constexpr uint32_t kFrame192   = 192U * kSps;  // NXDN e M17

    static constexpr uint8_t  kUnknownDetail = 0xFFU;
    static constexpr uint16_t kUnknownCode   = DigitalScanIPC::kUnknownCode;

    struct Window {
        int32_t  sum[kSps]{};
        uint32_t energy[kSps]{};
    };

    struct Candidate {
        uint32_t pos{0U};
        float    rho2{0.0f};
        float    shift_hz{0.0f};  // Correção de frequência que valia nesse ponto
        uint8_t  sync{0U};
        bool     active{false};
    };

    // Sincronismo medido com precisão: posição, desvio por nível e erro de frequência
    struct Fix {
        int32_t at;      // Último símbolo do sincronismo, no histórico
        float   frac;    // Ajuste fino, em amostras
        float   gain;    // Negativo = sinal trocado
        float   offset;
        float   rho2;
    };

    enum M17Kind : uint8_t { kLsfPlus, kLsfMinus, kPacketPlus, kPacketMinus, kStartPlus, kStartMinus };

    struct M17Hit {
        uint32_t pos{0U};
        uint8_t  kind{0U};
        uint8_t  run{0U};  // Quadros que combinam em seguida, 0 = vazio
        float    gain{0.0f};
        float    distance_hz{0.0f};
    };

    // Decimação e filtros
    std::array<complex16_t, 256> work_{};
    const buffer_c16_t work_buffer_{work_.data(), work_.size()};
    dsp::decimate::FIRC8xR16x24FS4Decim8 decim_0_{};
    dsp::decimate::FIRC16xR16x32Decim8   decim_1_{};
    ChannelFilter channel_{};
    SymbolFilter  symbol_{};
    float         prev_i_{1.0f};
    float         prev_q_{0.0f};

    // Correção de frequência
    float    afc_limit_hz_{kAfcLimitHz};
    float    shift_hz_{0.0f};
    float    old_shift_hz_{0.0f};
    uint32_t shift_age_{0U};
    float    osc_i_{1.0f}, osc_q_{0.0f};    // Oscilador a 48 kHz
    float    step_i_{1.0f}, step_q_{0.0f};
    float    afc_num_{0.0f}, afc_den_{0.0f};
    uint32_t afc_blocks_{0U};
    uint32_t afc_count_{0U};
    uint32_t afc_misses_{0U};
    uint32_t afc_rest_{0U};
    uint32_t silent_blocks_{0U};

    // Nível e squelch
    uint32_t blocks_{0U};
    uint32_t tune_seq_{0U};
    float    power_avg_{0.0f};
    uint8_t  rssi_{0U};
    bool     carrier_{false};
    float    level_mean_{0.0f};
    float    level_square_{0.0f};
    float    center_{0.0f};    // Médias para o indicador MOD
    float    envelope_{0.0f};

    // Busca
    int16_t   hist_[kHistSize]{};
    uint32_t  len_{0U};
    uint32_t  base_{0U};   // Número da amostra que está em hist_[0]
    size_t    phase_{0U};  // Posição dentro do símbolo, 0..4
    Window    win_long_{}, win_ysf_{}, win_nxdn_{}, win_m17_{};
    Candidate cand_[kNumFamilies]{};

    // DMR
    int32_t  polarity_votes_{0};  // Fica entre um canal e outro: é do receptor, não do sinal
    bool     inverted_{false};
    uint32_t dmr_last_{0U};
    bool     dmr_seen_{false};
    uint8_t  cc_{0U};
    uint32_t cc_pos_{0U};
    bool     cc_known_{false};
    bool     cc_from_slot_{false};

    // Repetição de quadros
    uint32_t ysf_last_{0U};
    bool     ysf_seen_{false};
    uint32_t nxdn_last_{0U};
    uint8_t  nxdn_run_{0U};
    M17Hit   m17_[16]{};
    uint8_t  m17_head_{0U};

    // Último modo confirmado, para um modo mais fraco não aparecer por engano no meio
    uint8_t  owner_{DigitalScanIPC::PROTO_NONE};
    uint32_t owner_pos_{0U};

    /* Sintonia, nível e squelch */

    COLD void reset_channel() {
        prev_i_    = 1.0f;
        prev_q_    = 0.0f;
        restart_afc();
        power_avg_ = 0.0f;
        rssi_      = 0U;
        carrier_   = false;
        center_    = 0.0f;
        envelope_  = 0.0f;

        for (auto& v : hist_) v = 0;
        len_   = kHistKeep;
        base_  = 0U;
        phase_ = 0U;
        win_long_ = win_ysf_ = win_nxdn_ = win_m17_ = Window{};
        for (auto& c : cand_) c = Candidate{};

        dmr_seen_ = cc_known_ = cc_from_slot_ = ysf_seen_ = false;
        nxdn_run_ = 0U;
        for (auto& h : m17_) h = M17Hit{};
        m17_head_ = 0U;
        owner_    = DigitalScanIPC::PROTO_NONE;
    }

    // RSSI de 0 a 100: 2 pontos por dB, 100 = conversor no máximo
    static uint8_t rssi_pct(float power) {
        if (power < 1e-7f) return 0U;
        const float pct = 100.0f + 6.0206f * fast_log2f(power);
        if (pct <= 0.0f) return 0U;
        if (pct >= 100.0f) return 100U;
        return static_cast<uint8_t>(pct + 0.5f);
    }

    void update_squelch(DigitalScanIPC& ipc, float power) {
        power_avg_ += 0.12f * (power - power_avg_);  // 5 ms, para acompanhar os slots do DMR
        rssi_ = rssi_pct(power_avg_);

        const uint8_t open_at  = ipc.squelch_threshold;
        const uint8_t close_at = (open_at > kSqMargin) ? static_cast<uint8_t>(open_at - kSqMargin) : 0U;
        carrier_ = rssi_ >= (carrier_ ? close_at : open_at);

        ipc.rssi           = rssi_;
        ipc.carrier_active = carrier_ ? 1U : 0U;
    }

    uint8_t activity_pct() const {
        if (!carrier_) return 0U;
        const float pct = envelope_ * (160.0f / kUnitsPerRad);
        return (pct >= 100.0f) ? 100U : static_cast<uint8_t>(pct);
    }

    /* Correção de frequência: centraliza a estação no filtro de canal */

    void restart_afc() {
        set_shift(0.0f);
        afc_num_    = 0.0f;
        afc_den_    = 0.0f;
        afc_blocks_ = 0U;
        afc_count_  = 0U;
        afc_misses_ = 0U;
        afc_rest_   = 0U;
    }

    COLD void set_shift(float hz) {
        old_shift_hz_ = shift_hz_;
        shift_hz_     = hz;
        shift_age_    = 0U;
        const float a  = hz * (2.0f * kPi / 48000.0f);  // No máximo 0,9 rad
        const float a2 = a * a;
        step_i_ = 1.0f + a2 * (-0.5f + a2 * (0.041666667f - a2 * 0.0013888889f));
        step_q_ = a * (1.0f + a2 * (-0.16666667f + a2 * (0.0083333333f - a2 * 0.0001984127f)));
    }

    static int16_t to_s16(float x) {
        return static_cast<int16_t>(__SSAT(static_cast<int32_t>(x), 16));
    }

    void recenter(complex16_t* p, size_t n) {
        if (shift_hz_ == 0.0f) {
            return;
        }
        for (size_t k = 0; k < n; ++k) {
            const float i = static_cast<float>(p[k].real());
            const float q = static_cast<float>(p[k].imag());
            p[k] = complex16_t(to_s16(i * osc_i_ + q * osc_q_), to_s16(q * osc_i_ - i * osc_q_));

            const float next_i = osc_i_ * step_i_ - osc_q_ * step_q_;
            osc_q_ = osc_i_ * step_q_ + osc_q_ * step_i_;
            osc_i_ = next_i;
        }
        const float fix = 1.5f - 0.5f * (osc_i_ * osc_i_ + osc_q_ * osc_q_);  // Mantém amplitude 1
        osc_i_ *= fix;
        osc_q_ *= fix;
    }

    // num e den são as somas do discriminador no bloco: o ângulo delas é o desvio médio,
    // com mais peso para onde há mais sinal. A cada medida o filtro anda na direção da
    // estação, e em duas ou três ela está no centro.
    void track_frequency(float num, float den) {
        if (!carrier_) {
            if (silent_blocks_ < kAfcForget && ++silent_blocks_ == kAfcForget) {
                restart_afc();
            }
            return;
        }
        silent_blocks_ = 0U;
        afc_num_ += num;
        afc_den_ += den;

        const bool fast = afc_count_ < kAfcFast;
        if (++afc_blocks_ < (fast ? 8U : 48U)) {
            return;
        }
        const float error = fast_atan2f(afc_num_, afc_den_) * (24000.0f / (2.0f * kPi));
        afc_num_    = 0.0f;
        afc_den_    = 0.0f;
        afc_blocks_ = 0U;
        if (fast) ++afc_count_;

        if (afc_rest_ > 0U) {
            --afc_rest_;
            return;
        }
        if (absf(error) < (fast ? 1000.0f : 700.0f)) {
            return;
        }
        const float target = shift_hz_ + error;
        if (absf(target) <= afc_limit_hz_) {
            afc_misses_ = 0U;
            set_shift(target);
        } else if (++afc_misses_ < 4U) {
            set_shift((target > 0.0f) ? afc_limit_hz_ : -afc_limit_hz_);
        } else {
            set_shift(0.0f);  // É do canal vizinho: volta ao centro e espera 10 s
            afc_misses_ = 0U;
            afc_rest_   = 300U;
        }
    }

    /* Constância da potência: os cinco modos transmitem com potência constante. Um sinal
     * largo cortado pelo filtro (pager, por exemplo) oscila muito. */

    void track_envelope(float power) {
        level_mean_ += kLevelSpeed * (power - level_mean_);
        level_square_ += kLevelSpeed * (power * power - level_square_);
    }

    // Variação da potência nos últimos 10 ms: 0 = constante, 1 = liga e desliga. O chiado
    // também conta: uma estação com 8 dB de sinal/ruído dá 0,3.
    bool steady() const {
        return level_square_ < 1.3f * level_mean_ * level_mean_;
    }

    /* Histórico */

    uint32_t now() const {
        return base_ + len_ - 1U;
    }

    void push_sample(float y) {
        ++shift_age_;
        center_   += 0.0005f * (y - center_);
        envelope_ += 0.0012f * (absf(y - center_) - envelope_);

        if (len_ == kHistSize) {
            constexpr uint32_t kDrop = kHistSize - kHistKeep;
            for (size_t i = 0; i < kHistKeep; ++i) hist_[i] = hist_[i + kDrop];
            len_ = kHistKeep;
            base_ += kDrop;
        }
        if (y > kMaxSample)  y = kMaxSample;
        if (y < -kMaxSample) y = -kMaxSample;
        hist_[len_++] = static_cast<int16_t>(y);

        if (++phase_ == static_cast<size_t>(kSps)) phase_ = 0U;
        const int16_t* const x = &hist_[len_ - 1U];
        slide<kLongLen>(win_long_, x);
        slide<kSyncs[kYsf].len>(win_ysf_, x);
        slide<kSyncs[kNxdn].len>(win_nxdn_, x);
        slide<kSyncs[kM17Lsf].len>(win_m17_, x);
    }

    // Soma e energia dos últimos N símbolos de cada fase. Contas inteiras: não acumulam erro.
    template <size_t N>
    void slide(Window& w, const int16_t* x) {
        const int32_t in  = x[0];
        const int32_t out = x[-static_cast<ptrdiff_t>(N) * kSps];
        w.sum[phase_] += in - out;
        w.energy[phase_] += static_cast<uint32_t>(in * in) - static_cast<uint32_t>(out * out);
    }

    /* Busca: roda a cada amostra, com cada sincronismo terminando na amostra atual */

    template <size_t P, size_t I>
    static constexpr int32_t kLevel = kSyncs[P].level(I);

    template <size_t I, size_t... P>
    static void add_long_symbol(const int16_t* x, int32_t* acc, std::index_sequence<P...>) {
        const int32_t v = x[-kSps * static_cast<ptrdiff_t>(kLongLen - 1U - I)];
        ((acc[P] += (kLevel<P, I> > 0) ? v : -v), ...);
    }

    template <size_t... I>
    static void correlate_long(const int16_t* x, int32_t* acc, std::index_sequence<I...>) {
        (add_long_symbol<I>(x, acc, std::make_index_sequence<kNumLong>{}), ...);
    }

    template <size_t P, size_t... I>
    static int32_t correlate_short(const int16_t* x, std::index_sequence<I...>) {
        return ((kLevel<P, I> * x[-kSps * static_cast<ptrdiff_t>(kSyncs[P].len - 1U - I)]) + ...);
    }

    template <size_t P>
    static int32_t correlate_short(const int16_t* x) {
        return correlate_short<P>(x, std::make_index_sequence<kSyncs[P].len>{});
    }

    // Energia da janela sem a média. Devolve 0 se não há modulação suficiente.
    template <size_t N>
    float window_energy(const Window& w, float& sum) const {
        sum = static_cast<float>(w.sum[phase_]);
        const float e = static_cast<float>(w.energy[phase_]) - sum * sum * (1.0f / static_cast<float>(N));
        return (e < kMinEnergy * static_cast<float>(N)) ? 0.0f : e;
    }

    template <size_t P>
    void test(int32_t dot, float sum, float energy) {
        constexpr float kMean  = kSyncs[P].mean();
        constexpr float kLimit = kSyncs[P].min_rho2 * kSyncs[P].power();
        const float c = static_cast<float>(dot) - kMean * sum;
        if (c * c >= kLimit * energy) {
            consider(static_cast<uint8_t>(P), c, sum, energy);
        }
    }

    template <size_t... P>
    void test_long(const int32_t* acc, float sum, float energy, std::index_sequence<P...>) {
        (test<P>(acc[P] * 3, sum, energy), ...);
    }

    void search() {
        const int16_t* const x = &hist_[len_ - 1U];
        float sum = 0.0f;

        float energy = window_energy<kLongLen>(win_long_, sum);
        if (energy > 0.0f) {
            int32_t acc[kNumLong]{};
            correlate_long(x, acc, std::make_index_sequence<kLongLen>{});
            test_long(acc, sum, energy, std::make_index_sequence<kNumLong>{});
        }
        energy = window_energy<kSyncs[kYsf].len>(win_ysf_, sum);
        if (energy > 0.0f) {
            test<kYsf>(correlate_short<kYsf>(x), sum, energy);
        }
        energy = window_energy<kSyncs[kNxdn].len>(win_nxdn_, sum);
        if (energy > 0.0f) {
            test<kNxdn>(correlate_short<kNxdn>(x), sum, energy);
        }
        energy = window_energy<kSyncs[kM17Lsf].len>(win_m17_, sum);
        if (energy > 0.0f) {
            test<kM17Lsf>(correlate_short<kM17Lsf>(x), sum, energy);
            test<kM17Packet>(correlate_short<kM17Packet>(x), sum, energy);
        }
    }

    // Guarda o melhor ponto de cada família até chegarem os símbolos que faltam
    COLD void consider(uint8_t id, float c, float sum, float energy) {
        const Sync& s     = kSyncs[id];
        const auto& shape = kShapes.of[id];
        const float gain  = c / shape.power;
        const float dev   = absf(gain) * (3.0f / kUnitsPerHz);
        if (dev < s.min_dev || dev > 1.7f * s.deviation) {
            return;
        }
        // Erro de frequência grande = é o canal vizinho
        const float offset = (sum - gain * shape.sum) / static_cast<float>(s.len);
        if (absf(offset) > kMaxOffset) {
            return;
        }
        const float rho2 = c * c / (energy * shape.power);
        Candidate& best  = cand_[s.family];
        if (!best.active || rho2 > best.rho2) {
            best = Candidate{now(), rho2, (shift_age_ > kFilterDelay) ? shift_hz_ : old_shift_hz_, id, true};
        }
    }

    /* Leitura */

    float sample(int32_t at, float frac) const {
        const int16_t* const p = &hist_[at];
        const float here = static_cast<float>(p[0]);
        return (frac >= 0.0f) ? (here + frac * (static_cast<float>(p[1]) - here))
                              : (here + frac * (here - static_cast<float>(p[-1])));
    }

    COLD Fix measure(uint8_t id, int32_t at, float frac) const {
        const int32_t len = kSyncs[id].len;
        const auto& shape = kShapes.of[id];
        float sum = 0.0f, dot = 0.0f, sq = 0.0f;
        for (int32_t i = 0; i < len; ++i) {
            const float v = sample(at - kSps * (len - 1 - i), frac);
            sum += v;
            sq  += v * v;
            dot += v * static_cast<float>(shape.level[i]);
        }
        const float n      = static_cast<float>(len);
        const float c      = dot - shape.mean * sum;
        const float energy = sq - sum * sum / n;
        const float gain   = c / shape.power;
        const float rho2   = (energy > 1.0f) ? (c * gain / energy) : 0.0f;
        return Fix{at, frac, gain, (sum - gain * shape.sum) / n, rho2};
    }

    // Acha o centro exato do símbolo pela parábola entre três pontos da correlação
    COLD Fix refine(const Candidate& cand) const {
        const int32_t at   = static_cast<int32_t>(cand.pos - base_);
        const float left   = absf(measure(cand.sync, at - 1, 0.0f).gain);
        const float center = absf(measure(cand.sync, at, 0.0f).gain);
        const float right  = absf(measure(cand.sync, at + 1, 0.0f).gain);
        const float curve  = left - 2.0f * center + right;

        float frac = (curve < -1e-3f) ? (0.5f * (left - right) / curve) : 0.0f;
        if (frac > 0.5f)  frac = 0.5f;
        if (frac < -0.5f) frac = -0.5f;
        return measure(cand.sync, at, frac);
    }

    // Nível do símbolo k, contado a partir do último do sincronismo (0)
    COLD float level(const Fix& f, int32_t k) const {
        return (sample(f.at + k * kSps, f.frac) - f.offset) / f.gain;
    }

    // O P25 e o NXDN usam pulsos um pouco diferentes: os símbolos vizinhos vazam, e
    // somar uma fração deles desfaz o vazamento
    float level(const Fix& f, int32_t k, float neighbor) const {
        return level(f, k) + neighbor * (level(f, k - 1) + level(f, k + 1));
    }

    COLD uint32_t read_dibits(const Fix& f, int32_t first, int32_t count) const {
        uint32_t bits = 0U;
        for (int32_t k = first; k < first + count; ++k) {
            bits = (bits << 2) | level_dibit(level(f, k));
        }
        return bits;
    }

    /* Decisão */

    bool decide(DigitalScanIPC& ipc) {
        bool pushed = false;
        for (auto& cand : cand_) {
            if (!cand.active) continue;
            const uint32_t wait = (kSyncs[cand.sync].after + 1U) * kSps + 2U;
            if (now() - cand.pos < wait) continue;

            cand.active = false;
            const Fix f = refine(cand);
            if (absf(distance_hz(cand, f)) > afc_limit_hz_ + kAfcMarginHz) continue;
            bool ok = false;
            switch (kSyncs[cand.sync].family) {
                case kFamDmr:  ok = decide_dmr(ipc, cand, f); break;
                case kFamP25:  ok = decide_p25(ipc, cand, f); break;
                case kFamLsf:  ok = decide_m17_start(ipc, cand, f); break;
                case kFamYsf:  ok = decide_ysf(ipc, cand, f); break;
                case kFamNxdn: ok = decide_nxdn(ipc, cand, f); break;
                case kFamM17:  ok = decide_m17(ipc, cand, f); break;
                default: break;
            }
            if (ok) pushed = true;
        }
        return pushed;
    }

    // Distância entre a estação e a frequência sintonizada
    static float distance_hz(const Candidate& cand, const Fix& f) {
        return cand.shift_hz + f.offset * (1.0f / kUnitsPerHz);
    }

    // Verdadeiro se pos está a um número inteiro de quadros (1 a max) depois de last
    static bool on_grid(uint32_t pos, uint32_t last, uint32_t frame, uint32_t max) {
        const uint32_t gap    = pos - last + 2U;
        const uint32_t frames = gap / frame;
        return frames >= 1U && frames <= max && (gap - frames * frame) <= 4U;
    }

    static bool is_strong(uint8_t proto) {
        return proto == DigitalScanIPC::PROTO_DMR || proto == DigitalScanIPC::PROTO_P25 ||
               proto == DigitalScanIPC::PROTO_YSF;
    }

    // Um canal tem um modo por vez, e dentro de um sinal podem surgir por acaso os
    // símbolos do sincronismo de outro. Quem acabou de ser confirmado tem preferência por
    // meio segundo. O NXDN e o M17, de sincronismo curto, cedem a vez aos demais.
    bool blocked(uint8_t proto, uint32_t pos) const {
        if (owner_ == DigitalScanIPC::PROTO_NONE || owner_ == proto || pos - owner_pos_ > kSecond / 2U) {
            return false;
        }
        return is_strong(owner_) || proto == DigitalScanIPC::PROTO_M17;
    }

    COLD bool report(DigitalScanIPC& ipc, uint8_t proto, uint8_t subtype, uint16_t param1, uint8_t param2,
                int8_t polarity, const Candidate& cand, const Fix& f) {
        owner_     = proto;
        owner_pos_ = cand.pos;

        const uint32_t wr = ipc.write_idx;
        const uint32_t rd = ipc.read_idx;
        if ((wr - rd) >= DigitalScanIPC::kRingSize) {
            return false;
        }
        DigitalScanIPC::Detection& d = ipc.ring[wr & (DigitalScanIPC::kRingSize - 1U)];
        d.proto     = proto;
        d.subtype   = subtype;
        d.rssi      = rssi_;
        d.score     = static_cast<uint8_t>(f.rho2 * 100.0f + 0.5f);
        d.param1    = param1;
        d.param2    = param2;
        d.polarity  = polarity;
        d.tune_seq  = tune_seq_;
        d.offset_hz = static_cast<int16_t>(distance_hz(cand, f));
        __DMB();
        ipc.write_idx   = wr + 1U;
        ipc.total_syncs = ipc.total_syncs + 1U;
        return true;
    }

    /* DMR: o Slot Type (Color Code + tipo) fica nos 5 símbolos de cada lado do
     * sincronismo de dados. Na voz não há Slot Type, e o Color Code vem do EMB do burst
     * anterior do mesmo slot. */

    COLD bool decide_dmr(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        // Lido como se fosse um burst de dados, com o sinal que a correlação mostrou
        const uint32_t word = (read_dibits(f, -28, 5) << 10) | read_dibits(f, 1, 5);
        uint32_t errors = 20U;
        uint32_t slot   = 0U;
        for (uint32_t i = 0; i < 256U; ++i) {
            const uint32_t e = count_bits(word ^ kGolay.word[i]);
            if (e < errors) {
                errors = e;
                slot   = i;
            }
        }
        const uint8_t type    = static_cast<uint8_t>(slot & 0x0FU);
        const bool    as_data = f.gain > 0.0f;
        const bool    typed   = errors <= 1U && type <= 10U;
        const bool    clear   = f.rho2 >= 0.88f && !blocked(DigitalScanIPC::PROTO_DMR, cand.pos);

        // Se o receptor entregar o sinal invertido, os bursts com Slot Type válido saem
        // com o sinal de voz. Alguns bursts limpos bastam para perceber.
        if (f.rho2 >= 0.975f) {
            polarity_votes_ += (as_data == typed) ? 1 : -1;
            if (polarity_votes_ >= 4)  { polarity_votes_ = 4;  inverted_ = false; }
            if (polarity_votes_ <= -4) { polarity_votes_ = -4; inverted_ = true; }
        }
        const bool data    = as_data != inverted_;
        const bool regular = dmr_seen_ && on_grid(cand.pos, dmr_last_, kDmrBurst, 12U);
        if (!clear && !regular && !(data && typed)) {
            return false;
        }
        dmr_seen_ = true;
        dmr_last_ = cand.pos;

        uint8_t detail = kUnknownDetail;
        if (data) {
            if (errors <= 3U && type <= 10U) {
                detail = type;
                learn_cc(static_cast<uint8_t>(slot >> 4), cand.pos, true);
            }
        } else {
            read_emb(f, cand.pos);
        }
        const bool     fresh = cc_known_ && (cand.pos - cc_pos_) < 2U * kSecond;
        const uint16_t code  = fresh ? cc_ : kUnknownCode;
        const uint8_t  sub   = static_cast<uint8_t>((cand.sync - kDmrBs) * 2U + (data ? 1U : 0U));
        return report(ipc, DigitalScanIPC::PROTO_DMR, sub, code, detail, inverted_ ? -1 : 1, cand, f);
    }

    void read_emb(const Fix& f, uint32_t pos) {
        // f mede o burst de voz pelo padrão de dados, então falta inverter o sinal
        Fix v  = f;
        v.gain = -f.gain;
        const uint32_t word = (read_dibits(v, -288 - 23, 4) << 8) | read_dibits(v, -288 - 3, 4);
        if (emb_valid(word)) {
            learn_cc(static_cast<uint8_t>(word >> 12), pos, false);
        }
    }

    void learn_cc(uint8_t cc, uint32_t pos, bool from_slot) {
        // O do Slot Type é mais confiável e não é trocado pelo do EMB
        const bool fresh = cc_known_ && (pos - cc_pos_) < 2U * kSecond;
        if (!from_slot && fresh && cc_from_slot_ && cc != cc_) {
            return;
        }
        cc_           = cc;
        cc_pos_       = pos;
        cc_known_     = true;
        cc_from_slot_ = from_slot;
    }

    /* P25: NID de 64 bits logo depois do sincronismo, com um símbolo de status no meio */

    COLD bool decide_p25(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        uint64_t nid = 0U;
        for (int32_t k = 1; k <= 33; ++k) {
            if (k == 12) continue;  // Símbolo de status
            nid = (nid << 2) | level_dibit(level(f, k, 0.055f));
        }
        const int32_t data = decode_nid(nid >> 1);  // O último bit é só paridade
        const uint32_t duid = static_cast<uint32_t>(data) & 0x0FU;
        const bool valid = data >= 0 && ((0x94A9U >> duid) & 1U) != 0U;  // 0, 3, 5, 7, A, C, F
        if (!valid && (f.rho2 < 0.88f || blocked(DigitalScanIPC::PROTO_P25, cand.pos))) {
            return false;
        }
        return report(ipc, DigitalScanIPC::PROTO_P25,
                      valid ? static_cast<uint8_t>(duid) : kUnknownDetail,
                      valid ? static_cast<uint16_t>(data >> 4) : kUnknownCode,
                      kUnknownDetail, (f.gain > 0.0f) ? 1 : -1, cand, f);
    }

    /* YSF: um sincronismo bem nítido, ou dois a um quadro de distância */

    COLD bool decide_ysf(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        const bool regular = ysf_seen_ && on_grid(cand.pos, ysf_last_, kYsfFrame, 3U);
        ysf_seen_ = true;
        ysf_last_ = cand.pos;
        if (!regular && (f.rho2 < 0.87f || blocked(DigitalScanIPC::PROTO_YSF, cand.pos))) {
            return false;
        }
        return report(ipc, DigitalScanIPC::PROTO_YSF, 0U, 0U, kUnknownDetail,
                      (f.gain > 0.0f) ? 1 : -1, cand, f);
    }

    /* NXDN: sincronismo curto seguido do LICH, com 8 símbolos só de níveis ±3. Vale
     * quando dois quadros combinam, ou três se a potência oscila. */

    COLD bool decide_nxdn(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        constexpr uint32_t kScrambled = 0x27U;  // Símbolos 2, 5, 6 e 7 vão com o sinal trocado
        uint32_t lich = 0U;
        for (int32_t k = 1; k <= 8; ++k) {
            const float v = level(f, k, -0.09f);
            if (absf(v) < 1.5f) return false;
            lich = (lich << 1) | ((v < 0.0f) ? 1U : 0U);
        }
        lich ^= kScrambled;
        const uint32_t parity = ((lich >> 7) ^ (lich >> 6) ^ (lich >> 5) ^ (lich >> 4)) & 1U;
        if (parity != (lich & 1U)) {
            return false;
        }

        const bool regular = nxdn_run_ > 0U && on_grid(cand.pos, nxdn_last_, kFrame192, 4U);
        nxdn_run_  = !regular ? 1U : (nxdn_run_ < 3U) ? static_cast<uint8_t>(nxdn_run_ + 1U) : 3U;
        nxdn_last_ = cand.pos;
        if (nxdn_run_ < (steady() ? 2U : 3U) || blocked(DigitalScanIPC::PROTO_NXDN, cand.pos)) {
            return false;
        }
        const uint8_t sub = static_cast<uint8_t>(((lich & 0x02U) << 3) | (lich >> 4));
        return report(ipc, DigitalScanIPC::PROTO_NXDN, sub, static_cast<uint16_t>(lich), kUnknownDetail,
                      (f.gain > 0.0f) ? 1 : -1, cand, f);
    }

    /* M17: o começo (preâmbulo + LSF) é inconfundível. No meio da transmissão o
     * sincronismo tem só 8 símbolos, e vale quando três quadros seguidos combinam, ou seis
     * se a potência oscila. */

    COLD bool decide_m17_start(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        const bool plus = f.gain > 0.0f;
        remember_m17(M17Hit{cand.pos, static_cast<uint8_t>(plus ? kStartPlus : kStartMinus), 2U,
                            absf(f.gain), distance_hz(cand, f)});
        if (blocked(DigitalScanIPC::PROTO_M17, cand.pos)) {
            return false;
        }
        return report(ipc, DigitalScanIPC::PROTO_M17, 0U, 0U, kUnknownDetail, plus ? 1 : -1, cand, f);
    }

    COLD bool decide_m17(DigitalScanIPC& ipc, const Candidate& cand, const Fix& f) {
        const bool plus   = f.gain > 0.0f;
        const bool packet = cand.sync == kM17Packet;
        const uint8_t kind = packet ? (plus ? kPacketPlus : kPacketMinus) : (plus ? kLsfPlus : kLsfMinus);

        // STREAM é o LSF com o sinal trocado, então o começo dele tem o sinal contrário
        const bool    normal = packet ? plus : !plus;
        const uint8_t start  = normal ? kStartPlus : kStartMinus;

        const float gain     = absf(f.gain);
        const float distance = distance_hz(cand, f);
        uint8_t     run      = 1U;
        bool        rival    = false;
        for (const auto& h : m17_) {
            if (h.run == 0U) continue;
            if (h.kind != kind && h.kind != start) {
                // Metade do sincronismo de um tipo é igual à metade do outro. Se o outro
                // já está confirmado, este é só o eco dele.
                if (h.run >= 3U && (cand.pos - h.pos) <= 3U * kFrame192 + 8U * kSps) rival = true;
                continue;
            }
            if (!on_grid(cand.pos, h.pos, kFrame192, 3U)) continue;
            if (absf(h.gain - gain) > 0.35f * gain || absf(h.distance_hz - distance) > 650.0f) continue;
            if (h.run + 1U > run) run = (h.run < kM17Sure) ? static_cast<uint8_t>(h.run + 1U) : kM17Sure;
        }
        remember_m17(M17Hit{cand.pos, kind, rival ? static_cast<uint8_t>(1U) : run, gain, distance});
        if (run < (steady() ? 3U : kM17Sure) || rival || blocked(DigitalScanIPC::PROTO_M17, cand.pos)) {
            return false;
        }
        return report(ipc, DigitalScanIPC::PROTO_M17, packet ? 2U : 1U, 0U, kUnknownDetail,
                      normal ? 1 : -1, cand, f);
    }

    void remember_m17(const M17Hit& hit) {
        m17_[m17_head_] = hit;
        m17_head_ = (m17_head_ + 1U) & 15U;
    }
};

}  // namespace

int main() {
    static Multi4FskProcessor processor;
    standalone_bb::run(processor, baseband::Direction::Receive,
                       DigitalScanIPC::kBasebandSampleRate, true);
    return 0;
}
