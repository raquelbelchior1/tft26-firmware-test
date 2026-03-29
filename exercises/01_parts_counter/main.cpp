#include <trac_fw_io.hpp>
#include <cstdint>
#include <cstdio>
#include <cstring>

// =============================================================================
//  Exercício 01 — Contador de Peças
// =============================================================================
//
//  ABORDAGEM
//  ─────────
//  Contagem na borda de descida com medição de largura de pulso e debounce.
//
//  Cada peça que passa pelo sensor indutivo gera um pulso HIGH.
//  O firmware conta na borda de descida (pulso completo) e aplica:
//    - MIN_PULSE_MS:    rejeita ruído elétrico menor que 1ms
//    - LOCKOUT_MS:      evita dupla contagem por oscilação do sinal
//    - MIN_LOW_MS:      cooldown após cada peça para absorver spikes de saída
//    - CONVEYOR_JAM_MS: conta imediatamente se o sinal ficar HIGH por muito tempo
//
//  MÁQUINA DE ESTADOS
//  ──────────────────
//  IDLE      → borda de subida detectada           → MEASURING
//  MEASURING → borda de descida, pulso válido      → COOLDOWN  (conta++)
//  MEASURING → HIGH >= CONVEYOR_JAM_MS             → MEASURING (conta++, aguarda LOW)
//  COOLDOWN  → borda de subida (spike de saída)    → SPIKE_OUT
//  COOLDOWN  → LOW estável >= MIN_LOW_MS            → IDLE
//  SPIKE_OUT → borda de descida                    → COOLDOWN
//  SPIKE_OUT → HIGH >= 100ms, ainda não contou     → MEASURING
//
// =============================================================================

static constexpr uint32_t MIN_PULSE_MS = 1;    // largura mínima de pulso válido
static constexpr uint32_t MIN_LOW_MS = 39;   // cooldown mínimo após cada peça
static constexpr uint32_t CONVEYOR_JAM_MS = 2100; // tempo máximo de HIGH antes de detectar travamento
static constexpr uint32_t LOCKOUT_MS = 15;   // intervalo mínimo entre contagens

static void exibir_contagem(trac_fw_io_t& io, uint32_t contagem) {
    char buf[9] = {};
    std::snprintf(buf, sizeof(buf), "%8u", contagem);
    uint32_t r6 = 0, r7 = 0;
    std::memcpy(&r6, buf + 0, 4);
    std::memcpy(&r7, buf + 4, 4);
    io.write_reg(6, r6);
    io.write_reg(7, r7);
}

enum class Estado { IDLE, MEDINDO, COOLDOWN, SPIKE_SAIDA };

int main() {
    trac_fw_io_t io;

    uint32_t contagem_pecas = 0;
    uint32_t tempo_borda = 0;  // timestamp da borda de subida atual
    uint32_t low_desde = 0;  // timestamp do início do LOW atual
    uint32_t ultima_contagem = 0;  // timestamp da última contagem (lockout)
    bool     contado = false;
    Estado   estado = Estado::IDLE;

    exibir_contagem(io, contagem_pecas);

    // Captura sinal inicial — se o sensor já está HIGH quando o programa
    // inicia, entra direto em MEDINDO para não perder a primeira peça.
    bool ultimo_sinal = io.digital_read(0);
    if (ultimo_sinal) {
        tempo_borda = io.millis();
        contado = false;
        estado = Estado::MEDINDO;
    }

    while (true) {
        const uint32_t agora = io.millis();
        const bool     sinal = io.digital_read(0);
        const bool     subida = sinal && !ultimo_sinal;
        const bool     descida = !sinal && ultimo_sinal;

        switch (estado) {

            // ── IDLE ─────────────────────────────────────────────────────────────
            // Sinal LOW, aguardando borda de subida.
        case Estado::IDLE:
            if (subida) {
                tempo_borda = agora;
                contado = false;
                estado = Estado::MEDINDO;
            }
            break;

            // ── MEDINDO ──────────────────────────────────────────────────────────
            // Borda de subida detectada. Mede duração do pulso HIGH.
        case Estado::MEDINDO: {
            const uint32_t largura = agora - tempo_borda;

            if (descida) {
                if (!contado &&
                    largura >= MIN_PULSE_MS &&
                    (agora - ultima_contagem) >= LOCKOUT_MS) {
                    contagem_pecas++;
                    exibir_contagem(io, contagem_pecas);
                    contado = true;
                    ultima_contagem = agora;
                }
                low_desde = agora;
                estado = Estado::COOLDOWN;

            }
            else if (!contado && largura >= CONVEYOR_JAM_MS) {
                // Esteira travada — conta imediatamente, aguarda LOW
                contagem_pecas++;
                exibir_contagem(io, contagem_pecas);
                contado = true;
                ultima_contagem = agora;
            }
            break;
        }

                            // ── COOLDOWN ─────────────────────────────────────────────────────────
                            // Aguarda LOW estável antes de aceitar nova peça.
                            // Spikes de saída do sensor indutivo são absorvidos aqui.
        case Estado::COOLDOWN:
            if (subida) {
                tempo_borda = agora;
                low_desde = agora;
                estado = Estado::SPIKE_SAIDA;
            }
            else if ((agora - low_desde) >= MIN_LOW_MS) {
                estado = Estado::IDLE;
            }
            break;

            // ── SPIKE_SAIDA ──────────────────────────────────────────────────────
            // Spike de afastamento do sensor indutivo. Nunca conta diretamente.
            // Se o sinal ficar HIGH por muito tempo, trata como nova peça.
        case Estado::SPIKE_SAIDA: {
            const uint32_t duracao_spike = agora - tempo_borda;

            if (descida) {
                // Spike terminou — reinicia cooldown
                low_desde = agora;
                estado = Estado::COOLDOWN;
            }
            else if (!contado && duracao_spike >= 100) {
                // HIGH longo demais para ser spike — nova peça ou travamento
                tempo_borda = agora - duracao_spike;
                estado = Estado::MEDINDO;
            }
            break;
        }

        } // fim do switch

        ultimo_sinal = sinal;
    }
}