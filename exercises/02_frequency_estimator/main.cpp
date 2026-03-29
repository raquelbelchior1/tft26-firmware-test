#include <trac_fw_io.hpp>
#include <cstdint>
#include <cstdio>

// =============================================================================
//  Exercício 02 — Estimador de Frequência
// =============================================================================
//
//  ABORDAGEM
//  ─────────
//  O sinal no canal ADC 0 é periódico. A frequência é medida por detecção de
//  cruzamento de limiar (threshold crossing) — técnica adequada para MCUs pois
//  exige O(1) de memória, sem buffer FFT, e entrega uma atualização de
//  frequência a cada ciclo do sinal.
//
//  Por que cruzamento de limiar e não FFT?
//    Uma FFT exige buffering de N amostras antes de calcular, introduzindo
//    latência de N/fs segundos. O cruzamento de limiar entrega uma estimativa
//    atualizada a cada ciclo, com latência sub-ciclo — suficiente para
//    convergir em menos de 1 segundo mesmo na frequência mínima esperada.
//    Para um sinal periódico de tom único, os dois métodos têm precisão
//    equivalente; o cruzamento de limiar vence em latência e uso de recursos.
//
//  ALGORITMO
//  ─────────
//  1. Amostra o canal ADC 0 a 1 kHz (SAMPLE_INTERVAL_MS = 1).
//     Satisfaz o critério de Nyquist para sinais de até 500 Hz.
//
//  2. Aplica filtro passa-baixa (IIR de 1ª ordem, α = 0,1) para remover
//     ruído de alta frequência antes da detecção de cruzamento.
//
//  3. Detecta cruzamentos de subida com histerese:
//     - Armado: aguarda sinal subir acima de HIGH_THRESHOLD.
//     - Desarmado: aguarda sinal cair abaixo de LOW_THRESHOLD para rearmar.
//     Usar apenas cruzamentos de subida (não ambas as bordas) garante que
//     o período medido corresponde a exatamente um ciclo completo do sinal.
//
//  4. Mede o tempo entre cruzamentos consecutivos. Cada intervalo é um
//     período T. Rejeita intervalos fora de [MIN_PERIOD_MS, MAX_PERIOD_MS]
//     para descartar spikes de ruído e artefatos de sinal estático.
//
//  5. Mantém uma janela deslizante dos últimos WINDOW_SIZE períodos válidos
//     e publica a média. Com janela de 8 períodos, uma amostra anômala
//     desloca a estimativa em no máximo 1/8 do seu erro.
//
//  CONVERGÊNCIA
//  ────────────
//  Após uma mudança de frequência, a janela é preenchida com novos períodos
//  em exatamente WINDOW_SIZE ciclos. Na frequência mínima esperada (~10 Hz):
//  8 × 100 ms = 800 ms < 1 s. O critério é sempre atendido.
//
//  SAÍDA
//  ─────
//  io.write_reg(3, freq × 100) em centiHz.
//  Exemplo: write_reg(3, 4733) = 47,33 Hz.
//  Atualizado a cada REPORT_INTERVAL_MS para evitar escritas redundantes
//  no registrador enquanto o sinal está em regime estacionário.
//
// =============================================================================

// Intervalo de amostragem — 1 kHz
static constexpr uint32_t SAMPLE_INTERVAL_MS = 1;

// Tamanho da janela deslizante de períodos
static constexpr int WINDOW_SIZE = 8;

// Limites de período válido — rejeita ruído e sinal estático
static constexpr uint32_t MIN_PERIOD_MS = 5;    // equivale a ~200 Hz máximo
static constexpr uint32_t MAX_PERIOD_MS = 5000; // equivale a ~0,2 Hz mínimo

// Histerese para detecção de cruzamento de limiar
// HIGH_THRESHOLD: sinal precisa subir acima deste valor para detectar cruzamento
// LOW_THRESHOLD:  sinal precisa cair abaixo deste valor para rearmar o detector
static constexpr uint16_t HIGH_THRESHOLD = 2100;
static constexpr uint16_t LOW_THRESHOLD = 1900;

// Intervalo de publicação do resultado no registrador
static constexpr uint32_t REPORT_INTERVAL_MS = 100;

int main() {
    trac_fw_io_t io;

    // Janela deslizante de períodos válidos (em ms)
    uint32_t period_window[WINDOW_SIZE] = {};
    int window_head = 0; // índice circular de escrita
    int valid_count = 0; // quantos períodos válidos foram acumulados

    // Controle de cruzamento de limiar
    bool     armed = true;  // true = aguardando próximo cruzamento de subida
    bool     first_cross = true;  // true = ainda não houve nenhum cruzamento
    uint32_t last_cross_ms = 0;     // timestamp do último cruzamento de subida

    // Controle de tempo do loop
    uint32_t last_sample_ms = io.millis();
    uint32_t last_report_ms = io.millis();

    // Estado do filtro passa-baixa IIR
    float filtered = 0.0f;

    while (true) {
        uint32_t now = io.millis();

        // ── Taxa de amostragem fixa (1 kHz) ───────────────────────────────────
        // Aguarda o intervalo de amostragem antes de processar nova amostra.
        // Garante espaçamento uniforme entre amostras sem usar io.delay().
        if (now - last_sample_ms < SAMPLE_INTERVAL_MS)
            continue;

        last_sample_ms = now;

        // ── Leitura do ADC ────────────────────────────────────────────────────
        uint16_t sample = io.analog_read(0);

        // ── Filtro passa-baixa IIR de 1ª ordem (α = 0,1) ─────────────────────
        // Remove ruído de alta frequência sem introduzir latência significativa.
        // Fórmula: filtered = 0,9 × filtered + 0,1 × sample
        filtered = 0.9f * filtered + 0.1f * (float)sample;
        uint16_t signal = (uint16_t)filtered;

        // ── Detecção de cruzamento de subida com histerese ────────────────────
        // Armado: sinal subiu acima de HIGH_THRESHOLD → cruzamento detectado.
        if (armed && signal > HIGH_THRESHOLD) {

            if (!first_cross) {
                // Calcula o período desde o último cruzamento
                uint32_t period = now - last_cross_ms;

                // Aceita apenas períodos dentro do intervalo válido
                if (period >= MIN_PERIOD_MS && period <= MAX_PERIOD_MS) {
                    period_window[window_head] = period;
                    window_head = (window_head + 1) % WINDOW_SIZE;
                    if (valid_count < WINDOW_SIZE)
                        valid_count++;
                }
            }

            last_cross_ms = now;
            first_cross = false;
            armed = false; // desarma até o sinal cair abaixo de LOW_THRESHOLD
        }

        // ── Rearmamento do detector ───────────────────────────────────────────
        // Sinal caiu abaixo de LOW_THRESHOLD: reArma para o próximo cruzamento.
        // A histerese (HIGH=2100, LOW=1900) evita rearmamentos espúrios por
        // ruído próximo ao limiar.
        if (!armed && signal < LOW_THRESHOLD) {
            armed = true;
        }

        // ── Publicação da estimativa ──────────────────────────────────────────
        // Calcula e publica a frequência média a cada REPORT_INTERVAL_MS.
        // Só publica se houver pelo menos um período válido na janela.
        if (valid_count > 0 && now - last_report_ms >= REPORT_INTERVAL_MS) {
            last_report_ms = now;

            // Soma todos os períodos válidos acumulados na janela
            uint32_t sum = 0;
            for (int i = 0; i < valid_count; i++)
                sum += period_window[i];

            // Período médio em ms → frequência em Hz → converte para centiHz
            float    avg_period = (float)sum / (float)valid_count;
            float    freq_hz = 1000.0f / avg_period;
            uint32_t centi_hz = (uint32_t)(freq_hz * 100.0f + 0.5f);

            // Publica no registrador 3 em centiHz (ex: 4733 = 47,33 Hz)
            io.write_reg(3, centi_hz);

            printf("[FREQ] %.2f Hz  ->  reg[3] = %u cHz\n", freq_hz, centi_hz);
        }
    }
}