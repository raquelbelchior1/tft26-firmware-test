// =============================================================================
//  Exercício 03 — Sensores I²C (Bit-bang)
// =============================================================================
//
//  Hardware virtual:
//    P8 (SCL)  →  io.digital_write(8, …) / io.digital_read(8)
//    P9 (SDA)  →  io.digital_write(9, …) / io.digital_read(9)
//
//  PARTE 1 — Sensor de temperatura TMP64 no endereço I²C 0x48
//    Registrador 0x0F  WHO_AM_I   — 1 byte  (esperado: 0xA5)
//    Registrador 0x00  TEMP_RAW   — 4 bytes, big-endian int32_t, mili-Celsius
//
//  PARTE 2 — Sensor de umidade desconhecido (mesmo layout de registradores, endereço desconhecido)
//    Registrador 0x0F  WHO_AM_I   — 1 byte
//    Registrador 0x00  HUM_RAW    — 4 bytes, big-endian int32_t, mili-percent
//
//  Objetivos (Parte 1):
//    1. Implementar um master I²C via bit-bang nos pinos P8/P9.
//    2. Ler WHO_AM_I do TMP64 e confirmar que o sensor está presente.
//    3. Ler TEMP_RAW em loop e imprimir a temperatura em °C a cada segundo.
//    4. Atualizar os registradores de display 6–7 com a string de temperatura formatada.
//
//  Objetivos (Parte 2):
//    5. Escanear o barramento I²C (endereços 0x08–0x77) e imprimir cada endereço que responder.
//    6. Para cada dispositivo desconhecido encontrado, ler seu WHO_AM_I e imprimir.
//    7. Adicionar o sensor de umidade ao loop de 1 Hz: ler HUM_RAW e imprimir %RH.
//
// =============================================================================

// =============================================================================
//  ABORDAGEM
//  ─────────
//  O MCU não possui periférico I²C de hardware. Implementamos um master I²C
//  completo em software usando dois pinos GPIO: P8 (SCL) e P9 (SDA).
//
//  EMULAÇÃO OPEN-DRAIN
//  ───────────────────
//  As linhas I²C são open-drain: qualquer dispositivo no barramento pode puxar
//  uma linha para LOW, mas nenhum dispositivo aciona HIGH ativamente — a linha
//  sobe passivamente através de um resistor de pull-up quando ninguém a puxa
//  para baixo. Emulamos isso da seguinte forma:
//
//    digital_write(porta, 0)  →  puxa a linha ativamente para LOW
//    digital_write(porta, 1)  →  solta a linha (pull-up a leva para HIGH)
//
//  set_pullup() habilita o pull-up interno do MCU em SDA e SCL para que as
//  linhas fiquem em HIGH no estado ocioso, sem resistores externos.
//
//  Um tratamento incorreto do open-drain (ex: forçar HIGH em vez de soltar)
//  causaria conflito com qualquer dispositivo tentando manter a linha em LOW
//  (clock-stretching, ACK), resultando em falhas de leitura e possíveis danos.
//
//  SEQUÊNCIA DO PROTOCOLO
//  ──────────────────────
//  Para uma leitura de registrador (escrita seguida de leitura com START repetido):
//
//    START
//    → endereço (escrita) → ACK
//    → endereço do registrador → ACK
//    START REPETIDO                  ← mantém a posse do barramento entre as fases
//    → endereço (leitura) → ACK
//    ← byte de dado 0   → ACK       ← master faz ACK: mais bytes virão
//    ← byte de dado N-1 → NACK      ← master faz NACK: este é o último byte
//    STOP
//
//  TEMPORIZAÇÃO
//  ────────────
//  Meio período do SCL: io.delay(1) dá ~1 ms por meio-clock, resultando em um
//  clock I²C conservador de ~500 Hz. Está bem dentro da especificação de modo
//  padrão de 100 kHz e garante operação confiável no barramento simulado.
//  O loop de leitura de sensores a 1 Hz usa io.millis() (não bloqueante).
//
//  DETALHES DOS SENSORES (dos datasheets)
//  ──────────────────────────────────────
//  TMP64  — endereço 0x48
//           reg 0x0F  WHO_AM_I = 0xA5      (1 byte)
//           reg 0x00  TEMP_RAW             (4 bytes, big-endian int32_t, mili-°C)
//
//  HMD10  — endereço desconhecido (descoberto pelo scan do barramento)
//           reg 0x0F  WHO_AM_I             (1 byte)
//           reg 0x00  HUM_RAW              (4 bytes, big-endian int32_t, mili-%RH)
//
// =============================================================================

#include <trac_fw_io.hpp>
#include <cstdint>
#include <cstdio>
#include <cstring>

// ── Atribuição dos pinos de hardware ─────────────────────────────────────────
static constexpr uint8_t PIN_SCL = 8;  // Pino do clock I²C
static constexpr uint8_t PIN_SDA = 9;  // Pino de dados I²C

// ── Constantes dos sensores ───────────────────────────────────────────────────
static constexpr uint8_t TMP64_ADDR = 0x48;  // Endereço I²C fixo do TMP64
static constexpr uint8_t REG_WHO_AM_I = 0x0F; // Registrador de identificação do dispositivo
static constexpr uint8_t REG_DATA = 0x00;  // Registrador de dado bruto (temperatura ou umidade)
static constexpr uint8_t TMP64_WHO_VAL = 0xA5; // Valor esperado do WHO_AM_I do TMP64

// Handle global de IO usado pelas primitivas de bit-bang
static trac_fw_io_t* g_io = nullptr;

// =============================================================================
//  Primitivas de bit-bang I²C
// =============================================================================

// Delay de meio período do SCL. io.delay(1) ≈ 1 ms → clock efetivo de ~500 Hz.
// Conservador mas confiável; dentro da especificação I²C modo padrão de 100 kHz.
static inline void half_clk() { g_io->delay(1); }

// Helpers open-drain: write(0) puxa LOW; write(1) solta (pull-up → HIGH)
static inline void scl_low() { g_io->digital_write(PIN_SCL, 0); half_clk(); }
static inline void scl_high() { g_io->digital_write(PIN_SCL, 1); half_clk(); }
static inline void sda_low() { g_io->digital_write(PIN_SDA, 0); }
static inline void sda_high() { g_io->digital_write(PIN_SDA, 1); }
static inline bool sda_read() { return g_io->digital_read(PIN_SDA); }

// Condição de START: SDA cai enquanto SCL está em HIGH.
static void i2c_start() {
    sda_high(); scl_high();
    sda_low();   // SDA↓ com SCL=1 → START
    scl_low();
}

// Condição de STOP: SDA sobe enquanto SCL está em HIGH.
static void i2c_stop() {
    sda_low();
    scl_high();
    sda_high();  // SDA↑ com SCL=1 → STOP
    half_clk();
}

// Transmite um byte com o MSB primeiro.
// Retorna true se o slave puxou SDA para LOW durante o bit de ACK (ACK recebido).
static bool i2c_write_byte(uint8_t byte) {
    // Envia cada bit do mais significativo para o menos significativo
    for (int bit = 7; bit >= 0; bit--) {
        if (byte & (1 << bit)) sda_high(); else sda_low();
        scl_high();  // pulso de clock: slave lê o bit
        scl_low();
    }
    // Solta o SDA para que o slave possa acionar o bit de ACK
    sda_high();
    scl_high();
    bool ack = !sda_read();  // ACK = slave puxa SDA para LOW (lógica ativa em LOW)
    scl_low();
    return ack;
}

// Recebe um byte com o MSB primeiro.
// send_ack=true  → master faz ACK (slave deve enviar mais bytes)
// send_ack=false → master faz NACK (este é o último byte)
static uint8_t i2c_read_byte(bool send_ack) {
    uint8_t byte = 0;
    sda_high();  // solta o SDA para que o slave possa acionar os bits de dado
    for (int bit = 7; bit >= 0; bit--) {
        scl_high();
        if (sda_read()) byte |= (1 << bit);  // lê o bit enviado pelo slave
        scl_low();
    }
    // Envia ACK (LOW) ou NACK (HIGH) para o slave
    if (send_ack) sda_low(); else sda_high();
    scl_high();  // pulso de clock para o ACK/NACK
    scl_low();
    sda_high();  // solta o SDA após o pulso de ACK/NACK
    return byte;
}

// =============================================================================
//  Operações I²C de alto nível
// =============================================================================

// Sonda um endereço: START → escreve endereço → verifica ACK → STOP.
// Retorna true se algum dispositivo responder com ACK.
static bool i2c_probe(uint8_t addr) {
    i2c_start();
    bool ack = i2c_write_byte((addr << 1) | 0);  // endereço + bit de escrita (0)
    i2c_stop();
    return ack;
}

// Leitura de registrador: escreve o endereço do registrador, depois START repetido, depois lê os bytes.
// Retorna true em caso de sucesso (ambas as fases de endereçamento receberam ACK).
static bool i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t* buf, int len) {
    // Fase de escrita: aponta o registrador a ser lido
    i2c_start();
    if (!i2c_write_byte((addr << 1) | 0)) { i2c_stop(); return false; }  // endereço + escrita
    if (!i2c_write_byte(reg)) { i2c_stop(); return false; }  // endereço do registrador

    // START repetido: mantém a posse do barramento para a fase de leitura
    i2c_start();
    if (!i2c_write_byte((addr << 1) | 1)) { i2c_stop(); return false; }  // endereço + leitura

    // Lê os bytes: ACK em todos exceto no último (NACK encerra a transferência)
    for (int i = 0; i < len; i++)
        buf[i] = i2c_read_byte(i < len - 1);

    i2c_stop();
    return true;
}

// =============================================================================
//  Funções auxiliares de display (formato definido no README)
// =============================================================================

// Atualiza os registradores 6 e 7 do display com a temperatura formatada.
// Formato: 8 caracteres, ex: "  25.000"
static void display_temperature(trac_fw_io_t& io, float temp_c) {
    char buf[9] = {};
    std::snprintf(buf, sizeof(buf), "%8.3f", temp_c);
    uint32_t r6 = 0, r7 = 0;
    std::memcpy(&r6, buf + 0, 4);  // primeiros 4 caracteres → registrador 6
    std::memcpy(&r7, buf + 4, 4);  // últimos 4 caracteres  → registrador 7
    io.write_reg(6, r6);
    io.write_reg(7, r7);
}

// Atualiza os registradores 4 e 5 do display com a umidade formatada.
// Formato: 8 caracteres, ex: " 60.123%"
static void display_humidity(trac_fw_io_t& io, float hum_pct) {
    char buf[9] = {};
    std::snprintf(buf, sizeof(buf), "%7.3f%%", hum_pct);
    uint32_t r4 = 0, r5 = 0;
    std::memcpy(&r4, buf + 0, 4);  // primeiros 4 caracteres → registrador 4
    std::memcpy(&r5, buf + 4, 4);  // últimos 4 caracteres  → registrador 5
    io.write_reg(4, r4);
    io.write_reg(5, r5);
}

// =============================================================================
int main() {
    // =============================================================================

    trac_fw_io_t io;
    g_io = &io;

    // Habilita pull-ups internos — linhas I²C devem ficar em HIGH no estado ocioso (open-drain)
    io.set_pullup(PIN_SCL, true);
    io.set_pullup(PIN_SDA, true);

    // Solta ambas as linhas para o estado ocioso (HIGH)
    io.digital_write(PIN_SCL, 1);
    io.digital_write(PIN_SDA, 1);

    printf("=== I2C Bit-Bang Startup ===\n");

    // ── Scan do barramento ────────────────────────────────────────────────────
    // Sonda todos os endereços válidos de 7 bits (0x08–0x77).
    // Os intervalos reservados 0x00–0x07 e 0x78–0x7F são excluídos conforme a especificação I²C.
    printf("Scanning I2C bus (0x08 - 0x77)...\n");

    uint8_t humidity_addr = 0;  // endereço do sensor de umidade (descoberto no scan)

    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (!i2c_probe(addr)) continue;  // nenhum dispositivo neste endereço

        if (addr == TMP64_ADDR) {
            printf("  0x%02X -> TMP64 (temperature sensor)\n", addr);
        }
        else {
            // Dispositivo desconhecido: lê WHO_AM_I para identificação
            uint8_t who = 0;
            bool ok = i2c_read_reg(addr, REG_WHO_AM_I, &who, 1);
            if (ok)
                printf("  0x%02X -> unknown device, WHO_AM_I = 0x%02X\n", addr, who);
            else
                printf("  0x%02X -> unknown device, WHO_AM_I read failed\n", addr);
            humidity_addr = addr;  // assume que é o sensor de umidade HMD10
        }
    }

    // ── Verificação do WHO_AM_I do TMP64 ─────────────────────────────────────
    uint8_t tmp64_who = 0;
    if (i2c_read_reg(TMP64_ADDR, REG_WHO_AM_I, &tmp64_who, 1)) {
        printf("TMP64 WHO_AM_I = 0x%02X %s\n",
            tmp64_who, (tmp64_who == TMP64_WHO_VAL) ? "OK" : "ERRO (valor inesperado!)");
    }
    else {
        printf("TMP64 not responding!\n");
    }

    // ── WHO_AM_I do sensor de umidade ─────────────────────────────────────────
    if (humidity_addr) {
        uint8_t hum_who = 0;
        if (i2c_read_reg(humidity_addr, REG_WHO_AM_I, &hum_who, 1))
            printf("Humidity sensor (0x%02X) WHO_AM_I = 0x%02X\n", humidity_addr, hum_who);
        else
            printf("Humidity sensor (0x%02X) WHO_AM_I read failed\n", humidity_addr);
    }
    else {
        printf("No humidity sensor found on bus.\n");
    }

    // ── Loop de leitura a 1 Hz (não bloqueante) ───────────────────────────────
    // Usa io.millis() para temporização, evitando busy-wait (requisito do exercício).
    static constexpr uint32_t READ_INTERVAL_MS = 1000;
    uint32_t last_read_ms = io.millis();

    while (true) {
        const uint32_t now = io.millis();
        // Verifica se já passou 1 segundo; se não, continua o loop sem bloquear
        if (now - last_read_ms < READ_INTERVAL_MS) continue;
        last_read_ms = now;

        // ── Leitura de temperatura ────────────────────────────────────────────
        // TEMP_RAW: int32_t big-endian de 4 bytes em mili-°C (datasheet TMP64)
        // Divide por 1000 para obter °C com 3 casas decimais
        uint8_t temp_buf[4] = {};
        if (i2c_read_reg(TMP64_ADDR, REG_DATA, temp_buf, 4)) {
            // Reconstrói o int32_t a partir dos 4 bytes em ordem big-endian (MSB primeiro)
            const int32_t raw_mc =
                (int32_t)(((uint32_t)temp_buf[0] << 24) |
                    ((uint32_t)temp_buf[1] << 16) |
                    ((uint32_t)temp_buf[2] << 8) |
                    (uint32_t)temp_buf[3]);
            const float temp_c = raw_mc / 1000.0f;
            printf("[TEMP] %.3f C\n", temp_c);
            display_temperature(io, temp_c);  // atualiza LCD linha 0 (reg 6-7)
        }
        else {
            printf("[TEMP] read failed\n");
        }

        // ── Leitura de umidade ────────────────────────────────────────────────
        // HUM_RAW: int32_t big-endian de 4 bytes em mili-%RH (datasheet HMD10)
        // Divide por 1000 para obter %RH com 3 casas decimais
        if (humidity_addr) {
            uint8_t hum_buf[4] = {};
            if (i2c_read_reg(humidity_addr, REG_DATA, hum_buf, 4)) {
                // Reconstrói o int32_t a partir dos 4 bytes em ordem big-endian (MSB primeiro)
                const int32_t raw_mh =
                    (int32_t)(((uint32_t)hum_buf[0] << 24) |
                        ((uint32_t)hum_buf[1] << 16) |
                        ((uint32_t)hum_buf[2] << 8) |
                        (uint32_t)hum_buf[3]);
                const float hum_pct = raw_mh / 1000.0f;
                printf("[HUM]  %.3f %%RH\n", hum_pct);
                display_humidity(io, hum_pct);  // atualiza LCD linha 1 (reg 4-5)
            }
            else {
                printf("[HUM]  read failed\n");
            }
        }
    }
}