#ifndef ANALISADOR_NODE_H
#define ANALISADOR_NODE_H

/*
 * Medidor de ocupação de canais, NRF24L01+ com ESP32.
 *
 * Varre a banda de 2,4 GHz e envia a ocupação por canal (0 a 100%) em CSV pela serial.
 *
 * Ligação (NRF24L01+ -> ESP32):
 *   VCC  -> 3.3 V      GND  -> GND
 *   CE   -> GPIO 22    CSN  -> GPIO 21
 *   SCK  -> GPIO 18    MOSI -> GPIO 23    MISO -> GPIO 19
 *
 * Alerta ao mestre: com as funções em placas separadas, o GPIO 4 (saída) deste
 * nó liga ao GPIO 4 do mestre (entrada), com GND comum. Com mestre e medidor na
 * mesma placa, o alerta usa uma flag compartilhada em vez do GPIO, via
 * analisador_set_alert_sink() e analisador_set_chq_sink(). Ver o README.
 *
 * O alerta e a máscara vêm da ocupação por canal com histerese
 * (shared/channel_quality.h). O detector adaptativo abaixo é só telemetria.
 *
 * Saída CSV (115200 baud, sem cabeçalho; a telemetria usa linhas iniciadas por @):
 *   <ch0_%>,<ch1_%>,...,<ch125_%>
 */

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include "../../shared/hopping.h"
#include "../../shared/channel_quality.h"
#include "../../shared/telemetry.h"

// Pinagem standalone (uma função por placa, barramento único): CE/CSN/SCK/MISO/MOSI
// abaixo. Numa Placa A combinada, o VSPI
// pertence ao mestre -- o analisador usa o barramento HSPI (PIN_*_HSPI),
// selecionado em analisador_setup() quando algum sink
// (analisador_set_alert_sink() ou analisador_set_chq_sink()) já foi registrado
// antes da chamada.
#define PIN_CE 22
#define PIN_CSN 21
#define PIN_SCK 18
#define PIN_MISO 19
#define PIN_MOSI 23

#define PIN_CE_HSPI 16
#define PIN_CSN_HSPI 15
#define PIN_SCK_HSPI 4
#define PIN_MISO_HSPI 2
#define PIN_MOSI_HSPI 17

// Pino de alerta para o mestre: HIGH enquanto há ataque ativo, LOW caso contrário.
// Usado quando nenhum sink alternativo é registrado via
// analisador_set_alert_sink() (mestre e medidor na mesma placa). Ver o README.
// O GPIO 4 também é o SCK do barramento HSPI usado pelo medidor quando as duas
// funções dividem a placa, por isso o pinMode() só roda no modo separado.
#define PIN_ALERT 4

// 1 = varre apenas ch 2–80 (atualização mais rápida)
// 0 = varredura completa de 126 canais (2400–2525 MHz)
#define FAST_SCAN 0

#define FAST_CH_MIN 2
#define FAST_CH_MAX 80

static const uint8_t ATTACK_STREAK_N = 2;   // ciclos candidatos consecutivos (debounce final, leve -- ver baseline adaptativo abaixo)
static const uint8_t ATTACK_MIN_CHANNELS = 1; // canais de HOPPING_CHANNELS comprometidos simultaneamente p/ candidato

static const int NUM_CHANNELS = 126;
static const int SCAN_SAMPLES = 10;
static const int PLL_DWELL_US = 130;

// Baseline adaptativo por canal. Cada canal aprende o próprio "normal" (média
// móvel lenta, `g_baseline`) e a própria variabilidade típica (desvio absoluto
// médio, `g_mad`). Assim, um canal com Wi-Fi ou Bluetooth presente o tempo todo
// só tem a baseline mais alta e não conta como suspeito. Um canal vira candidato
// a comprometido quando o valor atual passa de ADAPTIVE_K desvios acima da
// própria baseline e também de uma margem absoluta mínima (ADAPTIVE_MIN_ABS_DEV).
// É o mesmo princípio de um detector CFAR, aplicado no tempo em vez de entre
// canais vizinhos.
//
// A persistência usa uma janela deslizante de votos (ADAPTIVE_VOTES candidatos
// nas últimas ADAPTIVE_WINDOW varreduras), mantida em um buffer circular por
// canal (`g_vote_history`) e uma contagem corrente (`g_vote_count`). Isso
// separa rajadas isoladas de ruído de uma ocupação recorrente.
//
// A baseline só se adapta enquanto o canal não está marcado como comprometido,
// para que uma ocupação sustentada não seja aprendida como o novo normal.
// Os parâmetros abaixo foram ajustados empiricamente.
static const float ADAPTIVE_ALPHA = 0.1f;         // velocidade de adaptação da baseline/mad
static const float ADAPTIVE_K = 3.0f;             // desvios (em unidades de mad) acima da baseline p/ candidato
static const float ADAPTIVE_MIN_ABS_DEV = 10.0f;  // margem absoluta minima (pontos percentuais) p/ candidato
static const float ADAPTIVE_MIN_DEV_FLOOR = 3.0f; // piso de g_mad -- evita explosão do score em canal parado
static const uint8_t ADAPTIVE_WINDOW = 60;        // tamanho da janela deslizante (em sweeps)
static const uint8_t ADAPTIVE_VOTES = 5;          // votos exigidos dentro da janela p/ declarar comprometido

static SPIClass analisador_hspi(HSPI);
static RF24 analisador_radio(PIN_CE, PIN_CSN);
static int channelData[NUM_CHANNELS];

// Estado do baseline adaptativo por canal -- ver comentário acima
// (ADAPTIVE_*). float é seguro aqui: nada disto é tocado por interrupção
// nem compartilhado com outra task. Só sai a telemetria (tlm_printf).
static float g_baseline[NUM_CHANNELS];
static float g_mad[NUM_CHANNELS];
static bool g_primed[NUM_CHANNELS];
static bool g_channel_compromised[NUM_CHANNELS];
// Janela deslizante de votos (candidato sim/não) por canal, buffer
// circular + contagem corrente mantida em O(1) por ciclo.
static bool g_vote_history[NUM_CHANNELS][ADAPTIVE_WINDOW];
static uint8_t g_vote_write_idx[NUM_CHANNELS];
static uint8_t g_vote_count[NUM_CHANNELS];

static uint8_t g_attack_streak = 0;
static bool g_attack_active = false; // só telemetria (CFAR)

// Este estado decide o alerta e a máscara ao mestre.
static ChannelQualityState g_analisador_chq;
static bool g_chq_alert_active = false; // (máscara != 0), borda -> alert_on/alert_off

// Sink alternativo do alerta de ataque: quando
// registrado (Placa A combinada, mestre+analisador na mesma placa), grava
// numa flag compartilhada em vez do GPIO físico. Default (nullptr) preserva
// o comportamento standalone via digitalWrite(PIN_ALERT, ...).
static void (*g_analisador_alert_sink)(bool) = nullptr;

// Sink da máscara de 16 bits (bit i =
// HOPPING_CHANNELS[i] degradado) na placa combinada. Sem ele (placas separadas) o
// booleano (máscara != 0) vai pelo pino PIN_ALERT, como antes.
static void (*g_analisador_chq_sink)(uint16_t) = nullptr;

static void analisador_set_alert_sink(void (*sink)(bool))
{
    g_analisador_alert_sink = sink;
}

static void analisador_set_chq_sink(void (*sink)(uint16_t))
{
    g_analisador_chq_sink = sink;
}

// Placa combinada = qualquer sink registrado: GPIO 4 é o SCK do HSPI do
// analisador, então nunca mexe em PIN_ALERT.
static bool analisador_is_combined()
{
    return g_analisador_alert_sink != nullptr || g_analisador_chq_sink != nullptr;
}

static void setAlertPin(bool active)
{
    if (g_analisador_alert_sink)
        g_analisador_alert_sink(active);
    else if (!g_analisador_chq_sink)
        digitalWrite(PIN_ALERT, active ? HIGH : LOW);
}

static void configureReceiver(RF24 &r)
{
    r.setAutoAck(false);
    r.stopListening();
    r.setPALevel(RF24_PA_MIN);
    r.setDataRate(RF24_1MBPS);
}

static int measureChannel(uint8_t ch)
{
    analisador_radio.setChannel(ch);
    delayMicroseconds(PLL_DWELL_US);

    int hits = 0;
    for (int s = 0; s < SCAN_SAMPLES; s++)
    {
        analisador_radio.startListening();
        delayMicroseconds(PLL_DWELL_US);
        if (analisador_radio.testCarrier())
            hits++;
        analisador_radio.stopListening();
    }

    return (hits * 100) / SCAN_SAMPLES;
}

// Atualiza o baseline adaptativo de UM canal com a leitura atual --
// ver o bloco de comentário em ADAPTIVE_* para a lógica completa.
static inline void updateAdaptiveBaseline(int ch, int reading)
{
    float v = (float)reading;

    if (!g_primed[ch])
    {
        g_baseline[ch] = v;
        g_mad[ch] = ADAPTIVE_MIN_DEV_FLOOR;
        g_primed[ch] = true;
        return;
    }

    float dev = v - g_baseline[ch];
    float score = dev / g_mad[ch];
    bool candidate = (score > ADAPTIVE_K) && (dev > ADAPTIVE_MIN_ABS_DEV);

    // Janela deslizante literal (buffer circular + contagem em O(1)):
    // substitui o voto mais antigo pelo atual e ajusta g_vote_count sem
    // precisar re-somar o buffer inteiro a cada ciclo.
    uint8_t idx = g_vote_write_idx[ch];
    bool evicted = g_vote_history[ch][idx];
    g_vote_history[ch][idx] = candidate;
    g_vote_write_idx[ch] = (uint8_t)((idx + 1) % ADAPTIVE_WINDOW);
    if (evicted && !candidate)
        g_vote_count[ch]--;
    else if (!evicted && candidate)
        g_vote_count[ch]++;
    g_channel_compromised[ch] = g_vote_count[ch] >= ADAPTIVE_VOTES;

    // Só deixa a baseline se adaptar quando o canal NÃO está marcado
    // como comprometido -- senão um ataque sustentado seria lentamente
    // "aprendido" como o novo normal.
    if (!g_channel_compromised[ch])
    {
        g_baseline[ch] += ADAPTIVE_ALPHA * (v - g_baseline[ch]);
        float abs_dev = fabsf(v - g_baseline[ch]);
        g_mad[ch] += ADAPTIVE_ALPHA * (abs_dev - g_mad[ch]);
        if (g_mad[ch] < ADAPTIVE_MIN_DEV_FLOOR)
            g_mad[ch] = ADAPTIVE_MIN_DEV_FLOOR;
    }
}

static void scanSpectrum()
{
#if FAST_SCAN
    for (int i = 0; i < NUM_CHANNELS; i++)
        channelData[i] = 0;

    for (int ch = FAST_CH_MIN; ch <= FAST_CH_MAX; ch++)
    {
        channelData[ch] = measureChannel((uint8_t)ch);
        updateAdaptiveBaseline(ch, channelData[ch]);
    }
#else
    for (int ch = 0; ch < NUM_CHANNELS; ch++)
    {
        channelData[ch] = measureChannel((uint8_t)ch);
        updateAdaptiveBaseline(ch, channelData[ch]);
    }
#endif
}

// Conta quantos dos 16 canais de HOPPING_CHANNELS o baseline adaptativo
// (updateAdaptiveBaseline(), chamado por scanSpectrum() a cada canal)
// marcou como comprometido neste ciclo, e monta a máscara correspondente
// (bit i = 1 -> HOPPING_CHANNELS[i] comprometido). É evidência de RF local do
// analisador.
static uint16_t computeCompromisedMask(uint8_t *out_count)
{
    uint16_t mask = 0;
    uint8_t count = 0;
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        if (g_channel_compromised[HOPPING_CHANNELS[i]])
        {
            mask |= (uint16_t)(1u << i);
            count++;
        }
    }
    *out_count = count;
    return mask;
}

// Declara "ataque ativo" quando pelo menos ATTACK_MIN_CHANNELS canais de
// HOPPING_CHANNELS estão simultaneamente marcados como comprometidos
// pelo baseline adaptativo (updateAdaptiveBaseline(), por canal -- ver
// bloco ADAPTIVE_* acima), por ATTACK_STREAK_N ciclos seguidos.
// É só telemetria (cfar_on/cfar_off) e não aciona o alerta. Emite o mapa de canais comprometidos (`chmap`) a cada ciclo.
static void classifyAttack()
{
    uint8_t compromised_count = 0;
    uint16_t mask = computeCompromisedMask(&compromised_count);

    tlm_printf("analisador", "chmap", "mask=0x%04X;count=%u", mask, compromised_count);

    // O alerta vem de classifyChannelQuality(). Este detector é só telemetria
    // (cfar_on/cfar_off).
    bool candidate = compromised_count >= ATTACK_MIN_CHANNELS;

    if (candidate)
    {
        g_attack_streak++;
        if (g_attack_streak >= ATTACK_STREAK_N && !g_attack_active)
        {
            g_attack_active = true;
            tlm_printf("analisador", "cfar_on", "count=%u;mask=0x%04X", compromised_count, mask);
        }
    }
    else
    {
        g_attack_streak = 0;
        if (g_attack_active)
        {
            g_attack_active = false;
            tlm_event("analisador", "cfar_off");
        }
    }
}

// Alimenta a janela com a varredura, avalia a histerese e entrega a telemetria
// `chq`, a máscara ao sink e (máscara != 0) o alerta.
static void classifyChannelQuality()
{
    // occ[i] = % (0..100) das leituras de testCarrier() acesas no canal
    uint8_t occ[TABLE_SIZE];
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        int v = channelData[HOPPING_CHANNELS[i]];
        occ[i] = (uint8_t)(v < 0 ? 0 : (v > 100 ? 100 : v));
    }

    chq_push_sweep(g_analisador_chq, occ);
    uint16_t mask = chq_degraded_mask(g_analisador_chq);

    // Até 3 canais de maior ocupação média (canal RF:ocupação), só média > 0.
    char top[48];
    int pos = 0;
    top[0] = '\0';
    bool used[TABLE_SIZE] = {false};
    for (uint8_t n = 0; n < 3; n++)
    {
        int best = -1;
        uint8_t best_mean = 0;
        for (uint8_t i = 0; i < TABLE_SIZE; i++)
        {
            uint8_t m = chq_mean(g_analisador_chq, i);
            if (!used[i] && m > best_mean)
            {
                best = i;
                best_mean = m;
            }
        }
        if (best < 0)
            break;
        used[best] = true;
        pos += snprintf(top + pos, sizeof(top) - (size_t)pos, "%s%u:%u", n ? "," : "", HOPPING_CHANNELS[best], best_mean);
    }
    tlm_printf("analisador", "chq", "mask=0x%04X;top=%s", mask, top);

    if (g_analisador_chq_sink)
        g_analisador_chq_sink(mask);

    bool alert = (mask != 0);
    if (alert != g_chq_alert_active)
    {
        g_chq_alert_active = alert;
        setAlertPin(alert);
        if (alert)
        {
            guarded_printf("[ALERTA] Canais degradados=%u mask=0x%04X\n", mask_popcount16(mask), mask);
            tlm_printf("analisador", "alert_on", "count=%u;mask=0x%04X", mask_popcount16(mask), mask);
        }
        else
        {
            guarded_println("[ALERTA] Canais voltaram ao normal.");
            tlm_event("analisador", "alert_off");
        }
    }
}

static void sendCSV()
{
    // Monta a linha inteira num buffer local e imprime de uma vez só: um
    // guarded_print() por número libera o lock entre cada chamada, e a outra task
    // (mestre, na Placa A combinada) poderia intercalar sua própria linha no meio
    // do CSV.
    char line[NUM_CHANNELS * 4 + 1];
    int pos = 0;
    pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "%d", channelData[0]);
    for (int i = 1; i < NUM_CHANNELS && pos < (int)sizeof(line) - 8; i++)
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, ",%d", channelData[i]);
    guarded_println(line);
}

static void analisador_setup()
{
    bool combined_mode = analisador_is_combined();
    // Na placa combinada, o mestre já iniciou a serial e está imprimindo em outro
    // núcleo, então ela não é reinicializada aqui.
    if (!combined_mode)
        Serial.begin(115200);
    delay(2000);

    guarded_println("\n=== TCC Analisador v1 — Espectro 2.4 GHz ===");

    chq_reset(g_analisador_chq);

    if (!combined_mode)
    {
        pinMode(PIN_ALERT, OUTPUT);
        digitalWrite(PIN_ALERT, LOW);
    }

    if (combined_mode)
        analisador_hspi.begin(PIN_SCK_HSPI, PIN_MISO_HSPI, PIN_MOSI_HSPI, PIN_CSN_HSPI);
    else
        SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);

    bool radioOK = false;
    for (int attempt = 1; attempt <= 5; attempt++)
    {
        bool began = combined_mode
                         ? analisador_radio.begin(&analisador_hspi, PIN_CE_HSPI, PIN_CSN_HSPI)
                         : analisador_radio.begin();
        if (began)
        {
            radioOK = true;
            break;
        }
        guarded_printf("radio.begin() falhou, tentativa %d/5...\n", attempt);
        delay(500);
    }

    if (!radioOK || !analisador_radio.isChipConnected())
    {
        while (true)
        {
            guarded_println("[ERRO] NRF24L01 nao detectado. Verifique fiação e 3.3V.");
            delay(3000);
        }
    }

    configureReceiver(analisador_radio);

#if FAST_SCAN
    guarded_printf("Modo: FAST_SCAN (ch %d–%d, 2402–2480 MHz)\n", FAST_CH_MIN, FAST_CH_MAX);
#else
    guarded_println("Modo: FULL (ch 0–125, 2400–2525 MHz)");
#endif
    guarded_println("Enviando CSV: ch0,ch1,...,ch125 (atividade 0–100%)\n");
    tlm_event("analisador", "boot");
}

static void analisador_loop()
{
    scanSpectrum();
    classifyAttack();        // só telemetria
    classifyChannelQuality(); // decide alerta e máscara
    sendCSV();
}

#endif // ANALISADOR_NODE_H
