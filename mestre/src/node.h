#ifndef MESTRE_NODE_H
#define MESTRE_NODE_H

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <printf.h> // Necessário para o printDetails()
#include <string.h>
#include <ctype.h>
#include "../../shared/hopping.h"
#include "../../shared/control_policy.h"
#include "../../shared/channel_quality.h"
#include "../../shared/protocol.h"
#include "../../shared/time_sync.h"
#include "../../shared/pairing.h"
#include "../../shared/telemetry.h"
#include "../../shared/radio_diag.h"

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

// -------------------------------------------------------------
// Nó mestre (transmissor)
// -------------------------------------------------------------

// CE:   GPIO 22
// CSN:  GPIO 21
// SCK:  GPIO 18
// MOSI: GPIO 23
// MISO: GPIO 19
// VCC:  3.3V
// GND:  GND

// Pinos do SPI para o ESP32 (Forçando VSPI)
#define PIN_CE 22
#define PIN_CSN 21

#define PIN_SCK 18
#define PIN_MISO 19
#define PIN_MOSI 23

// Pino de alerta vindo do analisador:
// HIGH enquanto o alerta está ativo, LOW caso contrário. Usado como default
// quando nenhuma fonte alternativa é registrada via
// mestre_set_alert_source() (mestre e medidor na mesma placa). Ver o README.
#define PIN_ALERT_IN 4

// RF24Diag (shared/radio_diag.h) em vez de RF24 puro: só acrescenta um leitor
// público de registrador sobre o mesmo objeto, sem mudar o comportamento.
static RF24Diag mestre_radio(PIN_CE, PIN_CSN);

// Tempo de espera após trocar de canal, antes de medir a atividade dele.
// Os 130 us nominais do datasheet não bastam para o PLL assentar após um
// salto grande de frequência nestes módulos (mesmo motivo do
// delayMicroseconds(500) em mestre_loop()). Com tempo menor, a medição lê
// atividade espúria e enviesa measure_and_pick_candidate() a favor do
// candidato 0, o canal em que o rádio já estava.
static const uint32_t PAIR_MEASURE_DWELL_US = 500;

// Fonte alternativa do alerta: quando registrada (mestre e medidor na mesma
// placa), lê uma flag compartilhada em vez do GPIO físico. O default (nullptr)
// preserva o comportamento standalone via digitalRead(PIN_ALERT_IN).
//
// Deve ser chamado antes de mestre_setup(): tanto o guard de
// pinMode(PIN_ALERT_IN) quanto o do blink de LED_BUILTIN (GPIO 2 é o MISO do
// HSPI usado pelo nó secundário na placa combinada) são decididos uma única
// vez em mestre_setup().
static bool (*g_mestre_alert_source)() = nullptr;

static void mestre_set_alert_source(bool (*source)())
{
    g_mestre_alert_source = source;
}

// Fonte da máscara de canais degradados do
// analisador (bit i = HOPPING_CHANNELS[i]) na placa combinada. Registrada: o
// mestre funde a máscara com a evidência de ack e usa a política de reseed por
// qualidade. Sem ela: reseed na borda do alerta.
// Registrar ANTES de mestre_setup().
static uint16_t (*g_mestre_chq_source)() = nullptr;

static void mestre_set_chq_source(uint16_t (*source)())
{
    g_mestre_chq_source = source;
}

// Placa combinada = qualquer fonte registrada: sem pino de alerta nem blink de
// LED_BUILTIN (GPIO 2 é MISO do HSPI).
static bool mestre_is_combined()
{
    return g_mestre_alert_source != nullptr || g_mestre_chq_source != nullptr;
}

/**
 * Lê a seed do console serial (0-100). Janela curta, com tempo limite: se
 * nada for digitado dentro de SEED_WAIT_WINDOW_MS, assume SEED_DEFAULT,
 * para setup() nunca travar sem operador.
 */
static uint16_t g_seed = 0;
static bool g_seed_initialized = false;
static unsigned long g_seed_send_time = 0;

// Declarada aqui (em vez de junto do resto do
// "Estado de pareamento" mais abaixo) porque handle_mestre_command()
// ("seed <n>") já precisa dela antes desse ponto do arquivo.
static bool g_link_established = false;

// Forward decl -- wait_for_seed_window() (abaixo) repassa linhas
// nao-numericas pro mesmo tratador de comandos usado depois do boot (ver
// comentario no "else" abaixo); handle_mestre_command() só é definida mais
// adiante no arquivo.
static void handle_mestre_command(char *line);
static bool try_handle_hopset(char *line);

static bool is_all_digits(const char *s)
{
    if (!s || *s == '\0')
        return false;
    for (const char *p = s; *p; p++)
        if (!isdigit((unsigned char)*p))
            return false;
    return true;
}

static void wait_for_seed_window()
{
    guarded_println("[MESTRE] === CONFIGURAÇÃO DE SEED ===");
    guarded_printf("[MESTRE] Digite a seed desejada (0-100) e pressione ENTER (janela de %lu ms, default=%u):\n",
                  SEED_WAIT_WINDOW_MS, SEED_DEFAULT);

    unsigned long start = millis();
    while (millis() - start < SEED_WAIT_WINDOW_MS)
    {
        if (Serial.available())
        {
            String input = Serial.readStringUntil('\n');
            input.trim();

            if (input.length() == 0)
            {
                // Linha vazia -- nada a fazer.
            }
            else if (is_all_digits(input.c_str()))
            {
                int value = input.toInt();
                if (value >= 0 && value <= 100)
                {
                    g_seed = (uint16_t)value;
                    g_seed_initialized = true;
                    guarded_printf("[MESTRE] Seed configurada: %u\n", g_seed);
                    return;
                }
                guarded_printf("[MESTRE] Valor inválido: %d. Digite um valor entre 0 e 100.\n", value);
            }
            else
            {
                // Uma linha não numérica (por exemplo "regs") não pode virar
                // seed 0: String::toInt() do Arduino retorna 0 para entrada
                // inválida, e 0 é uma seed válida, então a troca seria
                // silenciosa. A linha é repassada ao tratador de comandos
                // normal (handle_mestre_command(), o mesmo de "regs",
                // "mode fixed" etc. usado depois do boot).
                char buf[32];
                input.toCharArray(buf, sizeof(buf));
                handle_mestre_command(buf);
            }
        }
        delay(10);
    }

    g_seed = SEED_DEFAULT;
    g_seed_initialized = true;
    guarded_printf("[MESTRE] Nenhuma seed digitada a tempo. Usando default: %u\n", g_seed);
}

// Modo de canal fixo: "mode fixed" trava o canal de dados em
// TEST_FIXED_CHANNEL e desativa reseed/blacklist, sem nenhuma adaptação.
// "mode hopping" volta ao comportamento normal (default).
static bool g_fixed_channel_mode = false;

// "mitigation off" desativa só a reação (reseed/blacklist), sem desativar o
// salto em si, e é ortogonal a g_fixed_channel_mode. Combinações válidas:
// canal fixo, salto sem mitigação e salto com mitigação (default).
static bool g_mitigation_enabled = true;

// O comando "reset" força reset_to_pairing() (definida mais abaixo) por
// serial, sem reiniciar a placa: zera g_channel_mask, g_channel_fail e
// g_channel_blacklisted_since e força o re-pareamento.
static void reset_to_pairing(bool clear_blacklist = false);

// Buffer de acumulação da linha de comando digitada na serial.
static char g_cmd_buf[32];
static uint8_t g_cmd_len = 0;

// Trata um comando digitado na serial. O comando "seed <n>" só tem efeito
// antes do enlace fechar, porque a seed vai dentro da própria sonda e, uma vez
// aceita pelo ack, já está em uso no salto. Trocar depois disso dessincronizaria
// o cálculo de canal entre os dois lados. A nova seed vale para a próxima
// tentativa de pareamento. Para trocar a seed no meio de uma sessão ativa, é
// preciso reiniciar a placa.
static void handle_mestre_command(char *line)
{
    while (*line == ' ' || *line == '\t')
        line++;

    if (strncmp(line, "seed ", 5) == 0)
    {
        if (g_link_established)
        {
            guarded_println("[MESTRE] Enlace já estabelecido nesta sessão; reinicie para trocar a seed.");
            return;
        }
        int value = atoi(line + 5);
        if (value >= 0 && value <= 100)
        {
            g_seed = (uint16_t)value;
            guarded_printf("[MESTRE] Seed atualizada via comando: %u\n", g_seed);
        }
        else
        {
            guarded_printf("[MESTRE] Valor de seed inválido: %d\n", value);
        }
    }
    else if (strcmp(line, "mode fixed") == 0)
    {
        g_fixed_channel_mode = true;
        tlm_event("mestre", "mode_fixed");
        guarded_printf("[MESTRE] Modo fixo: canal travado em %u (sem hopping, sem reseed/blacklist)\n", TEST_FIXED_CHANNEL);
    }
    else if (strcmp(line, "mode hopping") == 0)
    {
        g_fixed_channel_mode = false;
        tlm_event("mestre", "mode_hopping");
        guarded_println("[MESTRE] Modo hopping normal restaurado.");
    }
    else if (strcmp(line, "mitigation off") == 0)
    {
        g_mitigation_enabled = false;
        tlm_event("mestre", "mitigation_off");
        guarded_println("[MESTRE] Mitigação (reseed/blacklist) desativada -- hopping continua normal.");
    }
    else if (strcmp(line, "mitigation on") == 0)
    {
        g_mitigation_enabled = true;
        tlm_event("mestre", "mitigation_on");
        guarded_println("[MESTRE] Mitigação (reseed/blacklist) reativada (default).");
    }
    else if (strcmp(line, "reset") == 0)
    {
        guarded_println("[MESTRE] Reset solicitado via comando -- voltando ao pareamento.");
        // O reset por comando do operador zera a blacklist, ao contrário do
        // reset causado por perda de enlace, que a preserva. Assim o estado
        // anterior não é herdado.
        reset_to_pairing(true);
    }
    else if (strcmp(line, "regs") == 0)
    {
        // Dump de registradores sob demanda, sem mudar nenhum estado. Serve
        // para comparar com o dump automático de boot e de entrada em
        // pareamento.
        tlm_radio_regs("mestre", mestre_radio, "cmd");
        guarded_println("[MESTRE] Registradores do radio despejados (e=regs;why=cmd).");
    }
    // Caracterização: "hopset <n>" força o enlace a saltar só nos primeiros N
    // canais da tabela (ver try_handle_hopset(), definida depois das globais
    // de controle que ela usa).
    else if (try_handle_hopset(line))
    {
        // Tratado em try_handle_hopset().
    }
    else
    {
        guarded_printf("[MESTRE] Comando desconhecido: %s\n", line);
    }
}

static void process_mestre_serial()
{
    while (Serial.available())
    {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            if (g_cmd_len > 0)
            {
                g_cmd_buf[g_cmd_len] = '\0';
                handle_mestre_command(g_cmd_buf);
                g_cmd_len = 0;
            }
            continue;
        }
        if (g_cmd_len < sizeof(g_cmd_buf) - 1)
            g_cmd_buf[g_cmd_len++] = c;
        else
            g_cmd_len = 0;
    }
}

// ---- Estado de pareamento ----
// g_link_established é declarada mais acima (perto de g_seed/wait_for_seed_window())
// -- handle_mestre_command() (comando "seed <n>") precisa dela antes deste
// ponto do arquivo.
static uint8_t g_pair_channel = PAIRING_CANDIDATES[0];
static bool g_camping = false;
static unsigned long g_pair_camp_start = 0;
static unsigned long g_last_link_try = 0;

// Nonce de sessão da
// tentativa de pareamento corrente -- novo a cada acampamento
// (esp_random(), gerado em pick_new_pair_channel()), carregado em toda
// LinkProbeV2 desta janela. Só um LinkAckV2 que ecoe este nonce (junto com
// a seed corrente e PAIRING_PROTO_VER) é aceito como fechamento do
// handshake -- ver pair_accept_ack_mestre() em shared/pairing.h.
static uint16_t g_pair_nonce = 0;

// "Blacklist de pareamento" -- mesma
// lógica de update_channel_mask(), aplicada aos 8
// PAIRING_CANDIDATES em vez dos 16 HOPPING_CHANNELS. g_candidate_mask usa
// só os 8 bits baixos (bit i = 1 -> PAIRING_CANDIDATES[i] disponível pra
// medir/acampar). g_pair_round é o "relógio lógico" aqui (não existe
// hop_counter antes de parear) -- incrementado a cada resultado de
// tentativa (sucesso ou falha) registrado em note_candidate_result().
static uint16_t g_candidate_mask = (1u << PAIRING_CANDIDATE_COUNT) - 1;
static uint8_t g_candidate_fail[PAIRING_CANDIDATE_COUNT] = {0};
static uint32_t g_candidate_quarantined_since[PAIRING_CANDIDATE_COUNT] = {0};
static uint32_t g_pair_round = 0;
static uint8_t g_camped_idx = 0; // índice (em PAIRING_CANDIDATES) do candidato atual, p/ penalizar/confirmar

// Evidência da tentativa de
// pareamento CORRENTE no candidato acampado -- usadas por
// reset_to_pairing() pra decidir se o candidato deve ser penalizado (ver
// note_candidate_result()). Regra: só conta falha quando houve ack válido
// (evidência de presença do escravo) E o enlace não chegou a confirmar
// dado real antes de cair; um acampamento sem nenhuma resposta não
// penaliza. Zeradas a cada novo acampamento
// (pick_new_pair_channel()).
static bool g_pair_link_ack_received = false; // ack válido aceito nesta tentativa
static bool g_pair_data_confirmed = false;    // primeiro FragmentAck já confirmou dado real

// Contadores da janela de espera no canal corrente. São zerados a cada nova
// espera (pick_new_pair_channel()) e emitidos como "e=pair_stats" quando a
// janela termina (por timeout ou por sucesso). Distinguir "nenhum pacote
// chegou" (rx_total=0) de "chegou algo que não era o ack esperado"
// (rx_other>0) permite diagnosticar a falha.
static uint16_t g_pair_probes_ok = 0;
static uint16_t g_pair_probes_fail = 0;
static uint16_t g_pair_rx_total = 0;
static uint16_t g_pair_rx_link_ack = 0;
static uint16_t g_pair_rx_other = 0;
// LinkAckV2 bem formado (tipo
// e tamanho certos) mas com nonce/seed/ver que não batem com a tentativa
// corrente -- FIFO antiga, ack de uma sessão anterior, ou escravo em outra
// sessão (ver pair_accept_ack_mestre() em shared/pairing.h).
static uint16_t g_pair_stale_ack = 0;
// Quantas vezes o flush_rx() do início da espera em um canal
// (pick_new_pair_channel()) encontrou a FIFO não vazia, o que indica FIFO
// antiga atravessando a troca de canal ou de estado de pareamento.
static uint16_t g_pair_flushed = 0;
// A linha legível só é impressa na primeira falha de envio de sonda de cada
// janela, para não inundar a serial. A contagem completa (probes_fail) já vai
// para o pair_stats.
static bool g_pair_probe_fail_reported = false;

static void tlm_pair_stats(uint8_t ch, unsigned long window_ms)
{
    tlm_printf("mestre", "pair_stats",
               "ch=%u;probes_ok=%u;probes_fail=%u;rx_total=%u;rx_link_ack=%u;rx_other=%u;stale_ack=%u;flushed=%u;ms=%lu",
               ch, g_pair_probes_ok, g_pair_probes_fail, g_pair_rx_total, g_pair_rx_link_ack,
               g_pair_rx_other, g_pair_stale_ack, g_pair_flushed, window_ms);
}

// ---- Estado de hopping / mensagem ----
static uint16_t g_msg_id = 1;
static uint8_t g_current_fragment = 0;
static uint8_t g_total_fragments = 0;
static uint32_t g_hop_counter = 0;
static unsigned long g_hop_start_at = 0;
// False até o preâmbulo de sincronismo travar o relógio no primeiro ack
// (bootstrap). Enquanto false, o mestre mantém o canal do slot 0 e
// retransmite o fragmento 0. No primeiro ack, a âncora passa a ser o instante
// atual e o salto por tempo começa. Sem isto, o desvio de fase do handshake
// deixaria os dois lados em slots (canais) diferentes permanentemente, sem
// pacote para corrigir. Resetado em reset_to_pairing().
static bool g_time_synced = false;
static uint8_t g_current_channel = PAIRING_CANDIDATES[0];
static uint32_t g_hops_since_ack = 0;

// A falha só é atribuída a um canal (para a blacklist) quando a perda é
// isolada: o hop imediatamente anterior teve ack, ou seja,
// g_hops_since_ack == 1 logo após o incremento deste miss. Perda isolada
// indica canal degradado. Já um dessincronismo (escravo estacionado) produz
// uma rajada de misses: do segundo em diante g_hops_since_ack > 1 e a falha
// não é atribuída, para não penalizar canais bons. O miss ainda conta para
// g_hops_since_ack/LOSS_HOPS; só não vira evidência de canal ruim.
static const uint32_t ATTRIB_MAX_HOPS_SINCE_ACK = 1;

// Índice do canal que o escravo reportou como degradado no último
// FragmentAck (SUSPECT_NONE = nenhum). É a evidência autoritativa, pois o
// escravo vê o canal degradado de forma direta. É consumida logo após o
// ack_ok para forçar o ban do canal certo.
static uint8_t g_rx_suspect_idx = SUSPECT_NONE;

// Histerese anti-thrash. Cada troca de máscara abre uma breve janela em que
// mestre e escravo podem ficar em canais diferentes (sincronização por
// apply_at_hop), causando misses, mais bans e mais trocas. Depois de aplicar
// uma máscara, o mestre não propõe outra por MASK_HYSTERESIS_HOPS hops, o
// que dá tempo para o enlace estabilizar antes de reavaliar.
static uint32_t g_last_mask_change_hop = 0;
// 112 hops correspondem a cerca de 3,5 s de estabilização, a ~30 ms por hop.
static const uint32_t MASK_HYSTERESIS_HOPS = 112;

// ---- Máscara de canais ativos e evidência própria ----
static uint16_t g_channel_mask = 0xFFFF;
static uint8_t g_channel_fail[TABLE_SIZE] = {0};
// Valor de hop_counter em que cada canal foi excluído pela última vez. Só é
// usado enquanto o bit correspondente está em 0 em g_channel_mask (ver
// update_channel_mask() em shared/hopping.h). Zerado em reset_to_pairing()
// junto com g_channel_fail e g_channel_mask, para evitar underflow com o
// g_hop_counter reiniciado.
static uint32_t g_channel_blacklisted_since[TABLE_SIZE] = {0};
static bool g_alert_active = false;
static bool g_reseed_needed = false;

// Janela de miss do enlace por slot (ack em qualquer tentativa = ok), fechada
// a cada THROUGHPUT_WINDOW_HOPS slots. É separada da throughput_window, que
// conta fragmentos e não slots.
static uint32_t g_chq_win_slots = 0;
static uint32_t g_chq_win_miss = 0;
static uint8_t g_chq_post_bl_miss_windows = 0; // janelas consecutivas com miss alto após blacklist
static bool g_chq_reseed_cond_prev = false;    // detector de borda da condição de reseed

// Throughput (fragmentos confirmados por segundo) por janela de
// THROUGHPUT_WINDOW_HOPS hops, a mesma janela de tempo de g_window_size no
// escravo (cerca de 30 ms por hop).
static const uint32_t THROUGHPUT_WINDOW_HOPS = 350;
static uint32_t g_throughput_window_confirmed = 0;
static uint32_t g_throughput_window_hops = 0;
static unsigned long g_throughput_window_start_ms = 0;

// Fila de controle: um pacote pendente por vez (seed tem prioridade sobre
// blacklist). 0 = nenhum.
static uint8_t g_control_pending = 0; // MSG_CTRL_SEED ou MSG_CTRL_BLACKLIST
static uint16_t g_control_seed_value = 0;
static uint16_t g_control_mask_value = 0;
static uint32_t g_control_apply_at = 0;
static uint8_t g_control_retries_left = 0;

static bool g_seed_apply_scheduled = false;
static uint16_t g_seed_apply_value = 0;
static uint32_t g_seed_apply_at = 0;

static bool g_mask_apply_scheduled = false;
static uint16_t g_mask_apply_value = 0;
static uint32_t g_mask_apply_at = 0;

static const char kFullMessage[] = "Mensagem louca enviada em partes durante os saltos FHSS para validar continuidade de comunicaaaa.";

static uint8_t find_channel_index(uint8_t ch)
{
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        if (HOPPING_CHANNELS[i] == ch)
            return i;
    return 0;
}

// -------------------------------------------------------------
// Pareamento: mestre mede atividade e acampa no candidato mais silencioso
// -------------------------------------------------------------
// Só considera candidatos habilitados em g_candidate_mask. Um candidato em
// quarentena (que falhou repetidamente no handshake real, mesmo medindo
// quieto por RPD, ver note_candidate_result()) fica fora da medição e da
// seleção até o cooldown vencer.
static uint8_t measure_and_pick_candidate()
{
    uint8_t best_idx = 255;
    int best_activity = 999;

    for (uint8_t i = 0; i < PAIRING_CANDIDATE_COUNT; i++)
    {
        if (!(g_candidate_mask & (1u << i)))
            continue;

        mestre_radio.setChannel(PAIRING_CANDIDATES[i]);
        mestre_radio.startListening();
        int hits = 0;
        for (uint32_t s = 0; s < PAIR_MEASURE_SAMPLES; s++)
        {
            delayMicroseconds(PAIR_MEASURE_DWELL_US);
            if (mestre_radio.testCarrier())
                hits++;
        }
        mestre_radio.stopListening();

        if (hits < best_activity)
        {
            best_activity = hits;
            best_idx = i;
        }
    }

    // g_candidate_mask nunca deveria chegar a 0 (update_channel_mask() tem a
    // mesma guarda). Se acontecer, volta ao primeiro candidato em vez de ficar
    // sem nenhum.
    return best_idx == 255 ? 0 : best_idx;
}

// Registra o resultado (sucesso ou falha) da última tentativa de pareamento
// no candidato atual e reavalia g_candidate_mask com a mesma função pura
// (update_channel_mask()), agora sobre PAIRING_CANDIDATES. O sucesso é o
// primeiro FragmentAck depois do pareamento (ramo `ack_ok` em mestre_loop()).
// A falha é um ack válido aceito seguido de reset_to_pairing() sem nenhum
// FragmentAck em LOSS_HOPS hops. Uma espera sem nenhuma resposta não chama
// esta função, pois indica escravo ausente e não canal ruim.
static void note_candidate_result(bool success)
{
    uint8_t idx = g_camped_idx;
    if (success)
        g_candidate_fail[idx] = 0;
    else if (g_candidate_fail[idx] < 255)
        g_candidate_fail[idx]++;

    g_pair_round++;
    uint16_t new_mask = update_channel_mask(g_candidate_mask, g_candidate_fail, g_candidate_quarantined_since,
                                             g_pair_round, PAIR_FAIL_THRESHOLD, PAIR_RECOVERY_ROUNDS,
                                             PAIRING_CANDIDATE_COUNT);
    if (new_mask != g_candidate_mask)
    {
        tlm_printf("mestre", "pair_mask", "mask=0x%02X;prev=0x%02X", new_mask, g_candidate_mask);
        g_candidate_mask = new_mask;
    }
}

static void pick_new_pair_channel()
{
    uint8_t idx = measure_and_pick_candidate();
    g_camped_idx = idx;
    g_pair_channel = PAIRING_CANDIDATES[idx];
    g_pair_camp_start = millis();
    g_camping = true;
    // Nova janela de espera: zera os contadores da anterior (já emitidos via
    // tlm_pair_stats() por quem chamou isto).
    g_pair_probes_ok = 0;
    g_pair_probes_fail = 0;
    g_pair_rx_total = 0;
    g_pair_rx_link_ack = 0;
    g_pair_rx_other = 0;
    g_pair_stale_ack = 0;
    g_pair_probe_fail_reported = false;

    // Nova tentativa de candidato -- nenhuma evidência
    // ainda de presença do escravo nem de dado confirmado (ver
    // reset_to_pairing()/note_candidate_result()).
    g_pair_link_ack_received = false;
    g_pair_data_confirmed = false;

    // Nonce novo por acampamento -- identifica esta
    // tentativa perante o escravo (ver shared/pairing.h). esp_random() (HW
    // RNG do ESP32) em vez de random()/rand() -- não precisa ser
    // criptograficamente seguro (não é requisito), só
    // não repetir por coincidência entre tentativas consecutivas.
    g_pair_nonce = (uint16_t)esp_random();

    // measure_and_pick_candidate() liga o receptor (startListening()) em cada
    // candidato avaliado, então um pacote real pode ter caído na FIFO durante
    // a medição. A FIFO é descartada antes da primeira sonda neste canal, e o
    // contador registra se havia algo a descartar.
    g_pair_flushed = mestre_radio.available() ? 1 : 0;
    mestre_radio.flush_rx();

    tlm_printf("mestre", "pair_scan", "ch=%u", g_pair_channel);
}

// Handshake de duas mensagens: a sonda já carrega g_pair_nonce e g_seed, e só
// um LinkAckV2 que ecoe os dois (mais PAIRING_PROTO_VER) fecha o handshake
// (pair_accept_ack_mestre(), shared/pairing.h). Não há troca de seed
// separada: quem chama try_establish_link() agenda o início do salto direto
// no sucesso.
static bool try_establish_link()
{
    LinkProbeV2 probe;
    probe.type = MSG_LINK_PROBE;
    probe.ver = PAIRING_PROTO_VER;
    probe.nonce = g_pair_nonce;
    probe.seed = g_seed;
    probe.mask = g_channel_mask; // blacklist persiste

    mestre_radio.setChannel(g_pair_channel);
    mestre_radio.stopListening();
    // radio_send() em vez de write(): ver shared/protocol.h. RF24::write()
    // nesta versão da biblioteca pode repetir indefinidamente quando
    // TX_DS/TX_DF nunca são setados, por exemplo com o escravo fora do canal
    // na hora da sonda.
    bool sent = radio_send(mestre_radio, &probe, sizeof(probe));
    if (!sent)
    {
        // A falha de radio_send() na sonda é contada em pair_stats, com linha
        // legível só na primeira ocorrência da janela.
        g_pair_probes_fail++;
        if (!g_pair_probe_fail_reported)
        {
            g_pair_probe_fail_reported = true;
            guarded_printf("[MESTRE] Falha ao enviar sonda de pareamento em ch=%u (radio_send).\n", g_pair_channel);
        }
        mestre_radio.startListening();
        return false;
    }
    g_pair_probes_ok++;

    mestre_radio.startListening();
    unsigned long start_wait = millis();
    while (millis() - start_wait < LINK_ACK_WAIT_MS)
    {
        if (!mestre_radio.available())
            continue;

        g_pair_rx_total++;
        uint8_t size = mestre_radio.getDynamicPayloadSize();
        if (size != sizeof(LinkAckV2))
        {
            uint8_t dump[32];
            mestre_radio.read(dump, size);
            g_pair_rx_other++;
            continue;
        }

        LinkAckV2 ack;
        mestre_radio.read(&ack, sizeof(ack));
        if (ack.type != MSG_LINK_ACK)
        {
            g_pair_rx_other++;
            continue;
        }
        g_pair_rx_link_ack++;

        if (pair_accept_ack_mestre(g_pair_nonce, g_seed, ack.ver, ack.nonce, ack.seed))
            return true;

        // Resposta que não pertence à tentativa corrente:
        // ver/nonce/seed não batem -- FIFO antiga, ack de uma tentativa
        // anterior, ou escravo em outra sessão. Descarta e continua
        // sondando (não retorna false aqui -- ainda há tempo dentro de
        // LINK_ACK_WAIT_MS pra um ack válido chegar).
        g_pair_stale_ack++;
    }

    return false;
}

static uint8_t compute_total_fragments()
{
    size_t len = strlen(kFullMessage);
    return (uint8_t)((len + FRAGMENT_DATA_SIZE - 1) / FRAGMENT_DATA_SIZE);
}

static void fill_fragment(FragmentPacket &pkt, uint8_t fragment_index)
{
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = MSG_FRAGMENT;
    pkt.msg_id = g_msg_id;
    pkt.fragment_index = fragment_index;
    pkt.total_fragments = g_total_fragments;
    pkt.hop_counter = g_hop_counter;

    size_t start = (size_t)fragment_index * FRAGMENT_DATA_SIZE;
    size_t msg_len = strlen(kFullMessage);
    size_t remaining = (start < msg_len) ? (msg_len - start) : 0;
    size_t chunk = remaining > FRAGMENT_DATA_SIZE ? FRAGMENT_DATA_SIZE : remaining;
    pkt.payload_len = (uint8_t)chunk;
    if (chunk > 0)
        memcpy(pkt.payload, kFullMessage + start, chunk);
}

static bool wait_fragment_ack(uint8_t expected_fragment, bool &all_complete, uint32_t timeout_ms)
{
    all_complete = false;
    unsigned long start_wait = millis();
    while (millis() - start_wait < timeout_ms)
    {
        if (!mestre_radio.available())
            continue;

        uint8_t sz = mestre_radio.getDynamicPayloadSize();
        if (sz != sizeof(FragmentAck))
        {
            uint8_t dump[32];
            mestre_radio.read(dump, sz);
            continue;
        }

        FragmentAck ack;
        mestre_radio.read(&ack, sizeof(ack));
        if (ack.type == MSG_FRAGMENT_ACK && ack.msg_id == g_msg_id && ack.fragment_index == expected_fragment)
        {
            all_complete = (ack.complete != 0);
            g_rx_suspect_idx = ack.suspect_idx;
            return true;
        }
    }
    return false;
}

static bool wait_control_ack(uint32_t expected_apply_at, uint32_t timeout_ms)
{
    unsigned long start_wait = millis();
    while (millis() - start_wait < timeout_ms)
    {
        if (!mestre_radio.available())
            continue;

        uint8_t sz = mestre_radio.getDynamicPayloadSize();
        if (sz != sizeof(ControlAck))
        {
            uint8_t dump[32];
            mestre_radio.read(dump, sz);
            continue;
        }

        ControlAck ack;
        mestre_radio.read(&ack, sizeof(ack));
        if (ack.type == MSG_CTRL_ACK && ack.apply_at_hop == expected_apply_at)
            return true;
    }
    return false;
}

// -------------------------------------------------------------
// Avaliação contínua de blacklist (exclusão e reinclusão) e gatilho de reseed.
// Sem o sensor de máscara, o reseed é disparado pela borda do alerta; com ele,
// pela política de qualidade de canal.
// -------------------------------------------------------------
static uint16_t compute_candidate_mask()
{
    // O piso de canais ativos só vale com o sensor; sem o sensor (um módulo
    // por placa), min_active=1 preserva o comportamento standalone.
    uint16_t sensor_mask = g_mestre_chq_source ? g_mestre_chq_source() : 0;
    uint8_t min_active = g_mestre_chq_source ? HOP_MIN_ACTIVE_CHANNELS : 1;
    return update_channel_mask(g_channel_mask, g_channel_fail, g_channel_blacklisted_since,
                                g_hop_counter, CHANNEL_FAIL_THRESHOLD, RECOVERY_COOLDOWN_HOPS,
                                TABLE_SIZE, sensor_mask, min_active);
}

// Contabiliza um slot na janela de miss; ao fechar,
// atualiza as janelas consecutivas com miss alto após blacklist aplicada.
static void chq_note_slot(bool acked)
{
    g_chq_win_slots++;
    if (!acked)
        g_chq_win_miss++;
    if (g_chq_win_slots < THROUGHPUT_WINDOW_HOPS)
        return;
    uint8_t miss_pct = (uint8_t)((g_chq_win_miss * 100u) / g_chq_win_slots);
    g_chq_post_bl_miss_windows = chq_update_post_blacklist_miss_windows(
        g_chq_post_bl_miss_windows, g_channel_mask != 0xFFFF, miss_pct);
    g_chq_win_slots = 0;
    g_chq_win_miss = 0;
}

// Zera a janela/contador em reset_to_pairing().
static void chq_reset_miss_window()
{
    g_chq_win_slots = 0;
    g_chq_win_miss = 0;
    g_chq_post_bl_miss_windows = 0;
    // g_chq_reseed_cond_prev fica de fora: zerar causaria um reseed a cada
    // re-pareamento enquanto a banda seguir degradada.
}

// Máscara-alvo efetiva: o valor já agendado (ainda não aplicado por
// apply_scheduled_changes()), quando houver, ou a máscara já aplicada. É
// usada por decide_control_proposal() (shared/control_policy.h) para nunca
// repropor algo idêntico ao que já está a caminho.
static uint16_t effective_channel_mask()
{
    return g_mask_apply_scheduled ? g_mask_apply_value : g_channel_mask;
}

// Caracterização: força uma máscara de N canais (primeiros N bits da tabela)
// e a propaga pelo mesmo mecanismo da blacklist (pacote de controle, ack e
// aplicação nos dois lados). Usar com "mitigation off" para que a blacklist
// automática não a sobrescreva. Retorna true se tratou a linha.
static bool try_handle_hopset(char *line)
{
    if (strncmp(line, "hopset ", 7) != 0)
        return false;
    int n = atoi(line + 7);
    if (n < 1)
        n = 1;
    if (n > TABLE_SIZE)
        n = TABLE_SIZE;
    uint16_t m = (n >= TABLE_SIZE) ? 0xFFFF : (uint16_t)((1u << n) - 1);
    if (g_control_pending == 0)
    {
        g_control_pending = MSG_CTRL_BLACKLIST;
        g_control_mask_value = m;
        g_control_apply_at = g_hop_counter + CONTROL_RETRY_HOPS + CONTROL_APPLY_MARGIN;
        g_control_retries_left = CONTROL_RETRY_HOPS;
        tlm_printf("mestre", "hopset_tx", "n=%d;mask=0x%04X;apply=%lu", n, m, g_control_apply_at);
        guarded_printf("[MESTRE] hopset n=%d mask=0x%04X (propagando; use com mitigation off)\n", n, m);
    }
    else
        guarded_println("[MESTRE] controle pendente; repita o hopset em ~1s");
    return true;
}

static void maybe_enqueue_control()
{
    uint16_t candidate = compute_candidate_mask();
    ControlProposalDecision decision = decide_control_proposal(
        g_control_pending != 0, g_fixed_channel_mode, g_mitigation_enabled,
        g_seed_apply_scheduled, g_mask_apply_scheduled, g_reseed_needed,
        candidate, effective_channel_mask());

    if (decision.kind == ControlProposalKind::kNone)
        return;

    // Histerese anti-thrash -- não propõe nova
    // troca de máscara logo após aplicar uma (deixa o enlace estabilizar).
    // Não afeta seed/reseed (que é resposta a alerta, mais raro e disruptivo).
    if (decision.kind == ControlProposalKind::kBlacklist &&
        (g_hop_counter - g_last_mask_change_hop) < MASK_HYSTERESIS_HOPS)
        return;

    if (decision.kind == ControlProposalKind::kSeed)
    {
        g_control_pending = MSG_CTRL_SEED;
        g_control_seed_value = (uint16_t)random(0, 101);
        g_control_apply_at = g_hop_counter + CONTROL_RETRY_HOPS + CONTROL_APPLY_MARGIN;
        g_control_retries_left = CONTROL_RETRY_HOPS;
        g_reseed_needed = false;
        tlm_printf("mestre", "rekey_tx", "kind=seed;seed=%u;apply=%lu", g_control_seed_value, g_control_apply_at);
        return;
    }

    // ControlProposalKind::kBlacklist
    g_control_pending = MSG_CTRL_BLACKLIST;
    g_control_mask_value = decision.mask_value;
    g_control_apply_at = g_hop_counter + CONTROL_RETRY_HOPS + CONTROL_APPLY_MARGIN;
    g_control_retries_left = CONTROL_RETRY_HOPS;
    tlm_printf("mestre", "rekey_tx", "kind=blacklist;mask=0x%04X;apply=%lu", g_control_mask_value, g_control_apply_at);
}

// Throughput = fragmentos confirmados / segundo,
// numa janela de THROUGHPUT_WINDOW_HOPS hops (mesma janela de PLR do
// escravo) -- conta tanto hops de controle quanto de dados
// no tamanho da janela, mas só fragmentos realmente confirmados (ack_ok)
// no numerador.
static void note_hop_for_throughput(bool fragment_confirmed)
{
    if (g_throughput_window_hops == 0)
        g_throughput_window_start_ms = millis();

    g_throughput_window_hops++;
    if (fragment_confirmed)
        g_throughput_window_confirmed++;

    if (g_throughput_window_hops >= THROUGHPUT_WINDOW_HOPS)
    {
        unsigned long elapsed_ms = millis() - g_throughput_window_start_ms;
        float frags_per_s = elapsed_ms > 0 ? (1000.0f * (float)g_throughput_window_confirmed / (float)elapsed_ms) : 0.0f;
        tlm_printf("mestre", "throughput", "frags_per_s=%.2f;confirmed=%u;window_ms=%lu",
                   frags_per_s, g_throughput_window_confirmed, elapsed_ms);
        g_throughput_window_hops = 0;
        g_throughput_window_confirmed = 0;
    }
}

static void reset_throughput_window()
{
    g_throughput_window_hops = 0;
    g_throughput_window_confirmed = 0;
    g_throughput_window_start_ms = 0;
}

static void apply_scheduled_changes()
{
    if (g_seed_apply_scheduled && g_hop_counter >= g_seed_apply_at)
    {
        g_seed = g_seed_apply_value;
        g_seed_apply_scheduled = false;
        tlm_printf("mestre", "rekey_apply", "kind=seed;seed=%u;hop=%lu", g_seed, g_hop_counter);
    }
    if (g_mask_apply_scheduled && g_hop_counter >= g_mask_apply_at)
    {
        uint16_t prev_mask = g_channel_mask;
        g_channel_mask = g_mask_apply_value;
        g_mask_apply_scheduled = false;
        g_last_mask_change_hop = g_hop_counter; // histerese
        // Prev= permite distinguir exclusão (bits somem) de reinclusão
        // (bits voltam) sem precisar rastrear estado próprio.
        tlm_printf("mestre", "blacklist", "mask=0x%04X;prev=0x%04X;hop=%lu", g_channel_mask, prev_mask, g_hop_counter);
    }
}

// Retorna true se o hop atual foi consumido por um pacote de controle (em
// vez de um fragmento de dado) -- fragmento fica pausado até o controle
// resolver (confirmar ou esgotar retries). `acked_out` reporta se ESTA
// tentativa em particular foi confirmada (usado pelo chamador pra manter
// g_hops_since_ack coerente -- ver o comentário de reset_to_pairing() abaixo).
static bool send_pending_control_if_any(bool &acked_out, uint32_t ack_wait_ms)
{
    acked_out = false;
    if (g_control_pending == 0)
        return false;

    bool acked = false;

    if (g_control_pending == MSG_CTRL_SEED)
    {
        ControlSeedPacket pkt;
        pkt.type = MSG_CTRL_SEED;
        pkt.new_seed = g_control_seed_value;
        pkt.apply_at_hop = g_control_apply_at;
        // Hop corrente do mestre --
        // um escravo estacionado (RESYNC_MISS_HOPS, shared/protocol.h) pode
        // nunca ver um FragmentPacket enquanto há controle pendente (este
        // pacote vai NO LUGAR do fragmento em todo hop até ser ackado), e
        // precisa deste campo pra adotar o contador e sair do
        // estacionamento (ver escravo/src/node.h).
        pkt.hop_counter = g_hop_counter;

        mestre_radio.stopListening();
        radio_send(mestre_radio, &pkt, sizeof(pkt));
        mestre_radio.startListening();
        acked = wait_control_ack(g_control_apply_at, ack_wait_ms);

        if (acked)
        {
            g_seed_apply_scheduled = true;
            g_seed_apply_value = g_control_seed_value;
            g_seed_apply_at = g_control_apply_at;
        }
    }
    else if (g_control_pending == MSG_CTRL_BLACKLIST)
    {
        ControlBlacklistPacket pkt;
        pkt.type = MSG_CTRL_BLACKLIST;
        pkt.mask = g_control_mask_value;
        pkt.apply_at_hop = g_control_apply_at;
        // Mesmo motivo do ramo MSG_CTRL_SEED acima.
        pkt.hop_counter = g_hop_counter;

        mestre_radio.stopListening();
        radio_send(mestre_radio, &pkt, sizeof(pkt));
        mestre_radio.startListening();
        acked = wait_control_ack(g_control_apply_at, ack_wait_ms);

        if (acked)
        {
            g_mask_apply_scheduled = true;
            g_mask_apply_value = g_control_mask_value;
            g_mask_apply_at = g_control_apply_at;
        }
    }

    if (acked)
    {
        tlm_printf("mestre", "rekey_ack", "kind=%s;apply=%lu",
                   g_control_pending == MSG_CTRL_SEED ? "seed" : "blacklist", g_control_apply_at);
        g_control_pending = 0;
    }
    else if (g_control_retries_left > 0)
    {
        g_control_retries_left--;
    }
    else
    {
        tlm_printf("mestre", "rekey_failed", "kind=%s", g_control_pending == MSG_CTRL_SEED ? "seed" : "blacklist");
        g_control_pending = 0;
    }

    acked_out = acked;
    return true;
}

// Sequência de configuração do rádio, fonte única de verdade: setup() e toda
// (re)entrada no estado de pareamento chamam exatamente este código, na mesma
// ordem. A ordem dos registradores importa nestes clones de NRF24, e a
// configuração de feature/ack fora de ordem causa falhas (ver o comentário do
// enableAckPayload() abaixo). Não inclui Serial/SPI.begin()/radio.begin()/
// pinMode/printDetails/boot, que ficam só em mestre_setup().
static void radio_reinit()
{
    // Power-cycle lógico: força o rádio a um estado conhecido antes de
    // reconfigurar. powerUp() (RF24 1.6.2) já espera RF24_POWERUP_DELAY
    // (5000 us) internamente, dentro da janela de 1,5 a 5 ms do datasheet
    // (Tpd2stby), então nenhuma espera adicional é necessária.
    mestre_radio.powerDown();
    mestre_radio.powerUp();

    mestre_radio.setPALevel(RF24_PA_LOW);
    mestre_radio.setDataRate(RF24_1MBPS);
    mestre_radio.setChannel(g_pair_channel);

    mestre_radio.enableDynamicPayloads();
    // Não chamar enableAckPayload(): nestes módulos (clones comuns baseados
    // em SI24R1), habilitar ack payload junto com envios NO_ACK
    // (radio_send(), usado em todo write() deste projeto) faz o receptor
    // descartar o pacote silenciosamente, sem nunca disparar available().
    // writeAckPayload() não é usado neste protocolo, pois a confirmação vem de
    // pacotes de resposta explícitos (LinkAck, FragmentAck e
    // ControlAck).
    //
    // enableDynamicAck() é necessário para write(..., multicast=true) na sonda
    // de pareamento (ver try_establish_link). Sem ele, o bit EN_DYN_ACK do
    // registrador FEATURE não é setado e o comando W_TX_PAYLOAD_NO_ACK não tem
    // efeito.
    mestre_radio.enableDynamicAck();

    mestre_radio.setCRCLength(RF24_CRC_16);
    mestre_radio.openWritingPipe(slaveAddress);
    mestre_radio.openReadingPipe(1, masterAddress);

    mestre_radio.flush_tx();
    mestre_radio.setAutoAck(true);
    // Limpa os bits de IRQ de STATUS explicitamente -- o estado final
    // abaixo é stopListening(), que (ao contrário de startListening(), ver
    // radio_reinit() do escravo) não escreve STATUS sozinho.
    mestre_radio.clearStatusFlags();
    mestre_radio.stopListening();
}

static void reset_to_pairing(bool clear_blacklist)
{
    // O reset por perda de enlace preserva a blacklist (clear_blacklist=false,
    // default). O reset por comando do operador a zera (clear_blacklist=true).
    // Ver o comando "reset" em handle_mestre_command().
    if (clear_blacklist)
    {
        g_channel_mask = 0xFFFF;
        memset(g_channel_fail, 0, sizeof(g_channel_fail));
        memset(g_channel_blacklisted_since, 0, sizeof(g_channel_blacklisted_since));
    }
    // Avalia o candidato antes de zerar as flags da tentativa. Só conta falha
    // quando houve ack válido aceito (evidência de presença do escravo) e o
    // enlace não chegou a confirmar dado real (FragmentAck) antes de cair.
    // reset_to_pairing() só é chamado depois de LOSS_HOPS sem ack (ou por
    // comando "reset"), nunca por uma espera sem resposta nenhuma, caso que
    // nem chega a esta função (ver o bloco `if (!g_link_established)` em
    // mestre_loop()).
    if (g_pair_link_ack_received && !g_pair_data_confirmed)
        note_candidate_result(false);
    g_pair_link_ack_received = false;
    g_pair_data_confirmed = false;

    g_link_established = false;
    g_camping = false;
    g_hop_counter = 0;
    g_time_synced = false; // re-sincroniza no próximo pareamento
    g_hops_since_ack = 0;
    g_current_fragment = 0;
    g_control_pending = 0;
    g_seed_apply_scheduled = false;
    g_mask_apply_scheduled = false;
    // A blacklist não é zerada num reset causado por perda de enlace. Se fosse,
    // a máscara oscilaria a cada re-pareamento sem nunca convergir para banir
    // o canal degradado. Mantêm-se g_channel_mask e g_channel_fail. Como
    // g_hop_counter voltou a 0, blacklisted_since também precisa voltar a 0,
    // senão hop_counter - blacklisted_since sofre underflow sem sinal e
    // reincluiria tudo na hora. Com os dois em 0, o cooldown de recuperação
    // recomeça no início da nova sessão: o canal banido continua banido por
    // RECOVERY_COOLDOWN_HOPS e só então é testado de novo. A máscara viaja na
    // LinkProbeV2, então o escravo re-pareado adota o mesmo conjunto.
    memset(g_channel_blacklisted_since, 0, sizeof(g_channel_blacklisted_since));
    reset_throughput_window();
    chq_reset_miss_window();
    tlm_event("mestre", "loss_of_sync");
    // Dump de registradores toda vez que o mestre entra (ou volta a entrar) no
    // estado de pareamento, para comparar com o dump do boot. O primeiro dump
    // (why=loss_pre) vem antes de radio_reinit(), que apagaria o estado do
    // rádio que motivou o reset, justamente o que importa para o diagnóstico.
    tlm_radio_regs("mestre", mestre_radio, "loss_pre");
    radio_reinit();
    tlm_radio_regs("mestre", mestre_radio, "loss");
}

static void mestre_setup()
{
    Serial.begin(115200);
    delay(1000); // Aguarda o monitor serial abrir

    pinMode(LED_BUILTIN, OUTPUT);
    if (!mestre_is_combined())
        pinMode(PIN_ALERT_IN, INPUT_PULLDOWN);

    guarded_println("\n[MESTRE] Iniciando transmissor (FIXO)...");

    delay(2000);

    printf_begin();

    pinMode(PIN_CSN, OUTPUT);
    digitalWrite(PIN_CSN, HIGH);
    delay(10);

    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);

    if (!mestre_radio.begin())
    {
        guarded_println(F("[ERRO MESTRE] Falha fatal! O Módulo NRF24 não respondeu no SPI. Verifique a fiação."));
    }

    // Configuração do rádio
    // extraída para radio_reinit() (definida acima) -- setup() e toda
    // (re)entrada em pareamento usam exatamente a mesma sequência, na
    // mesma ordem (fonte única de verdade).
    radio_reinit();

    guarded_println("\n--- STATUS DO RÁDIO MESTRE (REGISTRADORES) ---");
    mestre_radio.printDetails();
    guarded_println("----------------------------------------------\n");

    g_total_fragments = compute_total_fragments();
    guarded_printf("[MESTRE] Rádio configurado. Total de fragmentos: %u\n", g_total_fragments);

    wait_for_seed_window();

    tlm_event("mestre", "boot");
    // Dump de registradores no boot, para comparar com os dumps de entrada em
    // pareamento por perda.
    tlm_radio_regs("mestre", mestre_radio, "boot");
}

static void mestre_loop()
{
    process_mestre_serial();

    // ---- BLINK NÃO-BLOQUEANTE (HEARTBEAT) ----
    // Só na placa standalone: quando o mestre e o medidor ficam na mesma placa,
    // o GPIO 2 é o MISO do barramento HSPI usado pelo medidor. A mesma condição
    // usada para o pino de alerta indica esse modo combinado.
    if (!mestre_is_combined())
    {
        static unsigned long last_blink = 0;
        if (millis() - last_blink >= 500)
        {
            last_blink = millis();
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        }
    }

    // ---- ALERTA DO ANALISADOR ----
    // Com fonte de máscara, alerta = máscara != 0
    // (só telemetria) e o reseed vem da política abaixo, não da borda.
    uint16_t chq_mask = g_mestre_chq_source ? g_mestre_chq_source() : 0;
    bool alert_now = g_mestre_chq_source ? (chq_mask != 0)
                     : (g_mestre_alert_source ? g_mestre_alert_source() : (digitalRead(PIN_ALERT_IN) == HIGH));
    if (g_mestre_chq_source)
    {
        // Dispara por borda: g_reseed_needed é nível, e uma condição
        // persistente que o reseed não resolve (por exemplo, uma rede Wi-Fi
        // ocupando a banda) reseedaria a cada liberação da guarda. No braço
        // de miss, zera o contador.
        bool reseed_cond = should_reseed_for_channel_quality(
            mask_popcount16(chq_mask), g_chq_post_bl_miss_windows);
        if (reseed_cond && !g_chq_reseed_cond_prev)
        {
            g_reseed_needed = true;
            if (g_chq_post_bl_miss_windows >= CHQ_RESEED_MISS_WINDOWS)
                g_chq_post_bl_miss_windows = 0;
        }
        g_chq_reseed_cond_prev = reseed_cond;
    }
    if (alert_now != g_alert_active)
    {
        if (alert_now)
        {
            if (!g_mestre_chq_source)
                g_reseed_needed = true;
            guarded_println("[MESTRE] ALERTA: ataque detectado (analisador).");
            tlm_event("mestre", "alert_on");
        }
        else
        {
            guarded_println("[MESTRE] ALERTA: ataque encerrado.");
            tlm_event("mestre", "alert_off");
        }
        g_alert_active = alert_now;
    }

    if (!g_link_established)
    {
        // Uma espera que esgota sem nenhuma resposta válida não é evidência de
        // canal ruim, então note_candidate_result() não é chamado aqui. A
        // avaliação do candidato acontece só depois de um ack válido ter sido
        // aceito (ver o `if (try_establish_link())` abaixo e
        // reset_to_pairing()).
        bool camp_expired = g_camping && (millis() - g_pair_camp_start >= PAIR_CAMP_MS);
        if (camp_expired)
        {
            // Fecha a janela de acampamento que acabou de
            // esgotar -- emitir ANTES de pick_new_pair_channel() zerar os
            // contadores e trocar g_pair_channel.
            tlm_pair_stats(g_pair_channel, (unsigned long)(millis() - g_pair_camp_start));
        }
        if (!g_camping || camp_expired)
            pick_new_pair_channel();

        if (millis() - g_last_link_try >= LINK_RETRY_MS)
        {
            g_last_link_try = millis();
            if (try_establish_link())
            {
                // A seed já foi confirmada pelo próprio ack (veio ecoada nele,
                // ver pair_accept_ack_mestre()), então o início do salto é
                // agendado direto.
                g_link_established = true;
                g_pair_link_ack_received = true; // evidência de presença do escravo nesta tentativa
                g_hop_counter = 0;
                g_hops_since_ack = 0;
                g_hop_start_at = millis() + HOP_START_DELAY_MS;
                guarded_printf("[MESTRE] Pareamento confirmado em ch=%u nonce=%u. Iniciando salto...\n", g_pair_channel, g_pair_nonce);
                // Pareamento também fecha a janela corrente
                // (sucesso, não timeout) -- mesmos contadores acumulados
                // desde pick_new_pair_channel().
                tlm_pair_stats(g_pair_channel, (unsigned long)(millis() - g_pair_camp_start));
                tlm_printf("mestre", "pair_ok", "ch=%u;nonce=%u", g_pair_channel, g_pair_nonce);
            }
        }
        return;
    }

    if (millis() < g_hop_start_at)
        return;

    // O slot vem do tempo decorrido desde a âncora comum do pareamento
    // (g_hop_start_at), não de eventos. Cada chamada trata um slot por completo
    // (bloqueante), mas o canal e as fronteiras vêm do relógio. O escravo
    // calcula o mesmo slot a partir do mesmo tempo, então os dois estão no
    // mesmo canal por construção, sem depender de pacote para se realinhar.
    // Dentro do slot o mestre transmite o fragmento corrente repetidamente
    // (avançando o dado só no ack) e, ao fim do slot, salta no tempo.

    // Preâmbulo de sincronismo (bootstrap): enquanto o relógio não travou, o
    // mestre mantém o canal do slot 0 e retransmite o fragmento 0 até o
    // primeiro ack. Nesse instante a âncora passa a ser o instante atual (o
    // slot 0 começa aqui), e os dois lados partem do mesmo evento, com
    // diferença de cerca de um tempo de trânsito, muito menor que SLOT_MS. Daí
    // em diante o salto é por tempo. Sem isto, o desvio de fase do handshake
    // deixaria os dois em canais diferentes permanentemente.
    if (!g_time_synced)
    {
        uint8_t ch0 = g_fixed_channel_mode ? TEST_FIXED_CHANNEL : get_next_active_channel(g_seed, 0, g_channel_mask);
        g_hop_counter = 0;
        g_current_channel = ch0;
        mestre_radio.setChannel(ch0);
        delayMicroseconds(500);
        mestre_radio.flush_rx();

        FragmentPacket pkt;
        fill_fragment(pkt, g_current_fragment);
        // A âncora só é fixada quando o ack chega (abaixo).
        pkt.slot_phase_ms = PHASE_UNKNOWN;
        mestre_radio.stopListening();
        bool sent = radio_send(mestre_radio, &pkt, sizeof(pkt));
        mestre_radio.startListening();
        bool completed = false;
        if (sent && wait_fragment_ack(g_current_fragment, completed, ATTEMPT_ACK_WAIT_MS))
        {
            g_hop_start_at = millis(); // âncora real do relógio: slot 0 começa agora
            g_time_synced = true;
            g_hops_since_ack = 0;
            if (!g_pair_data_confirmed)
            {
                g_pair_data_confirmed = true;
                note_candidate_result(true);
            }
            note_hop_for_throughput(true);
            g_current_fragment++;
            if (completed || g_current_fragment >= g_total_fragments)
            {
                tlm_event("mestre", "msg_done");
                g_msg_id++;
                g_current_fragment = 0;
            }
            tlm_printf("mestre", "time_sync", "ch=%u", ch0);
        }
        else
        {
            g_hops_since_ack++;
            if (g_hops_since_ack >= LOSS_HOPS)
                reset_to_pairing();
        }
        return;
    }

    uint32_t slot = current_slot(millis(), g_hop_start_at);
    g_hop_counter = slot;

    maybe_enqueue_control();

    uint8_t channel = g_fixed_channel_mode ? TEST_FIXED_CHANNEL : get_next_active_channel(g_seed, slot, g_channel_mask);
    g_current_channel = channel;
    mestre_radio.setChannel(channel);
    delayMicroseconds(500);   // Assentamento do PLL (500 us)
    mestre_radio.flush_rx();  // descarta ack velho retido na FIFO do canal anterior

    // Fim absoluto deste slot e orçamento de transmissão (até SLOT_GUARD_MS antes
    // da fronteira, pra o envio não cruzar pro próximo slot).
    unsigned long slot_end = g_hop_start_at + (uint32_t)(slot + 1) * SLOT_MS;
    long tx_budget = (long)(slot_end - SLOT_GUARD_MS) - (long)millis();
    if (tx_budget <= 0)
    {
        // Entrou tarde no slot (raro -- outro trabalho no loop() atrasou); não
        // penaliza o canal, só espera a fronteira e sai.
        while ((long)(slot_end - millis()) > 0)
            ;
        return;
    }

    unsigned long attempt_started_at = millis();
    uint8_t idx = find_channel_index(channel);
    bool acked_any = false;
    bool completed = false;

    // Controle pendente tem prioridade: vai NO LUGAR do fragmento neste slot,
    // com a espera de ack limitada ao que resta do slot.
    bool control_acked = false;
    if (send_pending_control_if_any(control_acked, (uint32_t)tx_budget))
    {
        if (control_acked)
        {
            g_hops_since_ack = 0;
            acked_any = true;
        }
    }
    else
    {
        // Transmite o fragmento corrente até o fim do slot ou até o ack; no ack
        // avança o DADO e segue com o próximo fragmento no MESMO slot (pipeline)
        // -- o canal (slot) só muda na fronteira de tempo.
        while ((long)(slot_end - SLOT_GUARD_MS) - (long)millis() > 0)
        {
            FragmentPacket pkt;
            fill_fragment(pkt, g_current_fragment);
            // Fase medida o mais perto possível do envio.
            pkt.slot_phase_ms = phase_in_slot_ms(millis(), g_hop_start_at, slot);
            mestre_radio.stopListening();
            bool sent = radio_send(mestre_radio, &pkt, sizeof(pkt));
            mestre_radio.startListening();
            if (!sent)
                break;

            long remaining = (long)(slot_end - SLOT_GUARD_MS) - (long)millis();
            if (remaining <= 0)
                break;
            uint32_t w = (uint32_t)remaining;
            if (w > ATTEMPT_ACK_WAIT_MS)
                w = ATTEMPT_ACK_WAIT_MS;
            bool ack_ok = wait_fragment_ack(g_current_fragment, completed, w);
            if (!ack_ok)
                continue; // sem ack nesta tentativa: tenta de novo enquanto houver slot

            // --- ack recebido ---
            acked_any = true;
            g_hops_since_ack = 0;
            if (g_channel_fail[idx] > 0)
                g_channel_fail[idx]--;
            // O escravo reporta o canal degradado no
            // ack -- força-o ao limiar de ban (caminho autoritativo).
            if (g_rx_suspect_idx < TABLE_SIZE && (g_channel_mask & (1u << g_rx_suspect_idx)))
            {
                if (g_channel_fail[g_rx_suspect_idx] < CHANNEL_FAIL_THRESHOLD)
                    g_channel_fail[g_rx_suspect_idx] = CHANNEL_FAIL_THRESHOLD;
            }
            g_rx_suspect_idx = SUSPECT_NONE;
            if (!g_pair_data_confirmed)
            {
                g_pair_data_confirmed = true;
                note_candidate_result(true);
            }
            note_hop_for_throughput(true);
            uint32_t latency_ms = (uint32_t)(millis() - attempt_started_at);
            tlm_printf("mestre", "ack", "ch=%u;frag=%u;ms=%lu", channel, g_current_fragment, latency_ms);
            g_current_fragment++;
            if (completed || g_current_fragment >= g_total_fragments)
            {
                tlm_event("mestre", "msg_done");
                g_msg_id++;
                g_current_fragment = 0;
            }
            attempt_started_at = millis(); // latência do próximo fragmento (pipeline)
        }
    }

    // --- contabiliza o slot (uma vez, na saída) ---
    if (g_mestre_chq_source)
        chq_note_slot(acked_any);
    if (acked_any)
    {
        tlm_printf("mestre", "hop", "ch=%u;n=%lu;frag=%u", channel, g_hop_counter, g_current_fragment);
    }
    else
    {
        g_hops_since_ack++;
        // Atribui falha só se a perda for ISOLADA:
        // com salto por tempo o escravo nunca estaciona, então uma visita ao
        // canal degradado é um miss isolado -- o gate mantém canais inocentes fora.
        if (g_hops_since_ack <= ATTRIB_MAX_HOPS_SINCE_ACK && g_channel_fail[idx] < 255)
            g_channel_fail[idx]++;
        note_hop_for_throughput(false);
        tlm_printf("mestre", "miss", "ch=%u;n=%lu;frag=%u", channel, g_hop_counter, g_current_fragment);
    }

    apply_scheduled_changes();
    if (g_hops_since_ack >= LOSS_HOPS)
    {
        reset_to_pairing();
        return;
    }

    // Espera a fronteira do slot pra a próxima chamada cair no próximo slot (o
    // escravo avança pela mesma fronteira de tempo -- lockstep sem relógio
    // compartilhado). Spin curto: no máximo ~SLOT_GUARD_MS.
    while ((long)(slot_end - millis()) > 0)
        ;
}

#endif // MESTRE_NODE_H
