#ifndef ESCRAVO_NODE_H
#define ESCRAVO_NODE_H

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <printf.h>
#include <string.h>
#include "../../shared/hopping.h"
#include "../../shared/protocol.h"
#include "../../shared/time_sync.h"
#include "../../shared/pairing.h"
#include "../../shared/resync.h"
#include "../../shared/telemetry.h"
#include "../../shared/radio_diag.h"

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

// -------------------------------------------------------------
// Nó escravo (receptor)
// -------------------------------------------------------------

// Pinos do módulo NRF24L01+
// CE:   GPIO 22
// CSN:  GPIO 21
// SCK:  GPIO 18
// MOSI: GPIO 23
// MISO: GPIO 19
// VCC:  3.3V
// GND:  GND

#define PIN_CE 22
#define PIN_CSN 21

#define PIN_SCK 18
#define PIN_MISO 19
#define PIN_MOSI 23

// RF24Diag (shared/radio_diag.h) em vez de
// RF24 puro -- so acrescenta um leitor publico de registrador sobre o
// mesmo objeto, nenhuma mudanca de comportamento (ver comentario lá).
static RF24Diag escravo_radio(PIN_CE, PIN_CSN);

static const uint8_t MAX_FRAGMENTS = 16;
static const uint16_t MAX_MESSAGE_SIZE = FRAGMENT_DATA_SIZE * MAX_FRAGMENTS;

static char assembled_message[MAX_MESSAGE_SIZE + 1];
static bool received_bitmap[MAX_FRAGMENTS];
static uint8_t expected_total_fragments = 0;
static uint16_t current_msg_id = 0;
static uint8_t received_count = 0;
static bool completion_logged = false;

// ---- Estado de pareamento ----
// Máquina de estados explícita. O handshake (2 mensagens, sessão por nonce)
// tem uma fase intermediária (pareado provisório, que pode durar várias
// sondas re-ackadas antes de confirmar dado de verdade):
//
//   SCANNING    -- varrendo PAIRING_CANDIDATES, nenhuma sessao adotada.
//   PROVISIONAL -- adotou {nonce, seed} de uma sonda valida, respondeu
//                  LinkAckV2, e esta esperando: (a) enquanto ainda nao
//                  chegou a hop_start_at, permanece no MESMO canal de
//                  pareamento respondendo re-sondas idempotentemente
//                  (mesmo nonce -> re-ack + rearma hop_start_at; nonce
//                  diferente -> adota nova sessao); (b) depois de
//                  hop_start_at, já está no loop de hopping (como
//                  CONFIRMED), só que ainda sem ter recebido nenhum
//                  FragmentPacket valido -- SEED_WAIT_TIMEOUT_MS contado
//                  a partir de hop_start_at e o prazo pra isso acontecer.
//   CONFIRMED   -- primeiro FragmentPacket valido recebido depois do
//                  inicio do salto -- enlace confirmado (notify_ready(true)
//                  já disparado); dali em diante e o loop de hopping normal,
//                  com LOSS_HOPS/reset_to_scanning() de sempre.
enum EscravoLinkState : uint8_t
{
    ESCRAVO_SCANNING = 0,
    ESCRAVO_PROVISIONAL = 1,
    ESCRAVO_CONFIRMED = 2,
};
static EscravoLinkState g_link_state = ESCRAVO_SCANNING;
static uint8_t g_pair_idx = 0;
static unsigned long g_pair_dwell_start = 0;
// Nonce da sessao de pareamento adotada (da ultima LinkProbeV2 valida
// aceita) -- usado por pair_decide_escravo() (shared/pairing.h) pra
// distinguir re-sonda da MESMA tentativa (re-ack) de uma sonda de uma
// tentativa NOVA do mestre (adota outra sessao).
static uint16_t g_session_nonce = 0;
// Sessoes provisorias seguidas com nonce NOVO
// (re-ack da mesma sessao nao conta) sem confirmar FragmentPacket. Ao atingir
// HALF_OPEN_SESSIONS o escravo recupera (escravo_half_open_recover()).
static uint8_t g_provisional_sessions_no_data = 0;
// Comando de teste "drop_next_ack"
// -- descarta (nao transmite) o proximo LinkAckV2 que seria enviado, em vez
// de enviar, pra validar deterministicamente o caminho de re-ack por perda.
// Consumido (voltando a false) no primeiro ack que
// encontrar, adotado ou nao.
static bool g_drop_next_ack = false;

// Contadores do ciclo de
// varredura corrente (um ciclo = PAIRING_CANDIDATE_COUNT trocas de dwell),
// zerados a cada ciclo fechado -- ver escravo_loop(). Mesmo raciocínio do
// mestre: rx_total=0 com o mestre relatando probes_ok>0
// no mesmo intervalo aponta pra rádio surdo; rx_other>0 aponta pra
// pacote de formato/tipo inesperado chegando (FIFO velha).
static uint8_t g_pair_cycle_dwells = 0;
static uint16_t g_pair_rx_total = 0;
static uint16_t g_pair_rx_probe = 0;
static uint16_t g_pair_rx_other = 0;
static uint16_t g_pair_acks_ok = 0;
static uint16_t g_pair_acks_fail = 0;
// Quantas trocas de dwell deste
// ciclo encontraram a FIFO de RX não-vazia antes do flush_rx() -- mede
// FIFO velha atravessando a troca de canal de pareamento.
static uint16_t g_pair_flushed = 0;
// Linha humana só na primeira falha de LINK_ACK de cada ciclo.
static bool g_pair_ack_fail_reported = false;

static void reset_pair_cycle_counters()
{
    g_pair_cycle_dwells = 0;
    g_pair_rx_total = 0;
    g_pair_rx_probe = 0;
    g_pair_rx_other = 0;
    g_pair_acks_ok = 0;
    g_pair_acks_fail = 0;
    g_pair_flushed = 0;
    g_pair_ack_fail_reported = false;
}

// ---- Estado de hopping ----
// hop_counter é o número do slot, derivado do tempo
// (current_slot(millis(), hop_start_at)).
static uint32_t hop_counter = 0;
static unsigned long channel_deadline_start = 0; // (sem uso na lógica de salto)
static unsigned long hop_start_at = 0;            // âncora T0 comum, fixada no pareamento
static uint8_t current_channel = PAIRING_CANDIDATES[0];
static uint32_t g_hops_since_rx = 0;
// Instante da última recepção válida. A perda de enlace é detectada por tempo
// sem RX (LINK_LOSS_MS).
static unsigned long g_last_valid_rx_ms = 0;
// False até o preâmbulo de sincronismo (bootstrap). Enquanto
// false, o escravo SEGURA o canal do slot 0 e escuta; no primeiro fragmento
// válido ancora o relógio (hop_start_at) ao slot do mestre e entra no salto por
// tempo. Resetado em reset_to_scanning().
static bool g_time_synced = false;

// Fase sub-slot do relogio em relacao ao mestre
// (shared/time_sync.h). Zerado em reset_to_scanning(); os contadores so
// alimentam a telemetria `phase`.
static PhaseServo g_phase_servo;
static const uint32_t PHASE_TLM_INTERVAL_MS = 5000;
static unsigned long g_phase_tlm_last_ms = 0;
static uint16_t g_phase_tlm_n = 0;   // amostras validas desde a ultima linha
static int16_t g_phase_tlm_adj = 0;  // soma dos passos (ms) desde a ultima linha

// ---- Estacionamento (ressincronização) ----
// O escravo mantém contadores de qualidade de recepção, mas o estacionamento
// não é usado com o salto por tempo.
// Canal do último FragmentPacket ou pacote de controle válido recebido, que
// seria o candidato a canal para estacionar.
static uint8_t g_last_good_channel = PAIRING_CANDIDATES[0];
// Timeouts de hop consecutivos sem nenhuma recepção válida (fragmento ou
// controle). É zerado por qualquer sucesso, em qualquer estado (estacionado
// ou não). Ver resync_should_park() em shared/resync.h.
static uint8_t g_resync_miss_count = 0;
static bool g_resync_parked = false;
static unsigned long g_resync_park_start = 0;
// hop_counter do próprio escravo no instante em que entrou em PARKED. Vira o
// "hop_before" do evento resync_ok (a diferença para o hop_after adotado
// mostra se o escravo estava adiantado ou atrasado).
static uint32_t g_resync_hop_before = 0;

// Qualidade de recepção recente por posição na tabela (HOPPING_CHANNELS), e
// não por canal mais recente. Estacionar sempre em g_last_good_channel não
// serve no caso de "ack perdido": o último canal bom é justamente o canal
// ruim cujo ack se perdeu, que é a causa da própria defasagem. Os contadores
// saturam em 0xFF e decaem a cada RESYNC_QUALITY_DECAY_HOPS hops reais (nunca
// durante os hops virtuais do estacionamento, ver escravo_advance_hop()), de
// modo que o histórico recente pesa mais que o antigo sem precisar de float
// ou EWMA. São indexados por posição na tabela, e não pelo valor do canal,
// para bater com o `mask` e o `fallback_idx` que resync_pick_park_channel()
// (shared/resync.h) espera.
static uint8_t g_resync_channel_ok[TABLE_SIZE] = {0};
static uint8_t g_resync_channel_miss[TABLE_SIZE] = {0};
// Janela de "histórico recente" de 450 hops, a cerca de 30 ms por hop. Como
// 450 > 255, o contador precisa ser uint16_t (um uint8_t saturaria antes de
// alcançar o limiar).
static uint16_t g_resync_quality_hops = 0;
static const uint16_t RESYNC_QUALITY_DECAY_HOPS = 450;

// ---- Seed ----
// g_seed é adotado diretamente do campo `seed` da LinkProbeV2 aceita
// (ver g_link_state acima).
static uint16_t g_seed = 0;

// ---- Máscara de canais ativos ----
static uint16_t g_channel_mask = 0xFFFF;
static bool g_seed_apply_scheduled = false;
static uint16_t g_seed_apply_value = 0;
static uint32_t g_seed_apply_at = 0;
static bool g_mask_apply_scheduled = false;
static uint16_t g_mask_apply_value = 0;
static uint32_t g_mask_apply_at = 0;

// Modo de canal fixo, que espelha o "mode fixed|hopping" do mestre
// (mestre/src/node.h). É um comando serial próprio, e não um pacote de
// protocolo: é uma configuração feita pelo operador, e não uma decisão em
// execução que precise ser negociada entre os dois lados.
static bool g_fixed_channel_mode = false;

// ---- Métricas de PLR (Packet Loss Rate) ----
// 350 hops, par com THROUGHPUT_WINDOW_HOPS do mestre (mesma janela de tempo
// de medição, a cerca de 30 ms por hop).
static const uint32_t g_window_size = 350; // hops por janela (~10,5s a ~30ms/hop)
static uint32_t g_window_expected = 0;
static uint32_t g_window_received = 0;
static uint32_t g_session_expected = 0;
static uint32_t g_session_received = 0;
static bool g_hop_received_flag = false; // já contabilizou recepção do hop atual?

// Sinal de "handshake concluído" (seed confirmada, salto prestes a começar)
// Callback opcional, registrado com
// escravo_set_ready_sink() (mesmo padrão de mestre_set_alert_source()). Sem
// callback registrado, não tem efeito.
//
// Deve ser registrado antes de escravo_setup(): com ele, o escravo não pisca
// LED_BUILTIN nem lê a Serial, e isso é decidido uma única vez em
// escravo_setup().
static void (*g_escravo_ready_sink)(bool) = nullptr;

static void escravo_set_ready_sink(void (*sink)(bool))
{
    g_escravo_ready_sink = sink;
}

static void notify_ready(bool ready)
{
    if (g_escravo_ready_sink)
        g_escravo_ready_sink(ready);
}

static void reset_plr_counters()
{
    g_window_expected = 0;
    g_window_received = 0;
    g_session_expected = 0;
    g_session_received = 0;
    g_hop_received_flag = false;
}

static void log_plr_window()
{
    float plr_window = (g_window_expected > 0)
                            ? 100.0f * (1.0f - ((float)g_window_received / (float)g_window_expected))
                            : 0.0f;
    float plr_session = (g_session_expected > 0)
                             ? 100.0f * (1.0f - ((float)g_session_received / (float)g_session_expected))
                             : 0.0f;

    guarded_printf("PLR;t_ms=%lu;window=%.1f;session=%.1f;recv=%u;exp=%u\n",
                  millis(), plr_window, plr_session, g_window_received, g_window_expected);
    tlm_printf("escravo", "plr", "window=%.1f;session=%.1f;recv=%u;exp=%u",
               plr_window, plr_session, g_window_received, g_window_expected);
}

static void reset_message_state(uint16_t msg_id, uint8_t total_fragments)
{
    memset(assembled_message, 0, sizeof(assembled_message));
    memset(received_bitmap, 0, sizeof(received_bitmap));
    current_msg_id = msg_id;
    expected_total_fragments = total_fragments;
    received_count = 0;
    completion_logged = false;
}

static bool is_message_complete()
{
    return expected_total_fragments > 0 && received_count >= expected_total_fragments;
}

static void apply_scheduled_changes()
{
    if (g_seed_apply_scheduled && hop_counter >= g_seed_apply_at)
    {
        g_seed = g_seed_apply_value;
        g_seed_apply_scheduled = false;
        tlm_printf("escravo", "rekey_apply", "kind=seed;seed=%u;hop=%lu", g_seed, hop_counter);
    }
    if (g_mask_apply_scheduled && hop_counter >= g_mask_apply_at)
    {
        g_channel_mask = g_mask_apply_value;
        g_mask_apply_scheduled = false;
        tlm_printf("escravo", "blacklist", "mask=0x%04X;hop=%lu", g_channel_mask, hop_counter);
    }
}

// Sequência de configuração do rádio, fonte única de verdade: setup() e toda
// (re)entrada no estado de escaneamento chamam exatamente este código, na
// mesma ordem. A ordem dos registradores importa nestes clones de NRF24, e a
// configuração de feature/ack fora de ordem causa falhas (ver o comentário do
// enableAckPayload() abaixo). Não inclui Serial/SPI.begin()/radio.begin()/
// pinMode/printDetails/boot, que ficam só em escravo_setup().
static void radio_reinit()
{
    // Power-cycle lógico: força o rádio a um estado conhecido antes de
    // reconfigurar. powerUp() (RF24 1.6.2) já espera RF24_POWERUP_DELAY
    // (5000 us) internamente, dentro da janela de 1,5 a 5 ms do datasheet
    // (Tpd2stby), então nenhuma espera adicional é necessária.
    escravo_radio.powerDown();
    escravo_radio.powerUp();

    escravo_radio.setPALevel(RF24_PA_LOW);
    escravo_radio.setDataRate(RF24_1MBPS);
    escravo_radio.setChannel(PAIRING_CANDIDATES[g_pair_idx]);

    escravo_radio.enableDynamicPayloads();
    // Não chamar enableAckPayload() (ver o mesmo ponto em
    // mestre/src/node.h). Com ack payload habilitado, o receptor descarta
    // silenciosamente pacotes enviados como NO_ACK (radio_send(), usado em
    // todo write() deste projeto).
    //
    // enableDynamicAck() é necessário para radio_send() e
    // writeFast(..., multicast=true). Ver shared/protocol.h.
    escravo_radio.enableDynamicAck();

    escravo_radio.setCRCLength(RF24_CRC_16);
    escravo_radio.closeReadingPipe(0);
    escravo_radio.flush_rx();
    escravo_radio.setAutoAck(true);

    escravo_radio.openReadingPipe(1, slaveAddress);
    escravo_radio.openWritingPipe(masterAddress);
    // Limpa os bits de IRQ de STATUS explicitamente antes de voltar a
    // escutar. startListening() logo abaixo já faz isso (RF24 1.6.2 escreve
    // STATUS antes de erguer CE), mas o passo fica explícito para não depender
    // desse efeito colateral se a biblioteca mudar.
    escravo_radio.clearStatusFlags();
    escravo_radio.startListening();

    escravo_radio.flush_rx();
    escravo_radio.flush_tx();
}

static void reset_to_scanning()
{
    g_link_state = ESCRAVO_SCANNING;
    hop_counter = 0;
    g_hops_since_rx = 0;
    g_time_synced = false; // re-sincroniza no próximo pareamento
    phase_servo_reset(g_phase_servo);
    g_phase_tlm_n = 0;
    g_phase_tlm_adj = 0;
    // Invalida o canal corrente. O bloco SCANNING troca o canal do rádio
    // (candidatos de pareamento) sem atualizar current_channel. Sem este
    // reset, o guard `current_channel != ch0` no bootstrap pularia o
    // setChannel e o escravo escutaria no canal de pareamento, achando que
    // está no ch0 do slot 0.
    current_channel = 0xFF;
    g_seed_apply_scheduled = false;
    g_mask_apply_scheduled = false;
    // A máscara não é zerada aqui. A LinkProbeV2 do mestre re-pareado traz a
    // máscara persistida e o escravo a adota, e manter a atual evita uma
    // janela de discordância. Se o mestre for reiniciado do zero, a sonda virá
    // com 0xFFFF e o escravo a adota.
    // Qualquer estacionamento em curso perde o sentido ao voltar a escanear,
    // pois o próximo só pode acontecer depois de um novo enlace confirmado.
    g_resync_parked = false;
    g_resync_miss_count = 0;
    reset_pair_cycle_counters();
    notify_ready(false);
    tlm_event("escravo", "loss_of_sync");
    // Dump de registradores toda vez que o escravo volta a escanear, para
    // comparar com o dump do boot. O primeiro dump (why=loss_pre) vem antes de
    // radio_reinit(), que apagaria o estado do rádio que motivou o reset (ver
    // reset_to_pairing() em mestre/src/node.h).
    tlm_radio_regs("escravo", escravo_radio, "loss_pre");
    radio_reinit();
    tlm_radio_regs("escravo", escravo_radio, "loss");
}

// Watchdog do escravo, chamado quando o contador de sessões sem dado atinge
// HALF_OPEN_SESSIONS. Equivale ao `reset` manual, com candidato e fase de
// dwell aleatorizados (quebra a ressonância com a rotação de canais de espera
// do mestre). O chamador deve dar `return` em seguida.
static void escravo_half_open_recover()
{
    tlm_printf("escravo", "half_open", "sessions=%u", g_provisional_sessions_no_data);
    g_provisional_sessions_no_data = 0;
    // O reset é completo: um reset parcial deixaria current_channel != 0xFF, o
    // bootstrap pularia o setChannel e o escravo escutaria no canal errado.
    g_channel_mask = 0xFFFF;
    reset_to_scanning();
    g_pair_idx = (uint8_t)(esp_random() % PAIRING_CANDIDATE_COUNT);
    escravo_radio.setChannel(PAIRING_CANDIDATES[g_pair_idx]);
    g_pair_dwell_start = millis() - (unsigned long)(esp_random() % PAIR_DWELL_MS);
}

static void escravo_setup()
{
    Serial.begin(115200);
    delay(1000); // Aguarda o monitor serial abrir

    // Blink de heartbeat só sem o callback ready_sink registrado.
    if (!g_escravo_ready_sink)
        pinMode(LED_BUILTIN, OUTPUT);

    guarded_println("\n[ESCRAVO] Iniciando receptor (FIXO)...");

    printf_begin();

    delay(2000);

    pinMode(PIN_CSN, OUTPUT);
    digitalWrite(PIN_CSN, HIGH);
    delay(10);

    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);

    if (!escravo_radio.begin())
    {
        guarded_println(F("[ERRO ESCRAVO] Falha fatal! O Módulo NRF24 não respondeu no SPI. Verifique a fiação."));
    }

    // Configuração do rádio
    // extraída para radio_reinit() (definida acima) -- setup() e toda
    // (re)entrada em escaneamento usam exatamente a mesma sequência, na
    // mesma ordem (fonte única de verdade).
    radio_reinit();

    guarded_println("\n--- STATUS DO RÁDIO ESCRAVO (REGISTRADORES) ---");
    escravo_radio.printDetails();
    guarded_println("-----------------------------------------------\n");

    g_pair_dwell_start = millis();
    guarded_printf("[ESCRAVO] Varrendo %u candidatos de pareamento...\n", PAIRING_CANDIDATE_COUNT);
    tlm_event("escravo", "boot");
    // Dump de registradores no boot, para comparar com os dumps de entrada em
    // pareamento por perda.
    tlm_radio_regs("escravo", escravo_radio, "boot");
}

// Comando serial "mode fixed|hopping", espelhando
// handle_mestre_command() em mestre/src/node.h -- ver comentário em
// g_fixed_channel_mode acima sobre por que é comando local, não pacote.
static char g_escravo_cmd_buf[32];
static uint8_t g_escravo_cmd_len = 0;

// Pedidos pendentes gravados por handle_escravo_command() para serem
// executados de fato dentro de escravo_loop() (ver
// process_escravo_pending_requests() e o comentário na declaração de
// handle_escravo_command() logo abaixo), nunca inline dentro do próprio
// handle_escravo_command(). handle_escravo_command() pode ser chamado fora da task do
// escravo, enquanto escravo_loop() roda em loop() (core 1, Arduino).
// reset_to_scanning()/radio_reinit() e tlm_radio_regs() fazem leitura e
// escrita SPI sobre escravo_radio, e "mode fixed|hopping" mexe em
// g_fixed_channel_mode. Executar isso inline correria com escravo_loop(), com
// barramento SPI e estado do escravo lidos e escritos por duas tasks ao mesmo
// tempo. Escrita de um único byte volatile é atômica
// no ESP32, então o padrão "produtor escreve, consumidor lê-e-limpa"
// dispensa mutex; quando mais de um campo precisa ficar consistente (valor
// do modo + flag), o valor é escrito ANTES da flag que o publica.
static volatile bool g_escravo_pending_reset = false;
static volatile bool g_escravo_pending_regs = false;
static volatile bool g_escravo_pending_mode_change = false;
static volatile bool g_escravo_pending_mode_value = false; // true=fixed, false=hopping
// Comando de teste "drop_next_ack"
// -- mesmo padrão de pedido pendente das flags acima.
static volatile bool g_escravo_pending_drop_next_ack = false;

// Retorna true se o comando foi reconhecido -- usado tanto por
// process_escravo_serial() (escravo standalone, lê a própria Serial)
// quanto por quem lê a Serial quando o callback ready_sink está registrado
// (ver process_escravo_serial()).
//
// Só GRAVA o pedido (flags acima) e retorna --
// a ação de fato (reset_to_scanning(), tlm_radio_regs(), troca de modo)
// acontece em process_escravo_pending_requests(), chamada do início de
// escravo_loop(), sempre na task do escravo. Ver comentário nas
// declarações das flags acima sobre por quê.
static bool handle_escravo_command(const char *raw_line)
{
    const char *line = raw_line;
    while (*line == ' ' || *line == '\t')
        line++;

    if (strcmp(line, "mode fixed") == 0)
    {
        g_escravo_pending_mode_value = true;
        g_escravo_pending_mode_change = true;
        return true;
    }
    if (strcmp(line, "mode hopping") == 0)
    {
        g_escravo_pending_mode_value = false;
        g_escravo_pending_mode_change = true;
        return true;
    }
    if (strcmp(line, "reset") == 0)
    {
        g_escravo_pending_reset = true;
        return true;
    }
    if (strcmp(line, "regs") == 0)
    {
        // Dump de registradores sob demanda, sem mudar nenhum estado. Ver o
        // comentário acima em handle_escravo_command().
        g_escravo_pending_regs = true;
        return true;
    }
    if (strcmp(line, "drop_next_ack") == 0)
    {
        // Arma o descarte do próximo LinkAckV2, o que permite validar de forma
        // determinística o re-ack por perda de resposta.
        g_escravo_pending_drop_next_ack = true;
        return true;
    }
    return false;
}

// Consome as flags gravadas por
// handle_escravo_command() (possivelmente fora da task do escravo -- ver
// comentário acima) e executa a ação de verdade aqui, sempre dentro da task do
// escravo. Chamada do início de escravo_loop(), logo após
// process_escravo_serial().
static void process_escravo_pending_requests()
{
    if (g_escravo_pending_mode_change)
    {
        g_escravo_pending_mode_change = false;
        g_fixed_channel_mode = g_escravo_pending_mode_value;
        if (g_fixed_channel_mode)
        {
            tlm_event("escravo", "mode_fixed");
            guarded_printf("[ESCRAVO] Modo fixo: canal travado em %u\n", TEST_FIXED_CHANNEL);
        }
        else
        {
            tlm_event("escravo", "mode_hopping");
            guarded_println("[ESCRAVO] Modo hopping normal restaurado.");
        }
    }
    if (g_escravo_pending_reset)
    {
        g_escravo_pending_reset = false;
        guarded_println("[ESCRAVO] Reset solicitado via comando -- voltando ao escaneamento.");
        // O reset por comando zera a máscara. O mestre re-pareado mandará
        // 0xFFFF na sonda de qualquer forma, mas manter os dois consistentes
        // evita uma janela de discordância. O reset por perda de enlace
        // (reset_to_scanning direto) preserva a máscara.
        g_channel_mask = 0xFFFF;
        g_provisional_sessions_no_data = 0;
        reset_to_scanning();
    }
    if (g_escravo_pending_drop_next_ack)
    {
        g_escravo_pending_drop_next_ack = false;
        g_drop_next_ack = true;
        guarded_println("[ESCRAVO] drop_next_ack armado -- proximo LinkAckV2 sera descartado.");
    }
    if (g_escravo_pending_regs)
    {
        g_escravo_pending_regs = false;
        tlm_radio_regs("escravo", escravo_radio, "cmd");
        guarded_println("[ESCRAVO] Registradores do radio despejados (e=regs;why=cmd).");
    }
}

static void process_escravo_serial()
{
    // Com g_escravo_ready_sink registrado, a leitura da Serial não é feita aqui.
    // Sem o callback, o escravo lê normalmente.
    if (g_escravo_ready_sink)
        return;

    while (Serial.available())
    {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            if (g_escravo_cmd_len > 0)
            {
                g_escravo_cmd_buf[g_escravo_cmd_len] = '\0';
                if (!handle_escravo_command(g_escravo_cmd_buf))
                    guarded_printf("[ESCRAVO] Comando desconhecido: %s\n", g_escravo_cmd_buf);
                g_escravo_cmd_len = 0;
            }
            continue;
        }
        if (g_escravo_cmd_len < sizeof(g_escravo_cmd_buf) - 1)
            g_escravo_cmd_buf[g_escravo_cmd_len++] = c;
        else
            g_escravo_cmd_len = 0;
    }
}

// Posicao de `channel` em HOPPING_CHANNELS -- usada
// pra indexar g_resync_channel_ok/miss por posicao na tabela (nao pelo valor
// do canal). HOPPING_CHANNELS nao tem valores repetidos, entao a busca acha
// exatamente um indice pra qualquer canal que ja veio dali
// (current_channel/g_last_good_channel sempre vieram de
// get_next_active_channel() ou de HOPPING_CHANNELS diretamente).
static uint8_t channel_table_index(uint8_t channel)
{
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        if (HOPPING_CHANNELS[i] == channel)
            return i;
    }
    return 0; // nao deveria acontecer -- guarda defensiva
}

// Salta para o slot `new_slot`, derivado do tempo e não de um evento.
// Contabiliza antes o slot que acabou (PLR e qualidade do current_channel,
// usando g_hop_received_flag) e depois troca de canal.
static void escravo_hop_to(uint32_t new_slot)
{
    // --- contabiliza o slot que terminou ---
    g_window_expected++;
    g_session_expected++;
    if (g_hop_received_flag)
    {
        g_window_received++;
        g_session_received++;
        g_hops_since_rx = 0;
    }
    else
    {
        g_hops_since_rx++;
    }

    // Qualidade de recepção do canal que acabou (base do suspect_idx) -- ok se
    // recebeu algo válido neste slot, miss caso contrário.
    uint8_t quality_idx = channel_table_index(current_channel);
    if (g_hop_received_flag)
    {
        if (g_resync_channel_ok[quality_idx] < 0xFF)
            g_resync_channel_ok[quality_idx]++;
    }
    else
    {
        if (g_resync_channel_miss[quality_idx] < 0xFF)
            g_resync_channel_miss[quality_idx]++;
    }
    g_resync_quality_hops++;
    if (g_resync_quality_hops >= RESYNC_QUALITY_DECAY_HOPS)
    {
        for (uint8_t i = 0; i < TABLE_SIZE; i++)
        {
            g_resync_channel_ok[i] >>= 1;
            g_resync_channel_miss[i] >>= 1;
        }
        g_resync_quality_hops = 0;
    }

    g_hop_received_flag = false;

    if (g_window_expected >= g_window_size)
    {
        log_plr_window();
        g_window_expected = 0;
        g_window_received = 0;
    }

    // --- troca para o canal do novo slot ---
    hop_counter = new_slot;
    // O modo de canal fixo espelha o mestre (mesmo TEST_FIXED_CHANNEL, sem
    // seed nem máscara).
    current_channel = g_fixed_channel_mode ? TEST_FIXED_CHANNEL : get_next_active_channel(g_seed, hop_counter, g_channel_mask);
    escravo_radio.setChannel(current_channel);
    delayMicroseconds(500); // Assentamento do PLL (500 us; os 130 us nominais não bastam)
    escravo_radio.flush_rx(); // descarta payload do canal anterior retido na FIFO
    apply_scheduled_changes();
}

// Reancora o relógio ao slot do mestre quando a deriva dos cristais fez o
// slot local escorregar (|slot_local - master_slot| >= 1). No caso comum, em
// que os dois já estão alinhados, não faz nada e não perturba a fase.
// Recoloca hop_start_at para que current_slot(agora) == master_slot. Não troca
// o canal: se o pacote foi recebido, current_channel já é o canal de
// master_slot.
static void escravo_reanchor(uint32_t master_slot)
{
    if (hop_counter == master_slot)
        return; // caso comum: já alinhados
    hop_start_at = millis() - (uint32_t)master_slot * SLOT_MS;
    hop_counter = master_slot;
    tlm_printf("escravo", "reanchor", "master=%lu;ch=%u", (unsigned long)master_slot, current_channel);
}

// Canal (posição na tabela) que o escravo suspeita estar degradado: muitos
// misses recentes e nenhum sucesso recente, entre os canais ainda ativos na
// máscara. É uma evidência direta que o mestre não tem, pois ele não distingue
// a perda em um canal degradado de um dessincronismo. Reportado no
// FragmentAck.
static const uint8_t SUSPECT_MISS_MIN = 2;
static uint8_t escravo_suspect_channel()
{
    int best = -1;
    uint8_t best_miss = SUSPECT_MISS_MIN;
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        if ((g_channel_mask & (1u << i)) == 0)
            continue; // já banido -- não re-reportar
        if (g_resync_channel_ok[i] == 0 && g_resync_channel_miss[i] >= best_miss)
        {
            best_miss = g_resync_channel_miss[i];
            best = i;
        }
    }
    return best < 0 ? SUSPECT_NONE : (uint8_t)best;
}

// Monta e envia o LinkAckV2 que ecoa {nonce, seed} da sonda recebida. É usado
// tanto na primeira sonda válida (SCANNING -> PROVISIONAL) quanto no re-ack
// idempotente (mesmo nonce, ainda PROVISIONAL). O ack sai daqui sem nenhum
// print ou telemetria no meio, e só depois de chamar esta função o chamador
// pode logar. guarded_printf/tlm_printf competem pelo mutex de telemetria e podem atrasar o envio o bastante
// para perder a janela de espera do mestre.
static bool escravo_send_ack_for(const LinkProbeV2 &probe, bool &dropped_for_test)
{
    dropped_for_test = false;

    // Comando de teste "drop_next_ack": descarta o ack em vez de transmitir,
    // e é consumido de uma vez só.
    if (g_drop_next_ack)
    {
        g_drop_next_ack = false;
        dropped_for_test = true;
        return false;
    }

    LinkAckV2 ack = {MSG_LINK_ACK, PAIRING_PROTO_VER, probe.nonce, probe.seed, probe.mask};
    escravo_radio.stopListening();
    // radio_send() em vez de write(): ver shared/protocol.h (RF24::write()
    // pode repetir indefinidamente nesta versão da biblioteca). O mestre pode
    // não estar pronto para o auto-ack no exato instante, e a confirmação
    // real vem do LinkAckV2 que o mestre lê, não do ack de hardware.
    bool sent = radio_send(escravo_radio, &ack, sizeof(ack));
    escravo_radio.startListening();
    return sent;
}

static void escravo_loop()
{
    process_escravo_serial();
    process_escravo_pending_requests();

    // ---- BLINK NÃO-BLOQUEANTE (HEARTBEAT) ----
    if (!g_escravo_ready_sink)
    {
        static unsigned long last_blink = 0;
        if (millis() - last_blink >= 500)
        {
            last_blink = millis();
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        }
    }

    if (g_link_state == ESCRAVO_SCANNING)
    {
        if (millis() - g_pair_dwell_start >= PAIR_DWELL_MS)
        {
            g_pair_idx = (uint8_t)((g_pair_idx + 1) % PAIRING_CANDIDATE_COUNT);
            g_pair_dwell_start = millis();
            escravo_radio.setChannel(PAIRING_CANDIDATES[g_pair_idx]);
            // Descarta qualquer
            // pacote que tenha caído na FIFO enquanto escutava o canal
            // anterior, antes de escutar o novo -- mesmo
            // racional do lado do mestre (ver pick_new_pair_channel() em
            // mestre/src/node.h); conta se havia algo pra descartar (mede
            // FIFO velha atravessando troca de canal).
            if (escravo_radio.available())
                g_pair_flushed++;
            escravo_radio.flush_rx();
            tlm_printf("escravo", "pair_scan", "ch=%u", PAIRING_CANDIDATES[g_pair_idx]);

            // Um ciclo completo de varredura = passar pelos
            // PAIRING_CANDIDATE_COUNT candidatos uma vez -- emite e zera os
            // contadores a cada ciclo fechado.
            g_pair_cycle_dwells++;
            if (g_pair_cycle_dwells >= PAIRING_CANDIDATE_COUNT)
            {
                tlm_printf("escravo", "pair_stats",
                           "rx_total=%u;rx_probe=%u;rx_other=%u;acks_ok=%u;acks_fail=%u;flushed=%u",
                           g_pair_rx_total, g_pair_rx_probe, g_pair_rx_other, g_pair_acks_ok, g_pair_acks_fail,
                           g_pair_flushed);
                reset_pair_cycle_counters();
            }
        }

        uint8_t pipe;
        if (escravo_radio.available(&pipe))
        {
            g_pair_rx_total++;
            uint8_t size = escravo_radio.getDynamicPayloadSize();
            if (size == sizeof(LinkProbeV2))
            {
                LinkProbeV2 probe;
                escravo_radio.read(&probe, sizeof(probe));
                if (probe.type == MSG_LINK_PROBE)
                {
                    g_pair_rx_probe++;
                    // Provisional=false: escravo ainda escaneando -- toda
                    // sonda válida (ver PAIRING_PROTO_VER) inicia uma sessão
                    // nova (pair_decide_escravo() nunca devolve REACK aqui,
                    // ver shared/pairing.h).
                    PairDecision decision = pair_decide_escravo(false, 0, probe.ver, probe.nonce);
                    if (decision == PAIR_IGNORE)
                    {
                        // Versão de protocolo diferente -- não responde,
                        // só loga.
                        tlm_printf("escravo", "pair_ver_mismatch", "ver=%u;esperado=%u", probe.ver, PAIRING_PROTO_VER);
                    }
                    else
                    {
                        // Toda adocao aqui e sessao
                        // NOVA; no limiar, aborta (sem ack nem pair_ok) e recupera.
                        g_provisional_sessions_no_data++;
                        if (half_open_should_recover(g_provisional_sessions_no_data, HALF_OPEN_SESSIONS))
                        {
                            escravo_half_open_recover();
                            return;
                        }

                        g_session_nonce = probe.nonce;
                        g_seed = probe.seed;
                        g_channel_mask = probe.mask; // adota a blacklist persistida

                        bool dropped_for_test = false;
                        bool sent = escravo_send_ack_for(probe, dropped_for_test);

                        g_link_state = ESCRAVO_PROVISIONAL;
                        hop_counter = 0;
                        g_hops_since_rx = 0;
                        hop_start_at = millis() + HOP_START_DELAY_MS;
                        channel_deadline_start = hop_start_at;

                        if (!sent)
                        {
                            g_pair_acks_fail++;
                            if (dropped_for_test)
                                guarded_printf("[ESCRAVO] drop_next_ack: LinkAckV2 descartado de proposito (nonce=%u).\n", probe.nonce);
                            else if (!g_pair_ack_fail_reported)
                            {
                                g_pair_ack_fail_reported = true;
                                guarded_printf("[ESCRAVO] Falha ao enviar LinkAckV2 em ch=%u (radio_send).\n", PAIRING_CANDIDATES[g_pair_idx]);
                            }
                        }
                        else
                        {
                            g_pair_acks_ok++;
                        }

                        guarded_printf("[ESCRAVO] Pareamento confirmado em ch=%u nonce=%u. Aguardando dado...\n",
                                      PAIRING_CANDIDATES[g_pair_idx], probe.nonce);
                        tlm_printf("escravo", "pair_ok", "ch=%u;nonce=%u", PAIRING_CANDIDATES[g_pair_idx], probe.nonce);
                    }
                }
                else
                {
                    // Mesmo tamanho de LinkProbeV2, mas tipo diferente de
                    // MSG_LINK_PROBE -- pacote "de outro assunto".
                    g_pair_rx_other++;
                }
            }
            else
            {
                uint8_t dump[32];
                escravo_radio.read(dump, size);
                g_pair_rx_other++;
            }
        }

        return;
    }

    // A resposta perdida é recuperada por re-ack: enquanto está em estado
    // provisório e ainda no canal de pareamento (hop_start_at não chegou), o
    // escravo só espera por re-sondas. Nenhum FragmentPacket é esperado nesta
    // janela, pois o mestre só começa a saltar depois de aceitar o ack e só
    // então agenda o próprio hop_start_at.
    if (g_link_state == ESCRAVO_PROVISIONAL && millis() < hop_start_at)
    {
        uint8_t pipe;
        if (escravo_radio.available(&pipe))
        {
            uint8_t size = escravo_radio.getDynamicPayloadSize();
            if (size == sizeof(LinkProbeV2))
            {
                LinkProbeV2 probe;
                escravo_radio.read(&probe, sizeof(probe));
                if (probe.type == MSG_LINK_PROBE)
                {
                    PairDecision decision = pair_decide_escravo(true, g_session_nonce, probe.ver, probe.nonce);
                    if (decision == PAIR_IGNORE)
                    {
                        tlm_printf("escravo", "pair_ver_mismatch", "ver=%u;esperado=%u", probe.ver, PAIRING_PROTO_VER);
                    }
                    else
                    {
                        bool is_new_session = (decision == PAIR_ADOPT_NEW);
                        // Re-ack (PAIR_REACK) não conta para g_provisional_sessions_no_data.
                        if (is_new_session)
                        {
                            g_provisional_sessions_no_data++;
                            if (half_open_should_recover(g_provisional_sessions_no_data, HALF_OPEN_SESSIONS))
                            {
                                escravo_half_open_recover();
                                return;
                            }
                        }
                        g_session_nonce = probe.nonce;
                        g_seed = probe.seed;
                        g_channel_mask = probe.mask; // adota a blacklist persistida

                        bool dropped_for_test = false;
                        bool sent = escravo_send_ack_for(probe, dropped_for_test);

                        // Nota: o último ack entregue define o
                        // alinhamento -- rearma hop_start_at a cada sonda
                        // válida respondida (mesma sessão ou nova), para o
                        // mestre e o escravo começarem o salto alinhados
                        // mesmo que um ack anterior tenha se perdido.
                        hop_start_at = millis() + HOP_START_DELAY_MS;
                        channel_deadline_start = hop_start_at;
                        hop_counter = 0;
                        g_hops_since_rx = 0;

                        if (!sent)
                        {
                            if (dropped_for_test)
                                guarded_printf("[ESCRAVO] drop_next_ack: LinkAckV2 descartado de proposito (nonce=%u).\n", probe.nonce);
                            else if (!g_pair_ack_fail_reported)
                            {
                                g_pair_ack_fail_reported = true;
                                guarded_printf("[ESCRAVO] Falha ao enviar LinkAckV2 em ch=%u (radio_send).\n", PAIRING_CANDIDATES[g_pair_idx]);
                            }
                        }

                        tlm_printf("escravo", is_new_session ? "pair_ok" : "pair_reack",
                                   "ch=%u;nonce=%u", PAIRING_CANDIDATES[g_pair_idx], probe.nonce);
                    }
                }
                else
                {
                    uint8_t dump[32];
                    escravo_radio.read(dump, size);
                }
            }
            else
            {
                uint8_t dump[32];
                escravo_radio.read(dump, size);
            }
        }
        return;
    }

    // A partir daqui, hop_start_at já passou (ver os dois `return` acima).
    // g_link_state é PROVISIONAL (aguardando o primeiro FragmentPacket válido
    // para confirmar) ou CONFIRMED (salto normal).
    if (g_link_state == ESCRAVO_PROVISIONAL && (millis() - hop_start_at) >= SEED_WAIT_TIMEOUT_MS)
    {
        // Enlace provisório sem dados volta à varredura: nenhum FragmentPacket
        // válido chegou a tempo depois do início do salto. O caminho de volta
        // a escanear é o de sempre, incluindo radio_reinit().
        guarded_println("[ESCRAVO] Nenhum fragmento valido a tempo -- voltando a escanear.");
        tlm_event("escravo", "pair_timeout");
        g_link_state = ESCRAVO_SCANNING;
        g_pair_dwell_start = millis();
        reset_pair_cycle_counters();
        // Dump de registradores também neste caminho, por onde passa um
        // handshake meio-aberto no lado do escravo. O dump pré-reinit
        // (why=pair_timeout_pre) vem antes de radio_reinit(), pelo mesmo
        // motivo de reset_to_scanning() acima.
        tlm_radio_regs("escravo", escravo_radio, "pair_timeout_pre");
        radio_reinit();
        tlm_radio_regs("escravo", escravo_radio, "pair_timeout");
        return;
    }

    // O slot de salto vem do tempo decorrido desde a âncora comum do pareamento
    // (hop_start_at), não de eventos de ack ou RX. Na fronteira do slot os dois
    // lados saltam juntos (mesmo canal por construção, pois o canal é
    // f(seed, slot, mask)). Um slot degradado é apenas perdido, e no próximo
    // os dois já estão em um canal novo, alinhados. O escravo reancora o
    // relógio pelo hop_counter do pacote quando a deriva dos cristais faz o
    // slot escorregar.
    if (!g_time_synced)
    {
        // Preâmbulo de sincronismo: mantém o canal do slot 0 e escuta, e ancora
        // no primeiro fragmento válido (tratado no bloco de recepção abaixo).
        // Sem isto, o desvio de fase do handshake deixaria os dois em canais
        // diferentes.
        uint8_t ch0 = g_fixed_channel_mode ? TEST_FIXED_CHANNEL : get_next_active_channel(g_seed, 0, g_channel_mask);
        if (current_channel != ch0)
        {
            current_channel = ch0;
            hop_counter = 0;
            escravo_radio.setChannel(ch0);
            delayMicroseconds(500);
            escravo_radio.flush_rx();
        }
    }
    else
    {
        uint32_t slot = current_slot(millis(), hop_start_at);
        if (slot != hop_counter)
            escravo_hop_to(slot);
    }

    // Escuta o canal do slot corrente (roda em todo loop, não num else de timeout)
    uint8_t current_pipe;
    if (escravo_radio.available(&current_pipe))
    {
        if (current_pipe == 1)
        {
            uint8_t dt_size = escravo_radio.getDynamicPayloadSize();

            if (dt_size == sizeof(FragmentPacket))
            {
                FragmentPacket pkt;
                escravo_radio.read(&pkt, sizeof(pkt));

                if (pkt.type == MSG_FRAGMENT && pkt.total_fragments > 0 && pkt.total_fragments <= MAX_FRAGMENTS)
                {
                    // RX válido: marca o slot como recebido, reancora o relógio
                    // se derivou, e atualiza o timer de perda por tempo. NADA de
                    // print/telemetria antes do ACK (atrasariam o ack).
                    g_hop_received_flag = true;
                    g_hops_since_rx = 0;
                    g_last_valid_rx_ms = millis();
                    g_last_good_channel = current_channel;
                    if (!g_time_synced)
                    {
                        // Bootstrap: primeiro fragmento válido -- ancora o relógio
                        // ao slot do mestre (agora = meio do slot pkt.hop_counter)
                        // e entra no salto por tempo. Incondicional (o reanchor
                        // normal só corrige slip, mas aqui hop_counter ainda pode
                        // coincidir com o do mestre e não dispararia).
                        hop_start_at = millis() - (uint32_t)pkt.hop_counter * SLOT_MS;
                        hop_counter = pkt.hop_counter;
                        g_time_synced = true;
                        g_last_valid_rx_ms = millis(); // arma o timer de perda só a partir do sync
                        // Novo alvo de fase a partir dos proximos fragmentos
                        phase_servo_reset(g_phase_servo);
                        g_phase_tlm_last_ms = millis();
                        g_phase_tlm_n = 0;
                        g_phase_tlm_adj = 0;
                        tlm_printf("escravo", "time_sync", "master=%lu;ch=%u", (unsigned long)pkt.hop_counter, current_channel);
                    }
                    else
                    {
                        bool slipped = (hop_counter != pkt.hop_counter);
                        escravo_reanchor(pkt.hop_counter);
                        if (slipped)
                        {
                            // Reancoragem de slot inteiro: alvo e filtro antigos invalidos
                            phase_servo_reset(g_phase_servo);
                        }
                        else if (pkt.slot_phase_ms != PHASE_UNKNOWN)
                        {
                            // Sinal do erro "e", definido em shared/time_sync.h
                            long fase_escravo = (long)(g_last_valid_rx_ms - (hop_start_at + (unsigned long)pkt.hop_counter * SLOT_MS));
                            long e = fase_escravo - (long)pkt.slot_phase_ms;
                            bool was_enabled = g_phase_servo.enabled;
                            int8_t adj = phase_servo_update(g_phase_servo, (int32_t)e, (uint32_t)g_last_valid_rx_ms);
                            if (adj != 0)
                            {
                                hop_start_at += (long)adj;
                                g_phase_tlm_adj += adj;
                            }
                            if (was_enabled)
                                g_phase_tlm_n++;
                        }
                    }

                    bool is_new_message = (current_msg_id != pkt.msg_id);
                    if (is_new_message)
                        reset_message_state(pkt.msg_id, pkt.total_fragments);

                    bool fragment_stored = false;
                    if (pkt.fragment_index < expected_total_fragments && pkt.payload_len <= FRAGMENT_DATA_SIZE)
                    {
                        size_t offset = (size_t)pkt.fragment_index * FRAGMENT_DATA_SIZE;
                        if (offset + pkt.payload_len <= MAX_MESSAGE_SIZE)
                        {
                            memcpy(assembled_message + offset, pkt.payload, pkt.payload_len);
                            if (!received_bitmap[pkt.fragment_index]) // dedup (SEQN)
                            {
                                received_bitmap[pkt.fragment_index] = true;
                                received_count++;
                            }
                            fragment_stored = true;
                        }
                    }

                    bool complete = is_message_complete();

                    FragmentAck ack;
                    ack.type = MSG_FRAGMENT_ACK;
                    ack.msg_id = pkt.msg_id;
                    ack.fragment_index = pkt.fragment_index;
                    ack.complete = complete ? 1 : 0;
                    ack.suspect_idx = escravo_suspect_channel();

                    escravo_radio.stopListening();
                    radio_send(escravo_radio, &ack, sizeof(ack));
                    escravo_radio.startListening();

                    // Primeiro FragmentPacket válido confirma o enlace.
                    bool just_confirmed = (g_link_state == ESCRAVO_PROVISIONAL);
                    if (just_confirmed)
                    {
                        g_link_state = ESCRAVO_CONFIRMED;
                        g_provisional_sessions_no_data = 0;
                        reset_plr_counters();
                    }

                    // Prints adiados pra depois do ack.
                    // Telemetria a cada ~5 s; a divergência é logada uma vez.
                    if (g_phase_servo.just_disabled)
                    {
                        g_phase_servo.just_disabled = false;
                        tlm_printf("escravo", "phase", "state=disabled;err=%ld", (long)phase_servo_err_ms(g_phase_servo));
                    }
                    else if (g_time_synced && g_phase_servo.enabled && millis() - g_phase_tlm_last_ms >= PHASE_TLM_INTERVAL_MS)
                    {
                        g_phase_tlm_last_ms = millis();
                        tlm_printf("escravo", "phase", "err=%ld;adj=%d;n=%u", (long)phase_servo_err_ms(g_phase_servo), (int)g_phase_tlm_adj, (unsigned)g_phase_tlm_n);
                        g_phase_tlm_adj = 0;
                        g_phase_tlm_n = 0;
                    }
                    if (just_confirmed)
                    {
                        tlm_printf("escravo", "pair_confirm", "ch=%u", current_channel);
                        guarded_printf("[ESCRAVO] Enlace confirmado (primeiro fragmento recebido) em ch=%u.\n", current_channel);
                        notify_ready(true);
                    }
                    if (is_new_message)
                        guarded_printf("[ESCRAVO] Nova mensagem msg_id=%u com %u fragmentos\n", pkt.msg_id, pkt.total_fragments);
                    if (fragment_stored)
                        guarded_printf("[ESCRAVO] Canal=%u frag=%u/%u recebida (len=%u)\n",
                                      current_channel, pkt.fragment_index + 1, expected_total_fragments, pkt.payload_len);

                    if (complete && !completion_logged)
                    {
                        assembled_message[MAX_MESSAGE_SIZE] = '\0';
                        guarded_printf("[ESCRAVO] Mensagem completa reconstruida: %s\n", assembled_message);
                        tlm_event("escravo", "msg_done");
                        completion_logged = true;
                    }
                }
                else
                {
                    guarded_println("[ESCRAVO] Pacote ignorado por formato invalido.");
                }
            }
            else if (dt_size == sizeof(ControlSeedPacket)) // == sizeof(ControlBlacklistPacket)
            {
                uint8_t raw[sizeof(ControlSeedPacket)];
                escravo_radio.read(raw, dt_size);
                uint8_t ctrl_type = raw[0];

                if (ctrl_type == MSG_CTRL_SEED)
                {
                    ControlSeedPacket pkt;
                    memcpy(&pkt, raw, sizeof(pkt));
                    g_hop_received_flag = true;
                    g_hops_since_rx = 0;
                    g_last_valid_rx_ms = millis();
                    g_last_good_channel = current_channel;
                    escravo_reanchor(pkt.hop_counter);

                    g_seed_apply_scheduled = true;
                    g_seed_apply_value = pkt.new_seed;
                    g_seed_apply_at = pkt.apply_at_hop;

                    ControlAck ack = {MSG_CTRL_ACK, pkt.apply_at_hop};
                    escravo_radio.stopListening();
                    radio_send(escravo_radio, &ack, sizeof(ack));
                    escravo_radio.startListening();
                    tlm_printf("escravo", "rekey_ack", "kind=seed;seed=%u;apply=%lu", pkt.new_seed, pkt.apply_at_hop);
                }
                else if (ctrl_type == MSG_CTRL_BLACKLIST)
                {
                    ControlBlacklistPacket pkt;
                    memcpy(&pkt, raw, sizeof(pkt));
                    g_hop_received_flag = true;
                    g_hops_since_rx = 0;
                    g_last_valid_rx_ms = millis();
                    g_last_good_channel = current_channel;
                    escravo_reanchor(pkt.hop_counter);

                    g_mask_apply_scheduled = true;
                    g_mask_apply_value = pkt.mask;
                    g_mask_apply_at = pkt.apply_at_hop;

                    ControlAck ack = {MSG_CTRL_ACK, pkt.apply_at_hop};
                    escravo_radio.stopListening();
                    radio_send(escravo_radio, &ack, sizeof(ack));
                    escravo_radio.startListening();
                    tlm_printf("escravo", "rekey_ack", "kind=blacklist;mask=0x%04X;apply=%lu", pkt.mask, pkt.apply_at_hop);
                }
                else
                {
                    guarded_println("[ESCRAVO] Pacote de controle com tipo desconhecido, descartado.");
                }
            }
            else
            {
                uint8_t dump[32];
                escravo_radio.read(dump, dt_size);
                guarded_printf("[ESCRAVO] Payload inesperado recebido (%d bytes), descartado.\n", dt_size);
            }
        }
        else
        {
            uint32_t dump_buffer;
            escravo_radio.read(&dump_buffer, sizeof(dump_buffer));
        }
    }

    // Perda de enlace por tempo sem recepção válida. Só vale depois do
    // sincronismo: durante o bootstrap (PROVISIONAL, ainda sem sincronismo) o
    // relógio não travou e g_last_valid_rx_ms não foi setado, e quem limita o
    // bootstrap é o SEED_WAIT_TIMEOUT_MS do estado PROVISIONAL. Sem este gate, a
    // checagem dispararia já na primeira iteração do bootstrap
    // (millis() - 0 >= LINK_LOSS_MS) e o escravo voltaria a escanear antes de
    // receber qualquer coisa.
    if (g_time_synced && millis() - g_last_valid_rx_ms >= LINK_LOSS_MS)
    {
        reset_to_scanning();
        return;
    }
}

#endif // ESCRAVO_NODE_H
