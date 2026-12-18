#ifndef PROTOCOL_H
#define PROTOCOL_H

// Definições compartilhadas por mestre/src/node.h e escravo/src/node.h
// (MessageType, tamanhos de pacote, endereços). Ter uma única fonte evita que
// os pacotes de controle de troca de seed e de blacklist divirjam entre os
// dois lados.

#ifdef ARDUINO
#include <Arduino.h>
#include <RF24.h>
#else
#include <cstdint>
#include <cstddef>
typedef uint8_t byte;
#endif

// RESYNC_PARK_MAX_MS abaixo depende de TABLE_SIZE (shared/hopping.h). O
// hopping.h é incluído aqui, em vez de exigir que todo consumidor de
// protocol.h o inclua antes, porque ele não depende de nada deste header (sem
// risco de inclusão circular) e nem todo consumidor segue essa ordem (por
// exemplo, shared/pairing.h inclui só protocol.h).
#include "hopping.h"

static const byte masterAddress[6] = "MSTR1";
static const byte slaveAddress[6] = "SLV01";

#ifdef ARDUINO
// Substituto seguro para RF24::write(). A versão da biblioteca usada (RF24
// 1.6.2) tem um defeito em write(buf, len, multicast): o laço
// "do { startFastWrite(...); } while (errHandler(&doRecovery) < 0);" nunca
// sai, porque errHandler() testa "if (doRecovery)" (o ponteiro, sempre não
// nulo) em vez de "if (*doRecovery)" (o valor). Toda vez que o timeout
// interno de 95 ms dispara, ele retorna -1 de novo e o laço tenta outra vez
// para sempre, se TX_DS/TX_DF nunca forem setados (par fora de alcance ou em
// outro canal). Sem isso, o mestre travaria na primeira sonda de pareamento
// sem escravo presente no canal.
//
// writeFast() + txStandBy(timeout) usam um caminho de erro diferente e
// limitado (o timeout é explícito em txStandBy, sem a checagem de ponteiro
// sempre verdadeira). O envio é sempre com multicast=true (NO_ACK), porque a
// confirmação real de qualquer troca deste protocolo vem de um pacote de
// resposta explícito, lido separadamente (LinkAckV2, FragmentAck ou
// ControlAck). O ACK de hardware do NRF24 nunca é usado para saber se algo
// funcionou, então write() só precisa terminar, e não confirmar a entrega.
static const uint32_t RADIO_WRITE_TIMEOUT_MS = 50;

static inline bool radio_send(RF24 &radio, const void *buf, uint8_t len)
{
    radio.flush_tx(); // Garante a FIFO limpa: um payload preso de uma
                       // Tentativa anterior travaria writeFast() em
                       // TX_FULL para sempre.
    bool queued = radio.writeFast(buf, len, true);
    if (!queued)
        return false;
    return radio.txStandBy(RADIO_WRITE_TIMEOUT_MS, true);
}
#endif // ARDUINO

enum MessageType : uint8_t
{
    MSG_LINK_PROBE = 1,
    MSG_LINK_ACK = 2,
    MSG_FRAGMENT = 3,
    MSG_FRAGMENT_ACK = 4,
    // Os valores 5 e 6 ficam vagos de propósito: a seed viaja dentro da
    // própria sonda e do ack (LinkProbeV2/LinkAckV2), sem troca separada, e
    // reaproveitar os valores poderia fazer um log antigo ser reinterpretado
    // por engano.
    // Pacotes de controle, enviados no lugar do próximo fragmento quando há
    // uma renegociação pendente (fila de prioridade simples).
    MSG_CTRL_SEED = 7,
    MSG_CTRL_BLACKLIST = 8,
    MSG_CTRL_ACK = 9
};

// Versão do protocolo de pareamento, transportada em LinkProbeV2/LinkAckV2.
// Um nó com versão incompatível não deve ser confundido com esta: `ver`
// diferente => ignora e loga `pair_ver_mismatch` (ver shared/pairing.h
// pair_decide_escravo()).
static const uint8_t PAIRING_PROTO_VER = 2;

static const uint8_t FRAGMENT_DATA_SIZE = 20;

// -------------------------------------------------------------
// Pareamento
// -------------------------------------------------------------
// 8 candidatos espalhados pela banda, para sempre haver um canal livre onde
// parear. O 76 é o primeiro candidato.
static const uint8_t PAIRING_CANDIDATES[8] = {76, 90, 96, 101, 108, 114, 119, 124};
static const uint8_t PAIRING_CANDIDATE_COUNT = 8;

// O handshake v2 manda a sonda a cada LINK_RETRY_MS e só precisa aguardar o
// ack por alguns ms (LINK_ACK_WAIT_MS), e não o round-trip completo de uma
// troca de seed separada.
static const uint32_t LINK_RETRY_MS = 100;     // mestre: intervalo entre MSG_LINK_PROBE
static const uint32_t LINK_ACK_WAIT_MS = 30;   // mestre: espera por MSG_LINK_ACK após a sonda
static const uint32_t PAIR_CAMP_MS = 4500;     // mestre: tempo de espera em um candidato antes de passar ao próximo
// Escravo: tempo escutando cada candidato. DEVE ser maior que LINK_RETRY_MS:
// qualquer janela de escuta mais larga que o intervalo entre sondas do mestre
// garante pegar pelo menos uma sonda, não importa a fase relativa entre os dois
// relógios livres (o millis() de cada placa começa em um instante diferente).
// Com dwell menor que o intervalo de sonda, a janela de escuta poderia cair
// sempre entre duas sondas consecutivas e nunca convergir.
//
// Duas invariantes de cobertura temporal do encontro são checadas em
// compilação, para que uma mudança futura de constante não pare de convergir
// silenciosamente:
//   1) PAIR_DWELL_MS >= 2 * LINK_RETRY_MS: cada janela de escuta do escravo
//      contém pelo menos DUAS sondas do mestre (folga sobre o caso de uma
//      sonda, cobrindo a perda isolada de uma delas).
//   2) PAIR_CAMP_MS >= 2 * PAIRING_CANDIDATE_COUNT * PAIR_DWELL_MS: cada
//      espera do mestre em um candidato dura pelo menos DOIS ciclos completos
//      de varredura do escravo pelos 8 candidatos (uma espera mais curta
//      poderia terminar sem o escravo ter passado pelo canal).
static const uint32_t PAIR_DWELL_MS = 250;
static const uint32_t PAIR_MEASURE_SAMPLES = 20; // mestre: amostras de testCarrier() por candidato

static_assert(PAIR_DWELL_MS >= 2 * LINK_RETRY_MS,
              "PAIR_DWELL_MS precisa ser >= 2x LINK_RETRY_MS (cobertura de pelo menos 2 sondas por janela de escuta)");
static_assert(PAIR_CAMP_MS >= 2 * (uint32_t)PAIRING_CANDIDATE_COUNT * PAIR_DWELL_MS,
              "PAIR_CAMP_MS precisa ser >= 2x PAIRING_CANDIDATE_COUNT x PAIR_DWELL_MS (pelo menos 2 ciclos completos de varredura por acampamento)");

// O pareamento usa o mesmo mecanismo de evitar canal ruim da blacklist de
// canais de dados, aplicado aos PAIRING_CANDIDATES em vez de HOPPING_CHANNELS
// (ver mestre/src/node.h note_candidate_result()). Um candidato pode medir
// "quieto" por RPD (measure_and_pick_candidate) e mesmo assim falhar
// repetidamente na troca de pacotes real, então a medida de energia não
// substitui a evidência de sucesso ou falha do protocolo. O limiar é menor que
// CHANNEL_FAIL_THRESHOLD porque cada falha aqui já consumiu um PAIR_CAMP_MS
// inteiro (ou uma tentativa de handshake que não confirmou dado), enquanto no
// salto de dados cada falha é só 1 hop.
static const uint8_t PAIR_FAIL_THRESHOLD = 3;
// Em "rounds" de seleção de candidato (não hops, que ainda não existem
// antes de parear) -- ver g_pair_round em mestre/src/node.h.
static const uint32_t PAIR_RECOVERY_ROUNDS = 12;
// Sessões provisórias seguidas sem nenhum FragmentPacket que o escravo tolera
// antes de forçar a recuperação.
static const uint8_t HALF_OPEN_SESSIONS = 4;

static const uint32_t HOP_START_DELAY_MS = 900;

// -------------------------------------------------------------
// O salto avança por tempo, não por evento.
// -------------------------------------------------------------
// slot = (millis() - hop_start_at) / SLOT_MS nos dois lados, e o canal é
// get_next_active_channel(seed, slot, mask). Como o canal é função só do tempo
// e da seed e da máscara (compartilhadas), mestre e escravo estão no mesmo
// canal por construção, tenha ou não passado pacote. Um slot degradado é só
// desperdiçado, e no próximo os dois já estão em um canal novo, alinhados.
static const uint32_t SLOT_MS = 30;       // duração de cada slot de salto
// O mestre não transmite nos últimos SLOT_GUARD_MS do slot. A guarda absorve o
// assentamento do rádio (cerca de 500 us) e o desvio inicial de 1 a 2 ms entre
// as duas âncoras (vindas do mesmo handshake de pareamento), para que um envio
// não cruze a fronteira do slot.
static const uint32_t SLOT_GUARD_MS = 4;
// Espera de ack por tentativa dentro de um slot (o mestre pode tentar mais de
// uma vez no mesmo slot, e cada envio espera até ATTEMPT_ACK_WAIT_MS pelo ack).
// Deve ser >= a latência típica de ack (cerca de 14 ms), para normalmente pegar
// o ack na primeira tentativa, e <= (SLOT_MS - SLOT_GUARD_MS), para caber no
// slot.
static const uint32_t ATTEMPT_ACK_WAIT_MS = 15;
// Perda de enlace por tempo sem recepção válida, de cerca de 5 s. A deriva dos
// cristais, de cerca de 80 us/s, leva cerca de 375 s para escorregar um slot, e
// a maioria dos slots chega mesmo com perdas isoladas, reancorando o relógio.
static const uint32_t LINK_LOSS_MS = 5000;
// Slot comum aos dois lados (canal é f(seed, slot, mask)). O anchor é o
// hop_start_at local, fixado no pareamento.
static inline uint32_t current_slot(uint32_t now_ms, uint32_t anchor_ms)
{
    return (uint32_t)(now_ms - anchor_ms) / SLOT_MS;
}
// Constantes do mecanismo de salto por evento, não usadas pelo firmware atual
// (o salto é por tempo). ATTEMPT_TIMEOUT_MS é mantida por ser usada em
// RESYNC_PARK_MAX_MS e nos static_assert abaixo; ESCRAVO_LISTEN_MS e
// ACK_TIMEOUT_MS não são referenciadas em outro ponto.
static const uint32_t ATTEMPT_TIMEOUT_MS = 30;
static const uint32_t ESCRAVO_LISTEN_MS = 60;
static const uint32_t ACK_TIMEOUT_MS = 120;
static const uint32_t SEED_WAIT_WINDOW_MS = 3000; // Seed não bloqueante: janela na serial antes do default
// Com o handshake v2, a seed viaja na própria LinkProbeV2/LinkAckV2 (ver
// shared/pairing.h). Este timeout é a espera pela CONFIRMAÇÃO do enlace: o
// escravo entra pareado-provisório ao responder uma sonda válida (ver
// PAIR_ADOPT_NEW e PAIR_REACK em pairing.h) e só sai desse estado quando o
// primeiro FragmentPacket válido chega depois do início do salto (confirma o
// enlace, pair_confirm) ou quando este timeout esgota, contado a partir do
// hop_start_at corrente (rearmado a cada re-ack recebido enquanto provisório).
// Nesse caso o escravo volta a escanear. Sem o timeout, um escravo que
// respondeu, mas cujo ack nunca chegou ao mestre, ficaria preso esperando um
// dado que não vem.
static const uint32_t SEED_WAIT_TIMEOUT_MS = 3000;
static const uint16_t SEED_DEFAULT = 42;

// Perda de sincronismo no mestre: depois de LOSS_HOPS hops sem ACK válido, o
// mestre volta ao estado de pareamento (a mesma máquina de estados serve ao
// primeiro encontro e à recuperação após falha). 180 hops correspondem a cerca
// de 5,5 s, a ~30 ms por hop. O escravo usa o critério por tempo sem recepção
// válida (LINK_LOSS_MS).
static const uint32_t LOSS_HOPS = 180;

// Uma defasagem de 1 canal entre mestre e escravo (ack perdido logo após um
// fragmento recebido) não se corrige sozinha enquanto nenhum pacote chega a
// nenhum dos dois lados. Com o salto por tempo, um miss isolado não desalinha
// mais, então o estacionamento é o último recurso: só dispara depois de
// RESYNC_MISS_HOPS timeouts de hop consecutivos sem nada válido, o que indica
// um desalinhamento sustentado e não um canal degradado pontual. Não é usado
// pelo firmware atual (salto por tempo); mantido e testado como lógica pura.
static const uint8_t RESYNC_MISS_HOPS = 45;
// O estacionamento dura no máximo (TABLE_SIZE + 2) hops do mestre. TABLE_SIZE
// cobre um ciclo completo da permutação pseudoaleatória sobre a máscara de
// canais ativa (ver shared/hopping.h), e os 2 hops extras são folga.
// Cada hop custa ATTEMPT_TIMEOUT_MS.
static const uint32_t RESYNC_PARK_MAX_MS = (uint32_t)(TABLE_SIZE + 2) * ATTEMPT_TIMEOUT_MS;

// Orçamento verificado em compilação: a ressincronização completa (hops até
// estacionar mais o tempo estacionado) tem que terminar antes de o mestre
// desistir por LOSS_HOPS, senão o mestre re-pareia enquanto o escravo ainda
// tentaria se recuperar sozinho.
static_assert(RESYNC_MISS_HOPS * ATTEMPT_TIMEOUT_MS + RESYNC_PARK_MAX_MS < LOSS_HOPS * ATTEMPT_TIMEOUT_MS,
              "orcamento de ressincronizacao (RESYNC_MISS_HOPS + estacionamento) precisa terminar antes do mestre declarar LOSS_HOPS");

// Número de falhas para banir um canal. Como a atribuição de falha é restrita a
// perdas isoladas (ATTRIB_MAX_HOPS_SINCE_ACK em mestre/src/node.h), quase só o
// canal realmente degradado acumula falhas, então um limiar baixo o bane mais
// rápido sem banir canais bons por causa de uma rajada de dessincronismo. O
// escravo (suspect_idx) dá a evidência direta, e a regra de atribuição evita
// penalizar canais bons. O limiar conta visitas ao canal ruim, e não tempo:
// com 16 canais percorridos em ordem de permutação, o canal degradado é
// visitado cerca de uma vez a cada 16 hops.
static const uint8_t CHANNEL_FAIL_THRESHOLD = 3;
// Hops que um canal precisa passar excluído antes de ser reincluído às cegas
// (ver shared/hopping.h update_channel_mask()). Bem maior que
// CHANNEL_FAIL_THRESHOLD para não oscilar. 1500 hops correspondem a cerca de
// 45 s, a ~30 ms por hop.
static const uint32_t RECOVERY_COOLDOWN_HOPS = 1500;
static const uint8_t CONTROL_RETRY_HOPS = 45;    // hops repetindo o controle (cerca de 1,3 s a ~30 ms por hop)
static const uint8_t CONTROL_APPLY_MARGIN = 15;  // folga entre confirmação e troca (cerca de 450 ms a ~30 ms por hop)

// Handshake de pareamento v2, com duas mensagens que carregam o nonce de
// sessão e a seed juntos. `ver` (PAIRING_PROTO_VER) protege contra confundir
// nós com versões diferentes do protocolo. `nonce` identifica a tentativa (novo
// a cada espera do mestre em um candidato, ver esp_random() em
// mestre/src/node.h). `seed` viaja na própria sonda e no ack, sem troca à
// parte. A decisão de aceitar, re-ackar, adotar nova sessão ou ignorar é
// lógica pura em shared/pairing.h.
struct __attribute__((packed)) LinkProbeV2
{
    uint8_t type; // MSG_LINK_PROBE
    uint8_t ver;
    uint16_t nonce;
    uint16_t seed;
    // A blacklist persiste através do re-pareamento (o mestre não zera a
    // máscara num reset causado por perda de enlace). Para o escravo
    // re-pareado saltar no mesmo conjunto de canais, a máscara viaja na própria
    // sonda. Sem isto, o mestre saltaria em 15 canais e o escravo em 16,
    // dessincronizando.
    uint16_t mask;
};

struct __attribute__((packed)) LinkAckV2
{
    uint8_t type; // MSG_LINK_ACK
    uint8_t ver;
    uint16_t nonce;
    uint16_t seed;
    uint16_t mask; // eco da máscara da sonda (confirmação)
};

struct __attribute__((packed)) FragmentPacket
{
    uint8_t type;
    uint16_t msg_id;
    uint8_t fragment_index;
    uint8_t total_fragments;
    uint8_t payload_len;
    char payload[FRAGMENT_DATA_SIZE];
    uint32_t hop_counter; // resync do contador de hop
    // Fase do mestre no slot (ms) no envio, ou PHASE_UNKNOWN (0xFF) no
    // bootstrap.
    uint8_t slot_phase_ms;
};

struct __attribute__((packed)) FragmentAck
{
    uint8_t type;
    uint16_t msg_id;
    uint8_t fragment_index;
    uint8_t complete;
    // O escravo é quem tem evidência direta de qual canal está degradado: ele
    // não recebe nesse canal enquanto recebe normalmente nos outros. O mestre,
    // vendo só os próprios misses, não distingue "canal degradado" de "escravo
    // dessincronizado". Então o escravo reporta aqui o índice (posição em
    // HOPPING_CHANNELS) do canal que considera degradado (0xFF = nenhum), e o
    // mestre usa isso como evidência autoritativa para banir o canal certo, sem
    // penalizar canais bons.
    uint8_t suspect_idx;
};

static const uint8_t SUSPECT_NONE = 0xFF;

// ControlSeedPacket e ControlBlacklistPacket têm o mesmo tamanho (11 bytes).
// Os dois só aparecem quando há controle pendente (nunca simultâneos), e o
// campo `type` (primeiro byte dos dois) os distingue no receptor.
//
// Ambos carregam `hop_counter`. Enquanto há controle pendente, o mestre manda
// o pacote de controle no lugar do fragmento em todo hop até ser confirmado
// (send_pending_control_if_any() em mestre/src/node.h). Um escravo estacionado
// (ver RESYNC_MISS_HOPS acima) pode então nunca ver um FragmentPacket, e sem
// este campo não teria de onde adotar o contador de hop do mestre para sair do
// estacionamento.
struct __attribute__((packed)) ControlSeedPacket
{
    uint8_t type; // MSG_CTRL_SEED
    uint16_t new_seed;
    uint32_t apply_at_hop;
    uint32_t hop_counter; // hop corrente do mestre no envio
};

struct __attribute__((packed)) ControlBlacklistPacket
{
    uint8_t type; // MSG_CTRL_BLACKLIST
    uint16_t mask;
    uint32_t apply_at_hop;
    uint32_t hop_counter; // hop corrente do mestre no envio
};

struct __attribute__((packed)) ControlAck
{
    uint8_t type; // MSG_CTRL_ACK
    uint32_t apply_at_hop;
};

static_assert(sizeof(LinkProbeV2) <= 32, "LinkProbeV2 excede 32 bytes do NRF24");
static_assert(sizeof(LinkAckV2) <= 32, "LinkAckV2 excede 32 bytes do NRF24");
static_assert(sizeof(FragmentPacket) <= 32, "FragmentPacket excede 32 bytes do NRF24");
// O escravo distingue pacotes por sizeof, então o FragmentPacket (31 bytes com
// slot_phase_ms) não pode colidir com os demais.
static_assert(sizeof(FragmentPacket) == 31, "FragmentPacket mudou de tamanho -- reavaliar colisao de sizeof abaixo");
static_assert(sizeof(FragmentPacket) != sizeof(ControlSeedPacket) &&
                  sizeof(FragmentPacket) != sizeof(ControlBlacklistPacket) &&
                  sizeof(FragmentPacket) != sizeof(LinkProbeV2) &&
                  sizeof(FragmentPacket) != sizeof(LinkAckV2) &&
                  sizeof(FragmentPacket) != sizeof(FragmentAck) &&
                  sizeof(FragmentPacket) != sizeof(ControlAck),
              "sizeof(FragmentPacket) colide com outro pacote distinguido por tamanho no escravo");
static_assert(sizeof(FragmentAck) <= 32, "FragmentAck excede 32 bytes do NRF24");
static_assert(sizeof(ControlSeedPacket) <= 32, "ControlSeedPacket excede 32 bytes do NRF24");
static_assert(sizeof(ControlBlacklistPacket) <= 32, "ControlBlacklistPacket excede 32 bytes do NRF24");
static_assert(sizeof(ControlAck) <= 32, "ControlAck excede 32 bytes do NRF24");

#endif // PROTOCOL_H
