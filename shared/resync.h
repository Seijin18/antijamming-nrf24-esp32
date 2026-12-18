#ifndef RESYNC_H
#define RESYNC_H

// Nos firmwares (ESP32/Arduino) usa os typedefs de Arduino.h; no ambiente de
// testes nativo (env:native_test, sem framework Arduino) cai para <cstdint>
// (mesmo padrão de shared/hopping.h e shared/pairing.h).
#ifdef ARDUINO
#include <Arduino.h>
#else
#include <cstdint>
#endif

// resync_pick_park_channel() usa TABLE_SIZE como tamanho padrão de tabela (mesmo
// padrão de update_channel_mask() em shared/hopping.h). A inclusão não cria ciclo,
// porque hopping.h não depende de nada deste header.
#include "hopping.h"

// As funções resync_should_park() e resync_park_expired() são comparações
// puras sobre contadores que o chamador já mantém, extraídas para native_test
// cobrir a fronteira exata (limiar-1 não decide, limiar decide) sem hardware.
// O resto da lógica (trocar de canal, contabilizar PLR/g_hops_since_rx, mandar
// telemetria) fica em escravo/src/node.h de propósito, pois tem efeito
// colateral (rádio, millis(), tlm_printf) e não ganha nada em virar função
// pura. Não é usado pelo firmware atual (salto por tempo); mantido e testado
// como lógica pura.

/**
 * O escravo deve entrar em PARKED quando o numero de timeouts de hop
 * consecutivos sem nenhuma recepção válida atinge RESYNC_MISS_HOPS (ver
 * shared/protocol.h). Usa `>=` em vez de `==` para não "desarmar" se o
 * chamador deixar o contador subir além do limiar por algum motivo.
 */
inline bool resync_should_park(uint8_t consecutive_miss_hops, uint8_t resync_miss_hops)
{
    return consecutive_miss_hops >= resync_miss_hops;
}

/**
 * O estacionamento esgotou quando o tempo decorrido desde a entrada em
 * PARKED atinge RESYNC_PARK_MAX_MS (ver shared/protocol.h). Dali em diante o
 * chamador segue o caminho de perda de enlace (reset_to_scanning()).
 */
inline bool resync_park_expired(uint32_t elapsed_ms, uint32_t park_max_ms)
{
    return elapsed_ms >= park_max_ms;
}

/**
 * Estacionar sempre em `g_last_good_channel` (último canal com recepção válida)
 * não funciona no caso "ack perdido": essa última recepção válida acontece
 * exatamente no canal ruim cujo ack se perdeu (a causa da própria defasagem),
 * então estacionar ali de novo repete a mesma falha.
 *
 * Escolhe, dentre os canais habilitados por `mask`, a posição da tabela
 * (`HOPPING_CHANNELS`) com melhor "qualidade" de recepção recente, a partir
 * dos contadores `ok`/`miss` por posição que o chamador mantém (ver
 * g_resync_channel_ok/g_resync_channel_miss em escravo/src/node.h, com
 * decaimento periódico, para o histórico velho não pesar para sempre).
 *
 * score = ok - 2×miss -- penaliza miss duas vezes mais do que premia ok, pra
 * um canal com muita recepção bruta mas degradado com frequência (o caso
 * descrito acima) perder pra um canal mais quieto mesmo com menos ok. Só
 * canais habilitados com `ok[i] > 0` são elegíveis -- sem nenhuma recepção
 * válida registrada não há evidência de que o canal funciona, e um score
 * "bom" por pura ausência de dado (0 - 2×0 = 0) não deveria competir com um
 * canal comprovado. Empate de score: menor `miss` desempata primeiro;
 * empate total (score E miss iguais): menor índice vence, de graça, porque
 * a busca é em ordem crescente de `i` e só substitui o candidato quando acha
 * algo estritamente melhor (nunca troca por um empate completo -- ver o
 * `if` abaixo). Nenhum canal elegível ⇒ `fallback_idx` (o `g_last_good_channel`
 * convertido para o índice da tabela pelo chamador).
 */
inline uint8_t resync_pick_park_channel(const uint8_t ok[], const uint8_t miss[],
                                         uint16_t mask, uint8_t fallback_idx,
                                         uint8_t table_size = TABLE_SIZE)
{
    bool have_candidate = false;
    uint8_t best_idx = fallback_idx;
    int16_t best_score = 0;
    uint8_t best_miss = 0;

    for (uint8_t i = 0; i < table_size; i++)
    {
        if (!(mask & (1u << i)))
            continue; // canal desabilitado -- nunca elegivel
        if (ok[i] == 0)
            continue; // nenhuma recepcao valida registrada -- sem evidencia

        int16_t score = (int16_t)ok[i] - 2 * (int16_t)miss[i];

        if (!have_candidate || score > best_score || (score == best_score && miss[i] < best_miss))
        {
            have_candidate = true;
            best_idx = i;
            best_score = score;
            best_miss = miss[i];
        }
    }

    return have_candidate ? best_idx : fallback_idx;
}

#endif // RESYNC_H
