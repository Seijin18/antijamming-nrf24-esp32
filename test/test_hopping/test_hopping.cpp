// Testes unitarios de shared/hopping.h — logica pura de selecao de canal,
// sem hardware nem framework Arduino. Rodar com: pio test -e native_test
#include <unity.h>
#include "hopping.h"
#include "channel_quality.h"

void setUp(void) {}
void tearDown(void) {}

// --- get_hop_channel ---------------------------------------------------

static void test_get_hop_channel_returns_table_entries(void)
{
    for (uint32_t counter = 0; counter < TABLE_SIZE * 3; counter++)
    {
        uint8_t ch = get_hop_channel(counter);
        TEST_ASSERT_EQUAL_UINT8(HOPPING_CHANNELS[counter % TABLE_SIZE], ch);
    }
}

static void test_get_hop_channel_cycles_through_full_table(void)
{
    // Em TABLE_SIZE contadores consecutivos, cada canal da tabela deve
    // aparecer exatamente uma vez (garante que o modulo nao pula/repete).
    bool seen[TABLE_SIZE] = {false};
    for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
    {
        uint8_t ch = get_hop_channel(counter);
        for (uint8_t i = 0; i < TABLE_SIZE; i++)
        {
            if (HOPPING_CHANNELS[i] == ch)
            {
                TEST_ASSERT_FALSE_MESSAGE(seen[i], "canal repetido dentro de um ciclo completo");
                seen[i] = true;
            }
        }
    }
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        TEST_ASSERT_TRUE_MESSAGE(seen[i], "canal da tabela nunca visitado em um ciclo completo");
}

// --- get_next_channel ----------------------------------------------------

static void test_get_next_channel_is_deterministic(void)
{
    // Mesma seed + mesmo contador -> sempre o mesmo canal (mestre e escravo
    // dependem disso para permanecerem sincronizados).
    for (uint16_t seed = 0; seed < 5; seed++)
        for (uint32_t counter = 0; counter < 20; counter++)
            TEST_ASSERT_EQUAL_UINT8(get_next_channel(seed, counter), get_next_channel(seed, counter));
}

static void test_get_next_channel_returns_table_entries(void)
{
    for (uint16_t seed = 0; seed < 10; seed++)
        for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
        {
            uint8_t ch = get_next_channel(seed, counter);
            bool found = false;
            for (uint8_t i = 0; i < TABLE_SIZE; i++)
                if (HOPPING_CHANNELS[i] == ch)
                    found = true;
            TEST_ASSERT_TRUE_MESSAGE(found, "get_next_channel retornou canal fora de HOPPING_CHANNELS");
        }
}

static void test_get_next_channel_cycles_through_full_table_per_seed(void)
{
    // Para uma seed fixa, TABLE_SIZE contadores consecutivos devem cobrir
    // a tabela inteira sem repeticao (mesma garantia de get_hop_channel,
    // agora com o deslocamento da seed).
    for (uint16_t seed = 0; seed < 5; seed++)
    {
        bool seen[TABLE_SIZE] = {false};
        for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
        {
            uint8_t ch = get_next_channel(seed, counter);
            for (uint8_t i = 0; i < TABLE_SIZE; i++)
            {
                if (HOPPING_CHANNELS[i] == ch)
                {
                    TEST_ASSERT_FALSE_MESSAGE(seen[i], "canal repetido dentro de um ciclo completo (com seed)");
                    seen[i] = true;
                }
            }
        }
        for (uint8_t i = 0; i < TABLE_SIZE; i++)
            TEST_ASSERT_TRUE_MESSAGE(seen[i], "canal nunca visitado em um ciclo completo (com seed)");
    }
}

static void test_get_next_channel_different_seeds_offset_sequence(void)
{
    // Seeds diferentes devem produzir sequencias defasadas (nao identicas)
    // para o mesmo conjunto de contadores — é o que da a cada sessao um
    // padrao de salto distinto.
    bool any_difference = false;
    for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
    {
        if (get_next_channel(0, counter) != get_next_channel(1, counter))
        {
            any_difference = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(any_difference, "seeds distintas produziram exatamente a mesma sequencia de canais");
}

// --- get_next_active_channel --

// Com a máscara cheia (0xFFFF), a ordem dos canais é uma permutação derivada
// da seed, e não a ordem da tabela. Os testes abaixo verificam as propriedades
// que importam: determinismo, cobertura exata de um ciclo, máscara respeitada,
// seeds diferentes gerando ordens diferentes (e não só rotações) e seed 0/1
// não degenerando na ordem da tabela.

static void test_get_next_active_channel_is_deterministic(void)
{
    // Mesma seed + mesmo contador + mesma mascara -> sempre o mesmo canal
    // (mestre e escravo dependem disso pra calcular a mesma sequencia).
    uint16_t masks[] = {0xFFFF, 0x00FF, (uint16_t)((1u << 1) | (1u << 4) | (1u << 9))};
    for (uint8_t m = 0; m < 3; m++)
        for (uint16_t seed = 0; seed < 5; seed++)
            for (uint32_t counter = 0; counter < 20; counter++)
                TEST_ASSERT_EQUAL_UINT8(get_next_active_channel(seed, counter, masks[m]),
                                         get_next_active_channel(seed, counter, masks[m]));
}

// Verifica que, para uma dada (seed, mascara), cada canal ativo aparece
// exatamente uma vez a cada `active_count` hops consecutivos -- a mesma
// garantia de que a ressincronizacao depende pro orcamento de estacionamento
// (RESYNC_PARK_MAX_MS), agora expressa em cima do conjunto ativo (nao mais
// da tabela inteira/ordem original).
static void assert_each_active_channel_once_per_cycle(uint16_t seed, uint16_t mask)
{
    uint8_t active_indices[TABLE_SIZE];
    uint8_t active_count = 0;
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        if (mask & (1u << i))
            active_indices[active_count++] = i;

    bool seen[TABLE_SIZE] = {false};
    for (uint32_t counter = 0; counter < active_count; counter++)
    {
        uint8_t ch = get_next_active_channel(seed, counter, mask);
        bool matched = false;
        for (uint8_t i = 0; i < active_count; i++)
        {
            if (HOPPING_CHANNELS[active_indices[i]] == ch)
            {
                TEST_ASSERT_FALSE_MESSAGE(seen[i], "canal ativo repetido dentro de um ciclo");
                seen[i] = true;
                matched = true;
            }
        }
        TEST_ASSERT_TRUE_MESSAGE(matched, "get_next_active_channel retornou canal fora do conjunto ativo");
    }
    for (uint8_t i = 0; i < active_count; i++)
        TEST_ASSERT_TRUE_MESSAGE(seen[i], "canal ativo nunca visitado em um ciclo completo");
}

static void test_get_next_active_channel_each_active_channel_once_per_cycle(void)
{
    // Mascara cheia (16 ativos).
    for (uint16_t seed = 0; seed < 10; seed++)
        assert_each_active_channel_once_per_cycle(seed, 0xFFFF);

    // 3 canais ativos (indices 1, 4, 9) -- caso de poucos canais ativos
    // (ex. depois de blacklist).
    uint16_t mask3 = (uint16_t)((1u << 1) | (1u << 4) | (1u << 9));
    for (uint16_t seed = 0; seed < 10; seed++)
        assert_each_active_channel_once_per_cycle(seed, mask3);

    // 2 canais ativos (indices 0, 15).
    uint16_t mask2 = (uint16_t)((1u << 0) | (1u << 15));
    for (uint16_t seed = 0; seed < 10; seed++)
        assert_each_active_channel_once_per_cycle(seed, mask2);
}

// Confirma que a permutação não é só um deslocamento de fase disfarcado.
// Compara a ordem cíclica de cada seed com a da seed 0 e exige que a maioria
// produza uma ordem que não é uma rotação da outra, pois uma simples rotação
// teria o mesmo defeito da ordem fixa.
static bool sequence_is_rotation(const uint8_t a[], const uint8_t b[], uint8_t n)
{
    for (uint8_t shift = 0; shift < n; shift++)
    {
        bool match = true;
        for (uint8_t i = 0; i < n; i++)
        {
            if (a[i] != b[(i + shift) % n])
            {
                match = false;
                break;
            }
        }
        if (match)
            return true;
    }
    return false;
}

static void build_full_mask_cycle(uint16_t seed, uint8_t out[])
{
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        out[i] = get_next_active_channel(seed, i, 0xFFFF);
}

static void test_get_next_active_channel_different_seeds_are_not_rotations_for_most_seeds(void)
{
    uint8_t base[TABLE_SIZE];
    build_full_mask_cycle(0, base);

    uint16_t not_rotation_count = 0;
    const uint16_t NUM_SEEDS = 101; // seeds 0..100
    for (uint16_t seed = 1; seed < NUM_SEEDS; seed++)
    {
        uint8_t cycle[TABLE_SIZE];
        build_full_mask_cycle(seed, cycle);
        if (!sequence_is_rotation(base, cycle, TABLE_SIZE))
            not_rotation_count++;
    }

    // Exige que a grande maioria das seeds 1..100 produza uma ordem que
    // nao e apenas uma rotacao ciclica da ordem da seed 0.
    TEST_ASSERT_TRUE_MESSAGE(not_rotation_count >= 90,
                              "maioria das seeds deveria produzir uma ordem que nao e rotacao da seed 0");
}

static void test_get_next_active_channel_seed_zero_is_not_table_order(void)
{
    // Com seed 0, a ordem não pode ser a da tabela (HOPPING_CHANNELS na ordem
    // original): a permutação precisa quebrar isso.
    bool any_difference = false;
    for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
    {
        if (get_next_active_channel(0, counter, 0xFFFF) != HOPPING_CHANNELS[counter])
        {
            any_difference = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(any_difference, "seed 0 nao deveria degenerar na ordem da tabela");
}

static void test_get_next_active_channel_seed_one_is_not_table_order(void)
{
    // Seed 1 nao pode ser so um deslocamento de fase da tabela (quase-
    // identidade) -- é exatamente o que hop_prng_seed_state() evita ao
    // misturar a seed com uma constante antes de semear o xorshift32.
    bool any_difference = false;
    for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
    {
        if (get_next_active_channel(1, counter, 0xFFFF) != HOPPING_CHANNELS[(1 + counter) % TABLE_SIZE])
        {
            any_difference = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(any_difference, "seed 1 nao deveria produzir apenas um deslocamento de fase da tabela");
}

static void test_get_next_active_channel_only_returns_enabled_channels(void)
{
    // Mascara habilita so os indices pares (0,2,4,...,14).
    uint16_t mask = 0;
    for (uint8_t i = 0; i < TABLE_SIZE; i += 2)
        mask |= (1u << i);

    for (uint32_t counter = 0; counter < TABLE_SIZE * 3; counter++)
    {
        uint8_t ch = get_next_active_channel(7, counter, mask);
        bool enabled = false;
        for (uint8_t i = 0; i < TABLE_SIZE; i += 2)
            if (HOPPING_CHANNELS[i] == ch)
                enabled = true;
        TEST_ASSERT_TRUE_MESSAGE(enabled, "get_next_active_channel retornou canal fora da mascara");
    }
}

static void test_get_next_active_channel_single_channel_mask(void)
{
    // Mascara com um unico canal habilitado deve sempre retornar esse canal.
    uint8_t only_index = 5;
    uint16_t mask = (uint16_t)(1u << only_index);

    for (uint32_t counter = 0; counter < 30; counter++)
        TEST_ASSERT_EQUAL_UINT8(HOPPING_CHANNELS[only_index], get_next_active_channel(3, counter, mask));
}

static void test_get_next_active_channel_zero_mask_falls_back_to_full_table(void)
{
    // Guarda: mascara vazia nao deve travar (divisao por zero) -- degrada
    // para a tabela cheia.
    for (uint32_t counter = 0; counter < TABLE_SIZE; counter++)
    {
        uint8_t ch = get_next_active_channel(1, counter, 0);
        bool found = false;
        for (uint8_t i = 0; i < TABLE_SIZE; i++)
            if (HOPPING_CHANNELS[i] == ch)
                found = true;
        TEST_ASSERT_TRUE_MESSAGE(found, "mascara zero nao degradou para a tabela cheia");
    }
}

// --- update_channel_mask --------------------------------

static const uint8_t FAIL_THRESHOLD = 5;
static const uint32_t COOLDOWN = 200;

static void reset_state(uint8_t fail_count[], uint32_t blacklisted_since[])
{
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        fail_count[i] = 0;
        blacklisted_since[i] = 0;
    }
}

static void test_update_channel_mask_basic_exclusion(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[3] = FAIL_THRESHOLD;

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN);

    TEST_ASSERT_FALSE_MESSAGE(result & (1u << 3), "canal com falha no limiar deveria ser excluido");
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[3]);
}

static void test_update_channel_mask_no_reinclusion_before_cooldown(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[3] = FAIL_THRESHOLD;

    uint16_t excluded = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN);
    // Ainda dentro do cooldown: fail_count[3] permanece >= limiar, então a
    // chamada também não deve empurrar blacklisted_since para frente.
    uint16_t result = update_channel_mask(excluded, fail_count, blacklisted_since, 1000 + COOLDOWN - 1, FAIL_THRESHOLD, COOLDOWN);

    TEST_ASSERT_FALSE_MESSAGE(result & (1u << 3), "canal nao deveria ser reincluido antes do cooldown vencer");
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[3]);
}

static void test_update_channel_mask_reinclusion_after_cooldown(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[3] = FAIL_THRESHOLD;

    uint16_t excluded = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_FALSE(excluded & (1u << 3));

    uint16_t result = update_channel_mask(excluded, fail_count, blacklisted_since, 1000 + COOLDOWN, FAIL_THRESHOLD, COOLDOWN);

    TEST_ASSERT_TRUE_MESSAGE(result & (1u << 3), "canal deveria ser reincluido apos o cooldown vencer");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, fail_count[3], "fail_count deveria ser zerado na reinclusao");
}

static void test_update_channel_mask_transition_writes_timestamp_once(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[3] = FAIL_THRESHOLD;

    uint16_t mask = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[3]);

    // Canal já excluído, ainda com falha no limiar: chamadas repetidas não
    // podem reescrever blacklisted_since, senão o cooldown nunca vence.
    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1050, FAIL_THRESHOLD, COOLDOWN);
    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1100, FAIL_THRESHOLD, COOLDOWN);

    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1000, blacklisted_since[3], "timestamp nao deveria ser reescrito enquanto ja excluido");
}

static void test_update_channel_mask_guard_never_empties_mask(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        fail_count[i] = FAIL_THRESHOLD; // todos os canais habilitados falhando ao mesmo tempo

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN);

    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0xFFFF, result, "guarda deveria manter a mascara anterior em vez de esvaziar tudo");
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, blacklisted_since[i], "guarda nao deveria gravar timestamp de exclusao que nao ocorreu");
}

static void test_update_channel_mask_flapping_cycle(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[3] = FAIL_THRESHOLD;

    // 1) exclui
    uint16_t mask = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 0, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_FALSE(mask & (1u << 3));

    // 2) cooldown cumprido -> reinclui, fail_count zerado
    mask = update_channel_mask(mask, fail_count, blacklisted_since, COOLDOWN, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_TRUE(mask & (1u << 3));
    TEST_ASSERT_EQUAL_UINT8(0, fail_count[3]);

    // 3) nova sequencia de falhas -> exclui de novo, com timestamp novo
    fail_count[3] = FAIL_THRESHOLD;
    mask = update_channel_mask(mask, fail_count, blacklisted_since, COOLDOWN + 10, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_FALSE_MESSAGE(mask & (1u << 3), "canal deveria ser excluido de novo apos nova sequencia de falhas");
    TEST_ASSERT_EQUAL_UINT32(COOLDOWN + 10, blacklisted_since[3]);

    // 4) antes do segundo cooldown vencer, continua excluido
    mask = update_channel_mask(mask, fail_count, blacklisted_since, COOLDOWN + 10 + COOLDOWN - 1, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_FALSE(mask & (1u << 3));

    // 5) Segundo cooldown vencido: reinclui de novo, sem estado inconsistente.
    mask = update_channel_mask(mask, fail_count, blacklisted_since, COOLDOWN + 10 + COOLDOWN, FAIL_THRESHOLD, COOLDOWN);
    TEST_ASSERT_TRUE_MESSAGE(mask & (1u << 3), "canal deveria ser reincluido de novo apos o segundo cooldown");
}

// update_channel_mask() aceita um `count` explícito para ser usado sobre
// PAIRING_CANDIDATES (8 entradas), e não só sobre HOPPING_CHANNELS (16). Estes
// dois testes confirmam que um `count` menor que TABLE_SIZE funciona igual (exclusão/reinclusão) e que
// bits fora de `count` nunca são tocados (não fazem parte do universo
// considerado pela função com esse `count`).

static void test_update_channel_mask_smaller_count_basic_exclusion(void)
{
    const uint8_t CANDIDATE_COUNT = 8;
    uint8_t fail_count[CANDIDATE_COUNT];
    uint32_t blacklisted_since[CANDIDATE_COUNT];
    for (uint8_t i = 0; i < CANDIDATE_COUNT; i++)
    {
        fail_count[i] = 0;
        blacklisted_since[i] = 0;
    }
    fail_count[5] = FAIL_THRESHOLD;

    uint16_t mask = update_channel_mask(0xFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN, CANDIDATE_COUNT);

    TEST_ASSERT_FALSE_MESSAGE(mask & (1u << 5), "candidato com falha no limiar deveria ser excluido mesmo com count < TABLE_SIZE");
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0xDF, mask, "bits fora de count nao deveriam ser afetados");
}

static void test_update_channel_mask_smaller_count_guard_and_reinclusion(void)
{
    const uint8_t CANDIDATE_COUNT = 8;
    uint8_t fail_count[CANDIDATE_COUNT];
    uint32_t blacklisted_since[CANDIDATE_COUNT];
    for (uint8_t i = 0; i < CANDIDATE_COUNT; i++)
    {
        fail_count[i] = FAIL_THRESHOLD; // todos os 8 candidatos falhando ao mesmo tempo
        blacklisted_since[i] = 0;
    }

    uint16_t mask = update_channel_mask(0xFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN, CANDIDATE_COUNT);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0xFF, mask, "guarda deveria manter todos os 8 candidatos em vez de esvaziar tudo");

    // Exclui só o candidato 2 e confirma a reinclusão após o cooldown com count=8.
    for (uint8_t i = 0; i < CANDIDATE_COUNT; i++)
        fail_count[i] = 0;
    fail_count[2] = FAIL_THRESHOLD;
    mask = update_channel_mask(0xFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN, CANDIDATE_COUNT);
    TEST_ASSERT_FALSE(mask & (1u << 2));

    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1000 + COOLDOWN, FAIL_THRESHOLD, COOLDOWN, CANDIDATE_COUNT);
    TEST_ASSERT_TRUE_MESSAGE(mask & (1u << 2), "candidato deveria ser reincluido apos o cooldown, com count < TABLE_SIZE");
}

// --- Fusao enlace + sensor -------------
// update_channel_mask() com `sensor_degraded_mask` e `min_active`; os
// valores padrão (0 e 1) equivalem à lógica sem sensor.

static void test_fusion_default_params_match_legacy_behavior(void)
{
    uint8_t fa[TABLE_SIZE], fb[TABLE_SIZE];
    uint32_t sa[TABLE_SIZE], sb[TABLE_SIZE];
    reset_state(fa, sa);
    reset_state(fb, sb);
    fa[3] = fb[3] = FAIL_THRESHOLD;
    fa[9] = fb[9] = FAIL_THRESHOLD + 2;

    uint16_t legacy = update_channel_mask(0xFFFF, fa, sa, 1000, FAIL_THRESHOLD, COOLDOWN);
    uint16_t explicit_defaults = update_channel_mask(0xFFFF, fb, sb, 1000, FAIL_THRESHOLD, COOLDOWN, TABLE_SIZE, 0, 1);
    TEST_ASSERT_EQUAL_UINT16(legacy, explicit_defaults);
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(fa[i], fb[i]);
        TEST_ASSERT_EQUAL_UINT32(sa[i], sb[i]);
    }
}

static void test_fusion_sensor_excludes_channel_with_low_fail_count(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[5] = 0; // enlace nao viu falha nenhuma

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, /*sensor=*/(1u << 5), HOP_MIN_ACTIVE_CHANNELS);

    TEST_ASSERT_EQUAL_UINT16(0xFFFF & ~(1u << 5), result);
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[5]);
}

static void test_fusion_link_and_sensor_union(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[2] = FAIL_THRESHOLD; // Só a evidência de enlace.
    // Canal 11: só o sensor.

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 500, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, (1u << 11), HOP_MIN_ACTIVE_CHANNELS);

    TEST_ASSERT_EQUAL_UINT16(0xFFFF & ~((1u << 2) | (1u << 11)), result);
}

static void test_fusion_min_active_guard_keeps_four_best(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    // Sensor marca tudo; o enlace tem historico diferente por canal.
    for (uint8_t i = 0; i < TABLE_SIZE; i++)
        fail_count[i] = (uint8_t)(1 + i); // canal 0 = melhor historico
    fail_count[10] = 0;                   // canal 10 = melhor de todos

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, 0xFFFF, HOP_MIN_ACTIVE_CHANNELS);

    TEST_ASSERT_EQUAL_UINT8(HOP_MIN_ACTIVE_CHANNELS, mask_popcount16(result));
    // 4 menores fail_count: canal 10 (0), 0 (1), 1 (2), 2 (3)
    TEST_ASSERT_EQUAL_UINT16((1u << 10) | (1u << 0) | (1u << 1) | (1u << 2), result);
    // So os efetivamente excluidos gravam timestamp
    TEST_ASSERT_EQUAL_UINT32(0, blacklisted_since[10]);
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[3]);
}

static void test_fusion_min_active_prefers_sensor_clean_channels(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    // Enlace falhando em 13 canais (0..12); sensor marca os outros 3 (13..15) e
    // mais nada. Todos candidatos a exclusao -> restam so as escolhas da guarda.
    for (uint8_t i = 0; i < 13; i++)
        fail_count[i] = (uint8_t)(FAIL_THRESHOLD + i); // pior historico cresce com i
    uint16_t sensor = (1u << 13) | (1u << 14) | (1u << 15);
    fail_count[13] = fail_count[14] = fail_count[15] = 0;

    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, sensor, HOP_MIN_ACTIVE_CHANNELS);

    // Sem sensor primeiro: os 4 de menor fail_count entre 0..12 = 0,1,2,3
    TEST_ASSERT_EQUAL_UINT16((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3), result);
}

static void test_fusion_min_active_default_keeps_legacy_whole_mask_guard(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);

    // Sensor marca tudo, piso default (1): guarda antiga mantem a mascara inteira
    uint16_t result = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, 0xFFFF);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, result);
}

static void test_fusion_min_active_does_not_reinclude_channels_outside_input_mask(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    // Entrada ja com 3 canais (abaixo do piso): a guarda nao inventa canais.
    uint16_t in = (1u << 0) | (1u << 1) | (1u << 2);
    for (uint8_t i = 3; i < TABLE_SIZE; i++)
        blacklisted_since[i] = 1000; // ainda no cooldown

    uint16_t result = update_channel_mask(in, fail_count, blacklisted_since, 1001, FAIL_THRESHOLD, COOLDOWN,
                                          TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_EQUAL_UINT16(in, result);
}

static void test_fusion_sensor_held_channel_not_reincluded_by_cooldown(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);

    uint16_t sensor = (1u << 5);
    uint16_t mask = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                        TABLE_SIZE, sensor, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_FALSE(mask & (1u << 5));

    // Muito alem do cooldown, sensor ainda segura: continua fora.
    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1000 + 5 * COOLDOWN, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, sensor, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_FALSE_MESSAGE(mask & (1u << 5), "sensor segura o canal: cooldown nao reinclui");
}

static void test_fusion_cooldown_starts_when_sensor_releases(void)
{
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);

    uint16_t sensor = (1u << 5);
    uint16_t mask = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                        TABLE_SIZE, sensor, HOP_MIN_ACTIVE_CHANNELS);
    uint32_t t_release = 1000 + 5 * COOLDOWN;
    mask = update_channel_mask(mask, fail_count, blacklisted_since, t_release, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, sensor, HOP_MIN_ACTIVE_CHANNELS); // ainda seguro neste hop

    // Sensor solta: o relogio parte da ultima chamada com o canal segurado.
    mask = update_channel_mask(mask, fail_count, blacklisted_since, t_release + 1, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_FALSE_MESSAGE(mask & (1u << 5), "recem-solto: ainda dentro do cooldown");

    mask = update_channel_mask(mask, fail_count, blacklisted_since, t_release + COOLDOWN - 1, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_FALSE(mask & (1u << 5));

    mask = update_channel_mask(mask, fail_count, blacklisted_since, t_release + COOLDOWN, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_TRUE_MESSAGE(mask & (1u << 5), "cooldown vencido depois do sensor soltar: reinclui");
    TEST_ASSERT_EQUAL_UINT8(0, fail_count[5]);
}

static void test_fusion_link_exclusion_timestamp_still_not_pushed_forward(void)
{
    // Falha do enlace (sem sensor) continua com a regra antiga: timestamp so na transicao.
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    fail_count[4] = FAIL_THRESHOLD;

    uint16_t mask = update_channel_mask(0xFFFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                        TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1100, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_EQUAL_UINT32(1000, blacklisted_since[4]);
    mask = update_channel_mask(mask, fail_count, blacklisted_since, 1000 + COOLDOWN, FAIL_THRESHOLD, COOLDOWN,
                               TABLE_SIZE, 0, HOP_MIN_ACTIVE_CHANNELS);
    TEST_ASSERT_TRUE(mask & (1u << 4));
}

static void test_fusion_sensor_bit_beyond_count_is_ignored(void)
{
    // Com count=8 (candidatos de pareamento), bits >= 8 do sensor nao afetam nada.
    uint8_t fail_count[TABLE_SIZE];
    uint32_t blacklisted_since[TABLE_SIZE];
    reset_state(fail_count, blacklisted_since);
    uint16_t result = update_channel_mask(0xFF, fail_count, blacklisted_since, 1000, FAIL_THRESHOLD, COOLDOWN,
                                          8, 0xFF00);
    TEST_ASSERT_EQUAL_UINT16(0xFF, result);
}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_get_hop_channel_returns_table_entries);
    RUN_TEST(test_get_hop_channel_cycles_through_full_table);
    RUN_TEST(test_get_next_channel_is_deterministic);
    RUN_TEST(test_get_next_channel_returns_table_entries);
    RUN_TEST(test_get_next_channel_cycles_through_full_table_per_seed);
    RUN_TEST(test_get_next_channel_different_seeds_offset_sequence);
    RUN_TEST(test_get_next_active_channel_is_deterministic);
    RUN_TEST(test_get_next_active_channel_each_active_channel_once_per_cycle);
    RUN_TEST(test_get_next_active_channel_different_seeds_are_not_rotations_for_most_seeds);
    RUN_TEST(test_get_next_active_channel_seed_zero_is_not_table_order);
    RUN_TEST(test_get_next_active_channel_seed_one_is_not_table_order);
    RUN_TEST(test_get_next_active_channel_only_returns_enabled_channels);
    RUN_TEST(test_get_next_active_channel_single_channel_mask);
    RUN_TEST(test_get_next_active_channel_zero_mask_falls_back_to_full_table);
    RUN_TEST(test_update_channel_mask_basic_exclusion);
    RUN_TEST(test_update_channel_mask_no_reinclusion_before_cooldown);
    RUN_TEST(test_update_channel_mask_reinclusion_after_cooldown);
    RUN_TEST(test_update_channel_mask_transition_writes_timestamp_once);
    RUN_TEST(test_update_channel_mask_guard_never_empties_mask);
    RUN_TEST(test_update_channel_mask_flapping_cycle);
    RUN_TEST(test_update_channel_mask_smaller_count_basic_exclusion);
    RUN_TEST(test_update_channel_mask_smaller_count_guard_and_reinclusion);
    RUN_TEST(test_fusion_default_params_match_legacy_behavior);
    RUN_TEST(test_fusion_sensor_excludes_channel_with_low_fail_count);
    RUN_TEST(test_fusion_link_and_sensor_union);
    RUN_TEST(test_fusion_min_active_guard_keeps_four_best);
    RUN_TEST(test_fusion_min_active_prefers_sensor_clean_channels);
    RUN_TEST(test_fusion_min_active_default_keeps_legacy_whole_mask_guard);
    RUN_TEST(test_fusion_min_active_does_not_reinclude_channels_outside_input_mask);
    RUN_TEST(test_fusion_sensor_held_channel_not_reincluded_by_cooldown);
    RUN_TEST(test_fusion_cooldown_starts_when_sensor_releases);
    RUN_TEST(test_fusion_link_exclusion_timestamp_still_not_pushed_forward);
    RUN_TEST(test_fusion_sensor_bit_beyond_count_is_ignored);
    return UNITY_END();
}
