#ifndef CONTROL_POLICY_H
#define CONTROL_POLICY_H

#ifdef ARDUINO
#include <Arduino.h>
#else
#include <cstdint>
#endif

// Lógica pura de "devo propor um controle agora, e qual", extraída de
// mestre/src/node.h::maybe_enqueue_control() para poder ser testada sem
// hardware nem Arduino (mesmo padrão de shared/hopping.h).
//
// Após o ack, uma troca de máscara ou de seed fica só AGENDADA
// (g_mask_apply_scheduled/g_seed_apply_scheduled, aplicada depois por
// apply_scheduled_changes() quando hop_counter >= apply_at). Por isso a
// proposta não é repetida enquanto a troca estiver agendada: enquanto uma troca
// de seed OU de máscara estiver agendada, nada novo é proposto. Um reseed
// pendente (`reseed_needed`) não se perde, porque a flag só é limpa quando a
// proposta é de fato enfileirada. A comparação de máscara usa o alvo EFETIVO
// (o valor agendado, se houver, senão o aplicado).

enum class ControlProposalKind
{
    kNone,
    kSeed,
    kBlacklist
};

struct ControlProposalDecision
{
    ControlProposalKind kind;
    uint16_t mask_value; // valido apenas quando kind == kBlacklist
};

/**
 * `effective_mask` deve ser o alvo JA agendado (g_mask_apply_value) quando
 * `mask_apply_scheduled` for true, ou a mascara ja aplicada (g_channel_mask)
 * caso contrario -- e responsabilidade do chamador (que tem essas duas
 * variaveis) montar esse valor; esta funcao permanece pura e sem estado.
 */
inline ControlProposalDecision decide_control_proposal(
    bool control_pending,
    bool fixed_channel_mode,
    bool mitigation_enabled,
    bool seed_apply_scheduled,
    bool mask_apply_scheduled,
    bool reseed_needed,
    uint16_t candidate_mask,
    uint16_t effective_mask)
{
    if (control_pending)
        return {ControlProposalKind::kNone, 0};

    // Mesma guarda de maybe_enqueue_control(): modo fixo ou mitigação
    // desligada nunca propõe nada.
    if (fixed_channel_mode)
        return {ControlProposalKind::kNone, 0};
    if (!mitigation_enabled)
        return {ControlProposalKind::kNone, 0};

    // Troca ainda agendada (ack recebido, apply_at no futuro): não propõe nada
    // até consolidar. Senão o candidato nunca bate com o alvo ainda não aplicado
    // e o apply_at foge para a frente a cada hop (inundação de controle).
    if (seed_apply_scheduled || mask_apply_scheduled)
        return {ControlProposalKind::kNone, 0};

    if (reseed_needed)
        return {ControlProposalKind::kSeed, 0};

    if (candidate_mask != effective_mask)
        return {ControlProposalKind::kBlacklist, candidate_mask};

    return {ControlProposalKind::kNone, 0};
}

// -------------------------------------------------------------
// Gatilho de reseed
// -------------------------------------------------------------
// Seed nova só quando a blacklist não basta: muitos canais degradados ao mesmo
// tempo, ou miss alto mesmo com a blacklist aplicada. Limiares escolhidos de
// forma conservadora.
static const uint8_t CHQ_RESEED_MIN_DEGRADED = 6;  // >= 6 de 16 canais degradados juntos
static const uint8_t CHQ_RESEED_MISS_PCT = 40;     // miss da janela > 40% conta como "alto"
static const uint8_t CHQ_RESEED_MISS_WINDOWS = 3;  // janelas CONSECUTIVAS altas após a blacklist

/**
 * Contador de janelas consecutivas com miss alto depois de uma blacklist
 * aplicada (o chamador guarda `prev`; uma chamada por janela). Zera sem
 * blacklist aplicada ou com janela abaixo do limiar. Satura em 255.
 */
inline uint8_t chq_update_post_blacklist_miss_windows(uint8_t prev, bool blacklist_applied, uint8_t miss_pct)
{
    if (!blacklist_applied || miss_pct <= CHQ_RESEED_MISS_PCT)
        return 0;
    return prev == 255 ? 255 : (uint8_t)(prev + 1);
}

/**
 * O reseed se justifica? Alimenta `reseed_needed` de decide_control_proposal(),
 * que continua dono das guardas (pendente/agendado/modo fixo/mitigação).
 */
inline bool should_reseed_for_channel_quality(uint8_t degraded_count, uint8_t post_blacklist_miss_windows)
{
    return degraded_count >= CHQ_RESEED_MIN_DEGRADED ||
           post_blacklist_miss_windows >= CHQ_RESEED_MISS_WINDOWS;
}

#endif // CONTROL_POLICY_H
