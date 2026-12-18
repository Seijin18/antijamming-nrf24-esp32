#ifndef PLACA_A_SHARED_STATE_H
#define PLACA_A_SHARED_STATE_H

// A máscara de canais degradados (bit i = 1 -> HOPPING_CHANNELS[i]) é passada
// da task do analisador para a do mestre por esta variável, no lugar do GPIO
// usado com as funções em placas separadas. Há um escritor e um leitor, e o
// uint16_t alinhado tem load/store atômico no Xtensa, então não usa mutex.

#include <Arduino.h>

static volatile uint16_t g_placaA_chq_mask = 0;

static void placaA_chq_set(uint16_t mask)
{
    g_placaA_chq_mask = mask;
}

static uint16_t placaA_chq_get()
{
    return g_placaA_chq_mask;
}

#endif // PLACA_A_SHARED_STATE_H
