/*
 * Placa A: mestre + analisador na mesma placa ESP32.
 *
 * Mestre roda no loop() padrão do Arduino (core 1, sensível a timing).
 * Analisador roda como task FreeRTOS pinada ao core 0.
 * A máscara de canais degradados do analisador é passada por uma variável
 * compartilhada (shared_state.h), em vez do GPIO usado quando as funções ficam
 * em placas separadas.
 *
 * Pinagem: ver o README (seção de pinagem da placa A).
 */

#include <Arduino.h>
#include "shared_state.h"
#include "../../mestre/src/node.h"
#include "../../analisador/src/node.h"

static void analisadorTask(void *pvParameters)
{
    (void)pvParameters;
    analisador_setup();
    for (;;)
    {
        analisador_loop();
        vTaskDelay(1);
    }
}

void setup()
{
    // Registrar os callbacks ANTES de mestre_setup(): o guard de pinMode do
    // pino de alerta e do blink de LED_BUILTIN (GPIO 2 == MISO do HSPI do
    // analisador) só decide corretamente se
    // mestre_set_chq_source() já foi chamado quando mestre_setup() roda.
    // A placa combinada troca a máscara de canais, e não só um booleano.
    mestre_set_chq_source(placaA_chq_get);
    analisador_set_chq_sink(placaA_chq_set);

    mestre_setup();

    xTaskCreatePinnedToCore(
        analisadorTask,
        "analisador",
        16384,
        nullptr,
        tskIDLE_PRIORITY + 1,
        nullptr,
        0 // core 0 — o loop() padrão do Arduino roda no core 1
    );
}

void loop()
{
    mestre_loop();
}
