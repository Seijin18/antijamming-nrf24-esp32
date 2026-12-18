#ifndef TELEMETRY_H
#define TELEMETRY_H

// Linha de evento canônica, interpretável por tools/logger/main.py. É emitida
// junto com as mensagens legíveis impressas por Serial.printf.
//
// Formato: @<src>;t=<millis>;e=<evento>;<chave>=<valor>;...
//
// Na placa combinada, duas tasks FreeRTOS de núcleos diferentes escrevem na
// mesma Serial. Por isso tlm_printf() serializa a linha inteira sob um mutex,
// para não entrelaçar com outra chamada concorrente.

#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static SemaphoreHandle_t g_tlm_mutex = nullptr;

static inline void tlm_lock()
{
    if (!g_tlm_mutex)
        g_tlm_mutex = xSemaphoreCreateMutex();
    if (g_tlm_mutex)
        xSemaphoreTake(g_tlm_mutex, portMAX_DELAY);
}

static inline void tlm_unlock()
{
    if (g_tlm_mutex)
        xSemaphoreGive(g_tlm_mutex);
}
#else
static inline void tlm_lock() {}
static inline void tlm_unlock() {}
#endif

// tlm_printf("mestre", "hop", "ch=%u;n=%lu", canal, hop_counter);
static inline void tlm_printf(const char *src, const char *event, const char *fmt, ...)
{
    tlm_lock();

    Serial.print('@');
    Serial.print(src);
    Serial.print(";t=");
    Serial.print(millis());
    Serial.print(";e=");
    Serial.print(event);

    if (fmt && fmt[0] != '\0')
    {
        char buf[160];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        Serial.print(';');
        Serial.print(buf);
    }

    Serial.println();

    tlm_unlock();
}

// Evento sem campos extras, ex.: tlm_event("mestre", "boot").
static inline void tlm_event(const char *src, const char *event)
{
    tlm_printf(src, event, "");
}

// Na placa combinada, duas tasks FreeRTOS de núcleos diferentes chamam
// Serial.print/println/printf diretamente para log legível (sem passar por
// tlm_printf). Sem sincronização, e como HardwareSerial não é reentrante entre
// núcleos, uma corrida pode travar uma das tasks indefinidamente (o medidor
// imprime uma linha CSV longa a cada ciclo, e uma única chamada de
// Serial.print do mestre nesse meio tempo já pode travar). guarded_print,
// guarded_println e guarded_printf tomam o mesmo lock de tlm_printf(). Todo
// Serial.*() dos node.h deve passar por aqui, nunca chamar Serial
// diretamente fora de telemetry.h.
template <typename T>
static inline void guarded_print(T val)
{
    tlm_lock();
    Serial.print(val);
    tlm_unlock();
}

template <typename T>
static inline void guarded_println(T val)
{
    tlm_lock();
    Serial.println(val);
    tlm_unlock();
}

static inline void guarded_println()
{
    tlm_lock();
    Serial.println();
    tlm_unlock();
}

template <typename... Args>
static inline void guarded_printf(const char *fmt, Args... args)
{
    tlm_lock();
    Serial.printf(fmt, args...);
    tlm_unlock();
}

#endif // ARDUINO

#endif // TELEMETRY_H
