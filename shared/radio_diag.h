#ifndef RADIO_DIAG_H
#define RADIO_DIAG_H

// Dump dos registradores do NRF24 para diagnosticar FIFO de RX com dados de um
// canal ou estado anterior e rádio do escravo preso sem receber. Só leitura,
// sem alterar o comportamento do rádio.
//
// RF24::read_register() (RF24 1.6.2) é protected, e nenhum getter público da
// biblioteca cobre os registradores que interessam aqui (CONFIG, EN_AA,
// EN_RXADDR, FIFO_STATUS, FEATURE, DYNPD, RX_ADDR_P1). Os públicos
// (getChannel(), getPALevel(), getARC(), getStatusFlags()) decodificam só um
// subconjunto menor.
//
// Alternativas descartadas:
//   - reinterpret_cast ou ponteiro de membro sobre o RF24 existente: exige
//     contornar a checagem de acesso do compilador e depende do layout interno
//     da classe, o que quebraria silenciosamente numa atualização da
//     biblioteca.
//   - reescrever a leitura de registrador via SPI direto: duplica o
//     enquadramento de protocolo (toggle de CSN, beginTransaction e
//     endTransaction) que a biblioteca já implementa, com risco de divergir
//     dele.
// Escolhida: subclasse fina (RF24Diag) que só acrescenta métodos públicos que
// chamam a implementação protegida da classe-mãe. Ela não reimplementa nada,
// não guarda estado próprio e tem o mesmo comportamento de RF24 em tudo o
// mais (nenhum método virtual é sobrescrito). Por isso é seguro trocar o tipo
// declarado de mestre_radio/escravo_radio de RF24 para RF24Diag: muda o tipo,
// não o comportamento.

#ifdef ARDUINO
#include <Arduino.h>
#include <RF24.h>
#include <nRF24L01.h>
#include "telemetry.h"

class RF24Diag : public RF24
{
public:
    RF24Diag(rf24_gpio_pin_t _cepin, rf24_gpio_pin_t _cspin) : RF24(_cepin, _cspin) {}

    // Expõe o read_register() protegido da classe-mãe, única razão de
    // existir esta subclasse.
    uint8_t diag_read_register(uint8_t reg) { return read_register(reg); }
    void diag_read_register(uint8_t reg, uint8_t *buf, uint8_t len) { read_register(reg, buf, len); }
};

// tlm_radio_regs: emite "@<src>;t=..;e=regs;why=<reason>;config=..;
// en_aa=..;en_rxaddr=..;rf_ch=..;rf_setup=..;status=..;fifo=..;
// feature=..;dynpd=..;rx_p1=.." (valores em hex) via tlm_printf(). Não escreve
// na Serial diretamente: tlm_printf() serializa a linha inteira sob o mesmo
// mutex usado pelos outros eventos, necessário na placa combinada, onde
// duas tasks de núcleos diferentes escrevem na mesma UART.
//
// `reason` documenta o motivo da leitura (boot | loss_pre | loss |
// pair_timeout_pre | pair_timeout | cmd, ver os chamadores em mestre/src/node.h e escravo/src/node.h).
// Isso permite comparar os registradores do boot com os de uma entrada em
// pareamento por perda, em que um rádio preso em um estado que não recebe
// mostraria diferença.
static inline void tlm_radio_regs(const char *src, RF24Diag &radio, const char *reason)
{
    uint8_t config = radio.diag_read_register(nRF24L01::CONFIG);
    uint8_t en_aa = radio.diag_read_register(nRF24L01::EN_AA);
    uint8_t en_rxaddr = radio.diag_read_register(nRF24L01::EN_RXADDR);
    uint8_t rf_ch = radio.diag_read_register(nRF24L01::RF_CH);
    uint8_t rf_setup = radio.diag_read_register(nRF24L01::RF_SETUP);
    uint8_t status = radio.diag_read_register(nRF24L01::STATUS);
    uint8_t fifo = radio.diag_read_register(nRF24L01::FIFO_STATUS);
    uint8_t feature = radio.diag_read_register(nRF24L01::FEATURE);
    uint8_t dynpd = radio.diag_read_register(nRF24L01::DYNPD);

    // RX_ADDR_P1 tem 5 bytes (endereco de pipe, nao um unico registrador
    // escalar) -- concatenado em hex sem separador (ex. "5356303031" para
    // o endereco "SLV01").
    uint8_t rx_p1[5] = {0};
    radio.diag_read_register(nRF24L01::RX_ADDR_P1, rx_p1, sizeof(rx_p1));

    tlm_printf(src, "regs",
               "why=%s;config=%02X;en_aa=%02X;en_rxaddr=%02X;rf_ch=%02X;rf_setup=%02X;"
               "status=%02X;fifo=%02X;feature=%02X;dynpd=%02X;rx_p1=%02X%02X%02X%02X%02X",
               reason, config, en_aa, en_rxaddr, rf_ch, rf_setup, status, fifo, feature, dynpd,
               rx_p1[0], rx_p1[1], rx_p1[2], rx_p1[3], rx_p1[4]);
}

#endif // ARDUINO

#endif // RADIO_DIAG_H
