# Sistema de comunicação antijamming com NRF24L01+ e ESP32

Código do sistema desenvolvido no Trabalho de Conclusão de Curso sobre comunicação em 2,4 GHz resistente a interferência intencional (*jamming*). O sistema usa módulos NRF24L01+ e placas ESP32 para fazer salto em frequência (FHSS), com lista de canais bloqueados (*blacklist*) e troca de *seed* para desviar dos canais comprometidos.

## Estrutura de pastas

| Pasta | Conteúdo |
|-------|----------|
| `mestre/` | Nó transmissor. Envia os dados, comanda o salto de canais e as mudanças de canais usados. |
| `escravo/` | Nó receptor. Acompanha os saltos do mestre e mede a perda de pacotes. |
| `analisador/` | Medidor de ocupação de canais. Varre o espectro de 2,4 GHz e sinaliza ao mestre quando detecta ataque. |
| `shared/` | Código compartilhado entre os nós: protocolo, sequência de saltos, pareamento, sincronismo, qualidade de canal e telemetria. |
| `placa_a/` | Mestre e medidor na mesma placa ESP32, com dois módulos NRF24L01+, cada função em um núcleo. |
| `test/` | Testes unitários da lógica pura de `shared/`, executados no computador (sem hardware). |
| `tools/logger/` | Registrador de telemetria em Python. Lê as portas seriais das placas e grava os eventos em arquivos de sessão (`logs/`, criada ao executar o registrador). Requer `pyserial`. |

## Como compilar

Requer [PlatformIO](https://platformio.org/) (extensão do VS Code ou linha de comando). A biblioteca `RF24` é baixada automaticamente na primeira compilação.

```
pio run -e mestre
pio run -e escravo
pio run -e analisador
pio run -e placa_a
```

Para gravar em uma placa, acrescentar `-t upload`. Para os testes unitários:

```
pio test -e native_test
```

## Pinagem

Cada módulo NRF24L01+ usa um barramento SPI do ESP32. Os valores abaixo são os definidos no código.

### Um módulo por placa (VSPI)

Usado por `mestre/`, `escravo/` e `analisador/` quando cada nó roda em uma placa própria.

| Sinal | GPIO |
|-------|------|
| CE    | 22   |
| CSN   | 21   |
| SCK   | 18   |
| MISO  | 19   |
| MOSI  | 23   |

### Alerta do analisador para o mestre

Um fio de sinal e um GND comum ligam a placa do analisador à do mestre. O nível alto é mantido enquanto o ataque persiste.

| Sinal       | Analisador (saída) | Mestre (entrada) |
|-------------|--------------------|------------------|
| ALERT       | GPIO 4             | GPIO 4           |
| GND (comum) | GND                | GND              |

### Uma placa com dois módulos: mestre e medidor (`placa_a`)

O mestre usa o VSPI e o analisador, o HSPI. Nesse arranjo o fio de alerta não é necessário: a informação passa por uma variável compartilhada entre as duas tarefas.

| Sinal | Mestre (VSPI) | Analisador (HSPI) |
|-------|---------------|-------------------|
| CE    | 22            | 16                |
| CSN   | 21            | 15                |
| SCK   | 18            | 4                 |
| MISO  | 19            | 2                 |
| MOSI  | 23            | 17                |

Os módulos NRF24L01+ são sensíveis a ruído na linha de 3,3 V. Recomenda-se usar adaptadores de tensão para o módulo ou uma fonte de 3,3 V regulada.
