# Manutenção preditiva de motor: ESP32, CLP Delta AS300 e ScadaBR

Projeto da disciplina **Automação Industrial** (EST/UEA), com tema Indústria 4.0.
Autor: Diogo de Mello Silva · Orientador: Prof. Luis Delfin Rojas Puron

O motor é monitorado continuamente e classificado em quatro estados: **normal**, **atenção**, **crítico** e **falha de comunicação**. A ESP32 mede a corrente (SCT-013), aplica a lógica de classificação e publica tudo por **Modbus TCP** via Wi-Fi para o supervisório **ScadaBR**. A mesma lógica foi implementada em **Ladder** no CLP Delta AS300 e demonstrada no simulador do ISPSoft.

![Esquema de ligação](6_esquema/esquema_esp32_wifi.png)

## Estrutura

| Pasta | Conteúdo |
| --- | --- |
| `1_relatorio/` | Relatório do projeto (PDF e Word) |
| `2_apresentacao/` | Apresentação (PowerPoint) e vídeo do CLP simulado em monitoração |
| `3_esp32/esp32_modbus_tcp_scadabr/` | Firmware que lê o sensor de corrente SCT-013 |
| `3_esp32/esp32_simulado_scadabr/` | Firmware que gera os sinais (usado na demonstração) |
| `3_esp32/testes/` | Resultado dos testes da lógica dos firmwares |
| `4_clp_as300/` | Projeto ISPSoft 3.25 (AS320P), diagramas Ladder e lista de instruções |
| `5_scadabr/` | Projeto do ScadaBR 1.2 (JSON para importar) e prints da tela |
| `6_esquema/` | Esquema de ligação |

## Lógica de classificação

| Estado | Entrada | Saída do estado | Ação |
| --- | --- | --- | --- |
| 0 Normal | Valores abaixo dos limites de atenção | — | Motor liberado, verde |
| 1 Atenção | Vibração ≥ 100 mg ou corrente ≥ 650 mA por 3 s | Ambos abaixo de 90 % do limite | Amarelo |
| 2 Crítico | Vibração ≥ 200 mg ou corrente ≥ 800 mA por 2 s | RESET com a causa ausente | Motor desliga, vermelho + buzzer |
| 3 Falha com. | Heartbeat parado por 5 s | RESET com heartbeat de volta | Motor desliga, amarelo piscando |

## Mapa Modbus (igual para CLP e ESP32)

| Endereço | Sinal | Quem escreve |
| --- | --- | --- |
| HR 0 / HR 1 | Vibração (mg) / corrente RMS (mA) | ESP32 |
| HR 2 | Heartbeat (+1 por segundo) | ESP32 |
| HR 10 a 13 | Limites de atenção e crítico | ScadaBR |
| HR 20 / HR 21 | Estado (0 a 3) / contador de críticos | ESP32 |
| HR 100 | Cenário de teste | ScadaBR |
| Coil 0 / Coil 1 | LIGA motor / RESET do alarme | ScadaBR |
| Coil 10 / 21 / 22 | Falha com. / atenção / crítico | ESP32 |

## Como executar

**ESP32**
1. Arduino IDE com a placa *ESP32 Dev Module* (pacote esp32 2.0.17) e a biblioteca *modbus-esp8266* (Alexander Emelianov) 4.1.0.
2. Preencha `WIFI_SSID` e `WIFI_SENHA` no início do sketch (rede 2,4 GHz, a mesma do computador com o ScadaBR) e grave.
3. O IP da placa aparece no Monitor Serial (115200 baud).

**ScadaBR 1.2**
1. *Importar/Exportar* → cole o conteúdo de `5_scadabr/scadabr_esp32_wifi.json` → *Importar*.
2. Em *Data sources*, edite "ESP32 Modbus TCP (Wi-Fi)" com o IP da ESP32 (porta 502).
3. Abra a representação gráfica "Supervisório - Manutenção Preditiva do Motor".

**CLP simulado (ISPSoft 3.25 + COMMGR 2.11)**
1. COMMGR: driver do tipo *Simulator* (AS300) → *Simulator Start*.
2. ISPSoft: abra `4_clp_as300/ManutPreditiva_AS300/ManutPreditiva_AS300.isp`, depois *PLC → Transfer → Download*, *Online Mode* e *Run*.
3. Na tabela de monitoração *Testes*: `M100` → *Set On* (modo simulação), `M1` → *Set On* (reset), `D100` → *Change Present Value* (cenário).

## Cenários de teste

| Cenário | Comportamento |
| --- | --- |
| 0 | Normal (≈50 mg, ≈500 mA) |
| 1 | Atenção por vibração (130 mg) |
| 2 | Crítico (260 mg, 700 mA) |
| 3 | Atenção por corrente (680 mA) |
| 4 | Falha de comunicação (heartbeat congela) |
| 5 | Pico de 1 s a cada 10 s, filtrado |
| 10 | Firmware com sensor: leitura real do SCT-013 · firmware simulado: degradação gradual (atenção em ≈30 s, crítico em ≈80 s) |

O crítico e a falha ficam travados: volte ao cenário 0 e dê RESET. No firmware simulado, com o motor desligado a corrente vai a 0 e a vibração cai para o residual, como num motor parado.

## Observações

- O firmware com sensor compila e passou nos testes de lógica, mas ainda não foi testado com o SCT-013 na placa (falta o adaptador do sensor).
- Não há acelerômetro: no modo real a vibração fica em 0 e só a corrente classifica o motor.
