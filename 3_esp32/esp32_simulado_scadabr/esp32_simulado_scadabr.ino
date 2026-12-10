/* ======================================================================
   MANUTENCAO PREDITIVA DE MOTOR (INDUSTRIA 4.0) - ESP32 SIMULADA
   ESP32 (SEM SENSOR LIGADO)  --Wi-Fi / Modbus TCP-->  ScadaBR 1.2

   Disciplina: Automacao Industrial - EST/UEA
   Autor: Diogo de Mello Silva | Orientador: Prof. Luis Delfin Rojas Puron

   PARA QUE SERVE
     Versao para a demonstracao sem o sensor ligado: a ESP32 GERA a vibracao
     e a corrente (com ruido, como um sinal real), CLASSIFICA o estado do
     motor e publica tudo como SERVIDOR Modbus TCP (porta 502) para o ScadaBR.
     A logica de classificacao e identica a do firmware com o SCT-013
     (esp32_modbus_tcp_scadabr.ino) e a do Ladder do CLP Delta AS300.

   MAPA MODBUS (igual ao do CLP -> no ScadaBR so muda o IP)
     Holding registers                     Coils
       0  vibracao (mg)                      0  LIGA (ScadaBR escreve)
       1  corrente RMS (mA)                  1  RESET (ScadaBR escreve, autolimpa)
       2  heartbeat (+1/s)                  10  FALHA COM. (trava)
      10  lim. vib. atencao  (padrao 100)   21  ATENCAO
      11  lim. vib. critico  (padrao 200)   22  CRITICO (trava)
      12  lim. corr. atencao (padrao 650)
      13  lim. corr. critico (padrao 800)
      20  estado 0 normal/1 atencao/2 critico/3 falha
      21  contador de eventos criticos
      33  diagnostico (bit0 Wi-Fi, bit3 firmware simulado)
     100  cenario (ScadaBR escreve)

   CENARIOS (HR 100)
     0 normal | 1 atencao por vibracao | 2 critico | 3 atencao por corrente |
     4 falha de comunicacao (heartbeat congela) | 5 pico de 1 s a cada 10 s |
     10 DEGRADACAO GRADUAL: corrente e vibracao sobem devagar (~2 min),
        como um rolamento se desgastando -> normal, atencao e critico.
   MOTOR PARADO: com o motor desligado (LIGA = 0, critico ou falha) a
     corrente vai a 0 e a vibracao cai para o residual (~3 mg), como num
     motor real. Ao religar, os valores do cenario voltam.

   BIBLIOTECA: "modbus-esp8266" (Alexander Emelianov), versao 4.1.0, pelo
   Gerenciador de Bibliotecas da Arduino IDE. Placa: "ESP32 Dev Module",
   pacote esp32 da Espressif (testado na 2.0.17).
   ====================================================================== */

#include <WiFi.h>
#include <ModbusIP_ESP8266.h>
#include <Preferences.h>

// ------------------------------------------------------------ Wi-Fi
const char* WIFI_SSID  = "NOME_DA_REDE";      // <-- mesma rede do notebook
const char* WIFI_SENHA = "SENHA_DA_REDE";     // <-- senha do Wi-Fi
// Padrao: DHCP. O IP recebido aparece no Monitor Serial (115200) e deve ser
// colocado no data source do ScadaBR. Para IP fixo, mude para true e ajuste
// os tres enderecos abaixo para a faixa da sua rede.
#define USAR_IP_FIXO  false
IPAddress IP_FIXO (192, 168, 1, 50);
IPAddress GATEWAY (192, 168, 1, 1);
IPAddress MASCARA (255, 255, 255, 0);

// ------------------------------------------------------------ ligacoes
#define PIN_RESET_BT   14   // botao de reset local (para GND)  = X0.1
#define PIN_MOTOR      26   // rele/contator do motor           = Y0.0
#define PIN_VERDE      25   // sinaleiro verde                  = Y0.1
#define PIN_AMARELO    33   // sinaleiro amarelo                = Y0.2
#define PIN_VERMELHO   32   // sinaleiro vermelho               = Y0.3
#define PIN_BUZZER     27   // buzzer                           = Y0.4
#define PIN_LED_WIFI    2   // LED da placa: aceso = Wi-Fi OK

// ------------------------------------------------------------ simulacao
const float RUIDO_VIB  = 0.04f;    // +-4 % de ruido na vibracao
const float RUIDO_CORR = 0.015f;   // +-1,5 % de ruido na corrente
const uint32_t RAMPA_MS = 120000;  // cenario 10: degradacao em 2 minutos

// ------------------------------------------------------------ registradores
enum { HR_VIB = 0, HR_CORR = 1, HR_HB = 2,
       HR_LIM_VIB_AT = 10, HR_LIM_VIB_CR = 11, HR_LIM_COR_AT = 12, HR_LIM_COR_CR = 13,
       HR_ESTADO = 20, HR_CONT_CRIT = 21, HR_DIAG = 33, HR_CENARIO = 100,
       N_HREG = 101 };
enum { CO_LIGA = 0, CO_RESET = 1, CO_FALHA = 10, CO_ATENCAO = 21, CO_CRITICO = 22,
       N_COIL = 23 };

ModbusIP mb;
Preferences nvs;

// ------------------------------------------------------------ "temporizador TON"
// Mesmo comportamento do TMR do AS300: conta enquanto a entrada esta ativa,
// zera quando ela cai. q = contato do temporizador.
struct TON {
  uint32_t preset, t0 = 0; bool ativo = false, q = false;
  explicit TON(uint32_t ms) : preset(ms) {}
  bool run(bool in, uint32_t agora) {
    if (!in) { ativo = false; q = false; return q; }
    if (!ativo) { ativo = true; t0 = agora; }
    q = (agora - t0 >= preset);
    return q;
  }
};

TON T0_atencao(3000);   // T0: condicao de atencao por 3 s
TON T1_critico(2000);   // T1: condicao critica por 2 s
TON T2_watchdog(5000);  // T2: heartbeat parado por 5 s

// ------------------------------------------------------------ estado (= "M" e "D")
uint16_t vibMg = 50, corrMa = 500, heartbeat = 0, hbAnterior = 0, contCrit = 0;
bool M10_falha = false, M21_atencao = false, M22_critico = false, M22_ant = false;
uint32_t tHB = 0, tLog = 0, tRampa = 0;
uint16_t cenarioAnt = 0xFFFF;
bool motorLigado = true;          // estado da saida Y0.0 na varredura anterior

// ------------------------------------------------------------ ruido
// Valor base +- uma fracao aleatoria, para o grafico do ScadaBR parecer um
// sinal medido (o ruido fica bem abaixo da histerese de 10 %).
uint16_t comRuido(uint16_t base, float frac) {
  if (base == 0) return 0;
  float r = ((float)esp_random() / 4294967295.0f) * 2.0f - 1.0f;   // -1..1
  float v = base * (1.0f + frac * r);
  return (uint16_t)max(0.0f, v);
}

// ------------------------------------------------------------ cenarios de teste
void valoresDoCenario(uint16_t c, uint32_t agora, uint16_t &vib, uint16_t &corr) {
  switch (c) {
    case 10: {                                        // degradacao gradual
      float f = min(1.0f, (float)(agora - tRampa) / RAMPA_MS);
      vib  = 50  + (uint16_t)(f * 230);               //  50 -> 280 mg
      corr = 500 + (uint16_t)(f * 380);               // 500 -> 880 mA
      break; }
    case 1:  vib = 130; corr = 520; break;            // atencao por vibracao
    case 2:  vib = 260; corr = 700; break;            // critico
    case 3:  vib = 60;  corr = 680; break;            // atencao por corrente
    case 5:  corr = 500;                              // pico de 1 s a cada 10 s
             vib = ((agora % 10000UL) < 1000UL) ? 260 : 50; break;
    default: vib = 50;  corr = 500; break;            // 0 normal / 4 falha com.
  }
}

// ------------------------------------------------------------ limites (NVS)
void carregaLimites() {
  nvs.begin("manutpred", false);
  mb.Hreg(HR_LIM_VIB_AT, nvs.getUShort("lva", 100));
  mb.Hreg(HR_LIM_VIB_CR, nvs.getUShort("lvc", 200));
  mb.Hreg(HR_LIM_COR_AT, nvs.getUShort("lca", 650));
  mb.Hreg(HR_LIM_COR_CR, nvs.getUShort("lcc", 800));
}

void salvaLimitesSeMudou() {
  static uint16_t ult[4] = {0, 0, 0, 0};
  const char* ch[4] = {"lva", "lvc", "lca", "lcc"};
  for (int i = 0; i < 4; i++) {
    uint16_t v = mb.Hreg(HR_LIM_VIB_AT + i);
    if (v == 0) { v = nvs.getUShort(ch[i], 100); mb.Hreg(HR_LIM_VIB_AT + i, v); }  // evita limite 0
    if (v != ult[i]) { nvs.putUShort(ch[i], v); ult[i] = v; }
  }
}

// ------------------------------------------------------------ logica (= Ladder)
void varreduraLogica(uint32_t agora) {
  uint16_t cenario = mb.Hreg(HR_CENARIO);
  bool liga  = mb.Coil(CO_LIGA);
  bool reset = mb.Coil(CO_RESET) || (digitalRead(PIN_RESET_BT) == LOW);   // M1 ou X0.1

  // 1) Aquisicao simulada (com ruido). O cenario 10 recomeca a rampa
  //    sempre que e escolhido.
  if (cenario != cenarioAnt) { tRampa = agora; cenarioAnt = cenario; }
  static uint32_t tAmostra = 0;
  if (agora - tAmostra >= 500) {                       // nova "medida" a cada 0,5 s
    tAmostra = agora;
    uint16_t vb, cb;
    valoresDoCenario(cenario, agora, vb, cb);
    if (!motorLigado) { vb = 3; cb = 0; }              // motor parado: sem corrente
    vibMg  = comRuido(vb, RUIDO_VIB);
    corrMa = comRuido(cb, RUIDO_CORR);
  }

  // 2) Heartbeat +1/s (congela no cenario 4 = falha de comunicacao simulada)
  while (agora - tHB >= 1000) {
    tHB += 1000;
    if (cenario != 4) heartbeat++;
  }

  // 3) Watchdog (T2): heartbeat sem mudar por 5 s -> SET M10 (trava)
  //    (no Ladder: D2 <> D3 zera T2; aqui hbAnterior faz o papel de D3)
  bool hbMudou = (heartbeat != hbAnterior);
  hbAnterior = heartbeat;
  if (T2_watchdog.run(!hbMudou, agora)) M10_falha = true;   // muda a cada 1 s -> T2 zera

  uint16_t limVA = mb.Hreg(HR_LIM_VIB_AT), limVC = mb.Hreg(HR_LIM_VIB_CR);
  uint16_t limCA = mb.Hreg(HR_LIM_COR_AT), limCC = mb.Hreg(HR_LIM_COR_CR);

  // 4) Atencao (T0 3 s) com histerese de 90 %
  bool M20_condAten = (vibMg >= limVA) || (corrMa >= limCA);
  if (T0_atencao.run(M20_condAten, agora)) M21_atencao = true;
  if (vibMg < (uint32_t)limVA * 9 / 10 && corrMa < (uint32_t)limCA * 9 / 10) M21_atencao = false;

  // 5) Critico (T1 2 s) -> SET M22 (trava) e conta borda de subida (LDP)
  bool M23_condCrit = (vibMg >= limVC) || (corrMa >= limCC);
  if (T1_critico.run(M23_condCrit, agora)) M22_critico = true;
  if (M22_critico && !M22_ant) contCrit++;
  M22_ant = M22_critico;

  // 6) Reset: libera a trava critica se a condicao sumiu, e a falha se o
  //    heartbeat voltou a andar (T2 desligado). O RESET do ScadaBR autolimpa.
  if (reset) {
    if (!M23_condCrit) M22_critico = false;
    if (!T2_watchdog.q) M10_falha = false;
    mb.Coil(CO_RESET, false);
  }

  // 7) Estado com prioridade: falha(3) > critico(2) > atencao(1) > normal(0)
  uint16_t estado = M10_falha ? 3 : M22_critico ? 2 : M21_atencao ? 1 : 0;

  // 8) Saidas (Y0.0..Y0.4)
  bool pisca = (agora / 500) % 2;                       // M30: 0,5 s / 0,5 s
  bool motor = liga && !M22_critico && !M10_falha;
  digitalWrite(PIN_MOTOR,    motor);
  motorLigado = motor;
  digitalWrite(PIN_VERDE,    estado == 0);
  digitalWrite(PIN_AMARELO,  estado == 1 || (estado == 3 && pisca));
  digitalWrite(PIN_VERMELHO, estado == 2);
  digitalWrite(PIN_BUZZER,   estado == 2);

  // 9) Publica para o ScadaBR
  mb.Hreg(HR_VIB, vibMg);
  mb.Hreg(HR_CORR, corrMa);
  mb.Hreg(HR_HB, heartbeat);
  mb.Hreg(HR_ESTADO, estado);
  mb.Hreg(HR_CONT_CRIT, contCrit);
  mb.Hreg(HR_DIAG, (WiFi.status() == WL_CONNECTED ? 0x01 : 0) | 0x08);
  mb.Coil(CO_FALHA, M10_falha);
  mb.Coil(CO_ATENCAO, M21_atencao);
  mb.Coil(CO_CRITICO, M22_critico);
}

// ------------------------------------------------------------ Wi-Fi
void conectaWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                                  // resposta Modbus mais estavel
  if (USAR_IP_FIXO) WiFi.config(IP_FIXO, GATEWAY, MASCARA, GATEWAY);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
  Serial.printf("Conectando ao Wi-Fi \"%s\"", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(300); Serial.print("."); }
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("\nWi-Fi OK. IP da ESP32: %s  (use este IP no data source do ScadaBR, porta 502)\n",
                  WiFi.localIP().toString().c_str());
  else
    Serial.println("\nWi-Fi ainda nao conectou; a ESP32 segue tentando sozinha.");
}

// ------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nESP32 SIMULADA - manutencao preditiva (Modbus TCP -> ScadaBR)");

  pinMode(PIN_RESET_BT, INPUT_PULLUP);
  for (int p : {PIN_MOTOR, PIN_VERDE, PIN_AMARELO, PIN_VERMELHO, PIN_BUZZER, PIN_LED_WIFI}) {
    pinMode(p, OUTPUT); digitalWrite(p, LOW);
  }

  conectaWifi();
  WiFi.setAutoReconnect(true);

  mb.server(502);
  mb.addHreg(0, 0, N_HREG);                              // HR 0..100
  mb.addCoil(0, false, N_COIL);                          // coils 0..22
  carregaLimites();
  mb.Coil(CO_LIGA, true);                                // M200: motor habilitado ao iniciar
  mb.Hreg(HR_CENARIO, 0);

  tHB = tLog = tRampa = millis();
}

void loop() {
  uint32_t agora = millis();
  mb.task();                                             // atende o ScadaBR

  static uint32_t tScan = 0;
  if (agora - tScan >= 20) {                             // "varredura" a cada 20 ms
    tScan = agora;
    varreduraLogica(agora);
  }

  static uint32_t tNvs = 0;
  if (agora - tNvs >= 2000) { tNvs = agora; salvaLimitesSeMudou(); }

  digitalWrite(PIN_LED_WIFI, WiFi.status() == WL_CONNECTED);

  if (agora - tLog >= 1000) {
    tLog = agora;
    Serial.printf("[SIM] cen=%u vib=%u mg corr=%u mA hb=%u estado=%u aten=%d crit=%d falha=%d contCrit=%u ip=%s\n",
                  mb.Hreg(HR_CENARIO), vibMg, corrMa, heartbeat, mb.Hreg(HR_ESTADO),
                  M21_atencao, M22_critico, M10_falha, contCrit,
                  WiFi.localIP().toString().c_str());
  }
}
