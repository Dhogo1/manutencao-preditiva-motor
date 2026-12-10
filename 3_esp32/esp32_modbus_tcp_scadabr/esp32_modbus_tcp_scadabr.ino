/* ======================================================================
   MANUTENCAO PREDITIVA DE MOTOR (INDUSTRIA 4.0) - NO DE CAMPO ESP32
   ESP32 + SCT-013 (corrente)  --Wi-Fi / Modbus TCP-->  ScadaBR 1.2

   Disciplina: Automacao Industrial - EST/UEA
   Autor: Diogo de Mello Silva | Orientador: Prof. Luis Delfin Rojas Puron

   ARQUITETURA (decisao do professor, 03/12/2026)
     - A ESP32 mede a corrente, CLASSIFICA o estado do motor e publica tudo
       como SERVIDOR Modbus TCP (porta 502). O ScadaBR le direto da ESP32.
     - A logica e a MESMA do programa Ladder do CLP Delta AS300 (que fica
       demonstrado separadamente no simulador do ISPSoft): temporizadores,
       travas (SET/RST), histerese, watchdog, prioridade de estados e saidas.

   MAPA MODBUS (igual ao do CLP -> o ScadaBR nao muda, so o IP)
     Holding registers                     Coils
       0  vibracao (mg)*                     0  LIGA (ScadaBR escreve)
       1  corrente RMS (mA)                  1  RESET (ScadaBR escreve, autolimpa)
       2  heartbeat (+1/s)                  10  FALHA COM./SENSOR (trava)
      10  lim. vib. atencao  (padrao 100)   21  ATENCAO
      11  lim. vib. critico  (padrao 200)   22  CRITICO (trava)
      12  lim. corr. atencao (padrao 650)
      13  lim. corr. critico (padrao 800)
      20  estado 0 normal/1 atencao/2 critico/3 falha
      21  contador de eventos criticos
      33  diagnostico (bit0 Wi-Fi, bit1 SCT-013 ok, bit2 modo sensor real)
     100  cenario (ScadaBR escreve)
     * Nao ha acelerometro neste projeto: no modo real (cenario 10) a
       vibracao fica em 0 e so a corrente classifica o motor. Nos cenarios de
       teste 0..5 a vibracao e simulada, como no Ladder.

   CENARIOS (HR 100)
     0 normal | 1 atencao por vibracao | 2 critico | 3 atencao por corrente |
     4 falha de comunicacao (heartbeat congela) | 5 pico de 1 s a cada 10 s |
     10 SENSOR REAL (SCT-013)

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
#define PIN_SCT        34   // SCT-013 com polarizacao em ~1,65 V (ADC1)
#define PIN_RESET_BT   14   // botao de reset local (para GND)  = X0.1
#define PIN_MOTOR      26   // rele/contator do motor           = Y0.0
#define PIN_VERDE      25   // sinaleiro verde                  = Y0.1
#define PIN_AMARELO    33   // sinaleiro amarelo                = Y0.2
#define PIN_VERMELHO   32   // sinaleiro vermelho               = Y0.3
#define PIN_BUZZER     27   // buzzer                           = Y0.4
#define PIN_LED_WIFI    2   // LED da placa: aceso = Wi-Fi OK

// ------------------------------------------------------------ SCT-013
// SCT-013-005: 5 A -> 1 V RMS. Para outro modelo, troque A/V
// (ex.: 030 -> 30 A/V). CAL_CORR = ajuste fino com alicate amperimetro.
const float SCT_A_POR_V   = 5.0f;
const float CAL_CORR      = 1.00f;
const float CORR_RUIDO_MA = 30.0f;    // abaixo disso considera 0 mA
const uint32_t JANELA_RMS_MS     = 200;   // 12 ciclos de 60 Hz
const uint32_t AMOSTRA_US        = 250;   // 4 kHz

// ------------------------------------------------------------ registradores
enum { HR_VIB = 0, HR_CORR = 1, HR_HB = 2,
       HR_LIM_VIB_AT = 10, HR_LIM_VIB_CR = 11, HR_LIM_COR_AT = 12, HR_LIM_COR_CR = 13,
       HR_ESTADO = 20, HR_CONT_CRIT = 21, HR_DIAG = 33, HR_CENARIO = 100,
       N_HREG = 101 };
enum { CO_LIGA = 0, CO_RESET = 1, CO_FALHA = 10, CO_ATENCAO = 21, CO_CRITICO = 22,
       N_COIL = 23 };
const uint16_t CENARIO_SENSOR = 10;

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
bool sctOk = true;
uint16_t corrReal = 0;
uint32_t tHB = 0, tLog = 0, tAmostra = 0, tJanela = 0;
double sSoma = 0, sQuad = 0; uint32_t nAm = 0;

// ------------------------------------------------------------ SCT-013 (nao bloqueante)
// Acumula amostras a 4 kHz; a cada 200 ms calcula o RMS retirando a
// componente continua (polarizacao). Nao trava o Modbus.
void amostraCorrente(uint32_t agoraUs, uint32_t agoraMs) {
  if (agoraUs - tAmostra >= AMOSTRA_US) {
    tAmostra = agoraUs;
    double mv = analogReadMilliVolts(PIN_SCT);
    sSoma += mv; sQuad += mv * mv; nAm++;
  }
  if (agoraMs - tJanela >= JANELA_RMS_MS && nAm > 50) {
    tJanela = agoraMs;
    double media = sSoma / nAm;
    double vrmsMv = sqrt(max(0.0, sQuad / nAm - media * media));
    sctOk = (media > 1200 && media < 2100);            // polarizacao ~1,65 V
    double ma = vrmsMv * SCT_A_POR_V * CAL_CORR;       // mV x (A/V) = mA
    if (ma < CORR_RUIDO_MA) ma = 0;
    corrReal = (uint16_t)min(ma, 65535.0);
    sSoma = sQuad = 0; nAm = 0;
  }
}

// ------------------------------------------------------------ cenarios de teste
void valoresDoCenario(uint16_t c, uint32_t agora, uint16_t &vib, uint16_t &corr) {
  switch (c) {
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

  // 1) Aquisicao: valores do cenario ou do SCT-013
  if (cenario == CENARIO_SENSOR) { vibMg = 0; corrMa = corrReal; }
  else valoresDoCenario(cenario, agora, vibMg, corrMa);

  // 2) Heartbeat +1/s (congela no cenario 4 = falha de comunicacao simulada;
  //    no modo real tambem congela se o SCT-013 sair da polarizacao)
  while (agora - tHB >= 1000) {
    tHB += 1000;
    bool congela = (cenario == 4) || (cenario == CENARIO_SENSOR && !sctOk);
    if (!congela) heartbeat++;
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
  mb.Hreg(HR_DIAG, (WiFi.status() == WL_CONNECTED ? 0x01 : 0) | (sctOk ? 0x02 : 0) |
                   (cenario == CENARIO_SENSOR ? 0x04 : 0));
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
  Serial.println("\nNo de campo ESP32 - manutencao preditiva (Modbus TCP -> ScadaBR)");

  pinMode(PIN_RESET_BT, INPUT_PULLUP);
  for (int p : {PIN_MOTOR, PIN_VERDE, PIN_AMARELO, PIN_VERMELHO, PIN_BUZZER, PIN_LED_WIFI}) {
    pinMode(p, OUTPUT); digitalWrite(p, LOW);
  }
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SCT, ADC_11db);           // faixa ate ~3,1 V

  conectaWifi();
  WiFi.setAutoReconnect(true);

  mb.server(502);
  mb.addHreg(0, 0, N_HREG);                              // HR 0..100
  mb.addCoil(0, false, N_COIL);                          // coils 0..22
  carregaLimites();
  mb.Coil(CO_LIGA, true);                                // M200: motor habilitado ao iniciar
  mb.Hreg(HR_CENARIO, 0);

  tHB = tLog = tJanela = millis();
  tAmostra = micros();
}

void loop() {
  uint32_t agora = millis();
  mb.task();                                             // atende o ScadaBR
  amostraCorrente(micros(), agora);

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
    Serial.printf("cen=%u vib=%u mg corr=%u mA hb=%u estado=%u aten=%d crit=%d falha=%d contCrit=%u sct=%s ip=%s\n",
                  mb.Hreg(HR_CENARIO), vibMg, corrMa, heartbeat, mb.Hreg(HR_ESTADO),
                  M21_atencao, M22_critico, M10_falha, contCrit, sctOk ? "ok" : "FORA",
                  WiFi.localIP().toString().c_str());
  }
}
