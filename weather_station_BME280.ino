/*
 * Mini Estação Meteorológica BME280
 * Modelo Matemático de Previsão de Chuva com Corretores Adaptativos
 * ESP32 WROOM + BME280 (I2C)
 * 
 * WiFi: brisa-4027989 / lcja3298x
 * UI: Dark Modern
 */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
// JSON construído manualmente (sem dependências externas)

// ESP32 toolchain workaround: std::min/std::max reject mixed numeric types
// Override with C-style macros that handle any combination (float/int/double)
#undef min
#undef max
#define min(a,b) ((a) < (b) ? (a) : (b))
#define max(a,b) ((a) > (b) ? (a) : (b))

// ============================================================
// CONFIGURAÇÕES
// ============================================================
// WiFi - tenta salvo em NVS, fallback para defaults e AP
#define WIFI_AP_SSID "Estacao-Meteorologica"
#define WIFI_AP_PASS "meteocfg"
String wifi_ssid = "brisa-4027989";
String wifi_pass = "lcja3298x";

#define BME280_ADDR 0x76
#define SAMPLE_INTERVAL_FAST_MS 1000    // 1s entre leituras (buffer alta freq)
#define SAMPLE_INTERVAL_MS 10000        // 10s entre medias adicionadas ao modelo
#define MODEL_INTERVAL_S 600            // 10 min para modelo (600s)
#define HISTORY_SIZE 144                // 24h em intervalos de 10 min
#define CALIBRATION_MIN_SAMPLES 6       // minimo de amostras para previsao
#define WIND_K 8.5f                     // constante de vento indireto
#define WIND_CALIB_SAMPLES 3

WebServer server(80);
Preferences prefs;

// ============================================================
// BME280 - Estrutura de Calibração (código raw do usuário)
// ============================================================
struct {
  uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
  uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4;
  int16_t dig_P5;  int16_t dig_P6; int16_t dig_P7; int16_t dig_P8; int16_t dig_P9;
  uint8_t  dig_H1; int16_t dig_H2; uint8_t  dig_H3; int16_t dig_H4; int16_t dig_H5; int8_t dig_H6;
} calib;

int32_t t_fine;
float lastP, lastT, lastUR;
unsigned long lastModelRun = 0;

// ============================================================
// THINGSPEAK CONFIG
// ============================================================
#define THINGSPEAK_INTERVAL_MS 60000
struct {
  String write_key;
  String read_key;
  unsigned long channel_id;
  bool enabled;
  unsigned long last_send;
} ts_config = { "9R43U2K63NBNSOQU", "FI880VTPER474GDI", 3412475, true, 0 };

// ============================================================
// HISTÓRICO DO MODELO (buffers circulares)
// ============================================================
struct {
  float P[ HISTORY_SIZE ];
  float T[ HISTORY_SIZE ];
  float UR[ HISTORY_SIZE ];
  int count;
  int head;
  float P_acc;   // acumulador para media movel
  float T_acc;
  float UR_acc;
} history;

// ============================================================
// ESTADO DOS CORRETORES ADAPTATIVOS
// ============================================================
struct {
  float C_P, C_UR, C_T, C_H;      // corretores principais
  float C_total;                    // corretor total ensemble
  float C1_long, C2_long, C3_long, C4_long; // corretores longo prazo
  float E_P, E_UR, E_T;            // erros recursivos
  float E_R;                       // erro de intensidade
  float C_ensemble;                // corretor ensemble final
  
  // acumuladores para medias e variancias
  float sum_P, sum_T, sum_UR;
  float sum_P2, sum_T2, sum_UR2;
  int sum_count;
  
  // medias climatologicas carregadas
  float P_clim, T_clim, UR_clim, R_clim;
  int current_month;
  
  // tau (contador de saturacao)
  float tau_UR;
  float tau_chuva;
  
  // detectores
  bool I_chuva;
  float R_est;
  float S_short;
  float S_long;
  float S_total;
  
  // vento indireto
  float wind_speed;
  
  // pluviometria indireta
  float rain_accum_today;
  unsigned long last_rain_reset;
  
  // calibracao
  bool calibrated;
  unsigned long start_time;
  
  // persistencia
  float C_persist;
} model;

// ============================================================
// BUFFER DE ALTA FREQUENCIA (1 leitura/segundo - 10 ultimos)
// ============================================================
#define HF_SIZE 10
struct {
  float P[HF_SIZE];
  float T[HF_SIZE];
  float UR[HF_SIZE];
  int count;
  int head;
  float sum_P, sum_T, sum_UR; // soma corrente para media a cada 10s
} hf;

// ============================================================
// HISTORICO RAPIDO (medias de 10 em 10 segundos, 60 entradas = 10 min)
// ============================================================
#define FAST_HIST_SIZE 60
struct {
  float P[FAST_HIST_SIZE];
  float T[FAST_HIST_SIZE];
  float UR[FAST_HIST_SIZE];
  int count;
  int head;
} fast;

// ============================================================
// MODELOS ALTERNATIVOS DE PREVISAO (para comparacao)
// ============================================================
struct {
  // Modelo Threshold Classico (regras meteorologicas)
  float rain_threshold;
  // Modelo de Regressao Linear
  float rain_linear;
  // Modelo Exponencial de Saturacao
  float rain_exp;
  // Modelo Fuzzy (logica nebulosa)
  float rain_fuzzy;
  
  // Velocidade do vento - Bernoulli simplificado
  float wind_bernoulli;
  // Velocidade do vento - Gradiente
  float wind_gradient;
  // Velocidade do vento - Estatistico
  float wind_statistical;
  
  // Contadores
  float dP_10s, dT_10s, dUR_10s; // variacao em 10s (do buffer rapido)
  float dP_30s, dT_30s, dUR_30s; // variacao em 30s
  float dP_60s, dT_60s, dUR_60s; // variacao em 60s
} alt;

// ============================================================
// TABELA DE DADOS PARA ANALISE (buffer circular na RAM)
// ============================================================
#define TABLE_SIZE 120 // ultimas 120 linhas (~20h a cada 10min)
struct DataTableEntry {
  unsigned long time;
  float P, T, UR;
  float S_main, S_thresh, S_linear, S_exp, S_fuzzy;
  float W_main, W_bern, W_grad, W_stat;
  bool rain_now;
  float rain_intensity;
  int idx;
};
DataTableEntry data_table[TABLE_SIZE];
int data_table_count = 0;
int data_table_head = 0;

// ============================================================
// ESTADO SALVO NA NVS (7 ultimas amostras + corretores)
// ============================================================
#define SAVED_HISTORY 40
struct SavedState {
  float P[SAVED_HISTORY];
  float T[SAVED_HISTORY];
  float UR[SAVED_HISTORY];
  int count;
  int head;
  float C_P, C_UR, C_T, C_H, C_total;
  float C1_long, C2_long, C3_long, C4_long;
  float C_ensemble, C_persist;
  float E_R;
  float tau_UR, tau_chuva;
  float rain_accum_today;
  unsigned long last_rain_reset;
  int sum_count;
  float sum_P, sum_T, sum_UR, sum_P2, sum_T2, sum_UR2;
};

// Segundo bloco de 40 amostras (total 80)
struct SavedState2 {
  float P[SAVED_HISTORY];
  float T[SAVED_HISTORY];
  float UR[SAVED_HISTORY];
  int count;
};

// ============================================================
// PROTÓTIPOS BME280
// ============================================================
float compensarTemperatura(int32_t adc_T);
float compensarPressao(int32_t adc_P);
float compensarUmidade(int32_t adc_H);
void lerCoeficientesCalibracao();
bool lerBME280(float &p, float &t, float &ur);

// ============================================================
// PROTÓTIPOS MODELO
// ============================================================
void addToHistory(float p, float t, float ur);
void updateModel();
void updateCorrectors();
void calcShortTermPrediction();
void calcRainDetector();
void calcRainIntensity();
void calcLongTermPrediction();
void calcHybridEnsemble();
void calcWindEstimation();
void calcPluviometric();
void addHFBuffer(float p, float t, float ur);
void processHFBuffer();
void addFastHistory(float p, float t, float ur);
void calcAltRainModels();
void calcAltWindModels();
float calcRainThreshold();
float calcRainLinear();
float calcRainExp();
float calcRainFuzzy();
float calcWindBernoulli();
float calcWindGradient();
float calcWindStatistical();
float getFastDelta(float* buf, int steps);
void addDataTableEntry();
void saveTableToNvs();
void loadTableFromNvs();
void clearTableFromNvs();
void initClimatologicalData();
void loadClimatologicalData();
void saveClimatologicalData();
void saveModelState();
void loadModelState();
bool hasSavedState();

// ============================================================
// PROTÓTIPOS WEB
// ============================================================
void handleRoot();
void handleData();
void handleClimate();
void handleSaveClimate();
void handleWiFiConfig();
void handleSaveWiFi();
void handleTable();
void handleClearTable();
void handleReset();
void handleThingSpeak();
void handleSaveThingSpeak();
void sendToThingSpeak();
void loadThingSpeakConfig();
void saveThingSpeakConfig();
String generateHTML();

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== Mini Estação Meteorológica ===");

  // Inicializa I2C
  Wire.begin(21, 22);
  
  // Testa BME280
  Wire.beginTransmission(BME280_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("[ERRO] BME280 não respondeu!");
    while(1) delay(100);
  }
  Serial.println("[OK] BME280 encontrado!");

  lerCoeficientesCalibracao();
  
  // Configura sensor
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF2); Wire.write(0x01); // ctrl_hum: oversampling x1
  Wire.endTransmission();
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF4); Wire.write(0x27); // ctrl_meas: temp x1, press x1, normal mode
  Wire.endTransmission();
  
  // Inicializa buffer alta frequencia (1 leitura/segundo)
  hf.count = 0;
  hf.head = 0;
  hf.sum_P = 0; hf.sum_T = 0; hf.sum_UR = 0;

  // Inicializa historico rapido (medias de 10s)
  fast.count = 0;
  fast.head = 0;

  // Inicializa historico
  history.count = 0;
  history.head = 0;
  history.P_acc = 0;
  history.T_acc = 0;
  history.UR_acc = 0;

  // Inicializa modelos alternativos
  memset(&alt, 0, sizeof(alt));

  // Inicializa tabela de dados e carrega da NVS
  data_table_count = 0;
  data_table_head = 0;
  loadTableFromNvs();

  // Inicializa modelo
  memset(&model, 0, sizeof(model));
  model.start_time = millis();
  model.calibrated = false;
  model.current_month = 6; // junho (default)
  model.C_ensemble = 1.0f;
  model.C_persist = 0.0f;

  // Inicializa e carrega dados climatológicos (30-year normals)
  initClimatologicalData();
  prefs.begin("climate", false);
  loadClimatologicalData();
  prefs.end();

  // Carrega ultimo estado salvo do modelo (7 amostras + corretores)
  loadModelState();
  // Se carregou dados, faz o modelo rodar imediatamente
  if (history.count >= CALIBRATION_MIN_SAMPLES) {
    model.calibrated = true;
    lastModelRun = millis() - MODEL_INTERVAL_S * 1000UL + 5000; // roda em 5s
  }

  // WiFi - carrega credenciais salvas ou usa default
  prefs.begin("wifi", true);
  String savedSSID = prefs.getString("ssid", "");
  String savedPass = prefs.getString("pass", "");
  prefs.end();
  if (savedSSID.length() > 0) { wifi_ssid = savedSSID; wifi_pass = savedPass; }

  Serial.print("Conectando WiFi ");
  WiFi.mode(WIFI_STA);
  WiFi.begin(wifi_ssid.c_str(), wifi_pass.c_str());
  int wc = 0;
  while (WiFi.status() != WL_CONNECTED && wc < 80) {
    delay(500);
    Serial.print(".");
    wc++;
  }

  bool wifiOK = (WiFi.status() == WL_CONNECTED);
  if (wifiOK) {
    Serial.println("\n[OK] WiFi conectado!");
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    Serial.print("Sincronizando NTP");
    time_t ntp_now = time(nullptr);
    int ntp_wait = 0;
    while (ntp_now < 100000 && ntp_wait < 20) {
      delay(500); ntp_now = time(nullptr); ntp_wait++;
    }
    if (ntp_now > 100000) Serial.println(" [OK]");
    else Serial.println(" [FALHOU]");
  } else {
    Serial.println("\n[AVISO] WiFi falhou! Criando AP de configuracao...");
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    Serial.print("AP SSID: ");
    Serial.println(WIFI_AP_SSID);
    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());
  }

  // Web Server
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/climate", handleClimate);
  server.on("/saveclimate", HTTP_POST, handleSaveClimate);
  server.on("/wificonfig", handleWiFiConfig);
  server.on("/savewifi", HTTP_POST, handleSaveWiFi);
  server.on("/table", handleTable);
  server.on("/cleartable", handleClearTable);
  server.on("/reset", handleReset);
  server.on("/thingspeak", handleThingSpeak);
  server.on("/savets", HTTP_POST, handleSaveThingSpeak);
  server.begin();
  Serial.println("[OK] Servidor Web iniciado!");

  // Carrega config ThingSpeak
  loadThingSpeakConfig();

  // Leitura inicial
  float p, t, ur;
  if (lerBME280(p, t, ur)) {
    lastP = p; lastT = t; lastUR = ur;
  }
}

// ============================================================
// LOOP PRINCIPAL
// ============================================================
void loop() {
  server.handleClient();

  static unsigned long lastFastRead = 0;
  static unsigned long lastFastHistory = 0;
  unsigned long now = millis();

  // -------------------------------------------------------
  // 1. Leitura do sensor a cada 1 segundo (buffer alta freq)
  // -------------------------------------------------------
  if (now - lastFastRead >= SAMPLE_INTERVAL_FAST_MS) {
    lastFastRead = now;
    float p, t, ur;
    if (lerBME280(p, t, ur)) {
      addHFBuffer(p, t, ur);
    }
  }

  // -------------------------------------------------------
  // 2. A cada 10 segundos: media do buffer HF -> fast history
  //    e tambem alimenta o modelo principal
  // -------------------------------------------------------
  if (now - lastFastHistory >= SAMPLE_INTERVAL_MS) {
    lastFastHistory = now;
    processHFBuffer(); // gera media e adiciona ao fast history
  }

  // -------------------------------------------------------
  // 3. A cada 10 minutos: calcula modelo matematico completo
  //    + adiciona entrada na tabela de comparacao
  // -------------------------------------------------------
  if (now - lastModelRun >= MODEL_INTERVAL_S * 1000UL) {
    lastModelRun = now;
    if (fast.count >= 1) {
      int n = min(fast.count, FAST_HIST_SIZE);
      float sp = 0, st = 0, sur = 0;
      int idx = fast.head;
      for (int i = 0; i < n; i++) {
        idx = (idx - 1 + FAST_HIST_SIZE) % FAST_HIST_SIZE;
        sp += fast.P[idx]; st += fast.T[idx]; sur += fast.UR[idx];
      }
      sp /= n; st /= n; sur /= n;
      addToHistory(sp, st, sur);
      updateModel();
      addDataTableEntry();
      saveTableToNvs();
    }
  }

  // -------------------------------------------------------
  // 4. Calcula modelos alternativos a cada 10s
  // -------------------------------------------------------
  static unsigned long lastAlt = 0;
  if (now - lastAlt >= SAMPLE_INTERVAL_MS) {
    lastAlt = now;
    if (fast.count >= 2) {
      calcAltRainModels();
      calcAltWindModels();
    }
  }

  // WiFi monitor: tenta reconectar se perdeu sinal
  static unsigned long lastWifiCheck = 0;
  if (now - lastWifiCheck >= 30000) {
    lastWifiCheck = now;
    if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] Desconectado. Tentando reconectar...");
      WiFi.reconnect();
    }
  }

  // ThingSpeak: envia dados a cada 60s
  if (ts_config.enabled && WiFi.status() == WL_CONNECTED) {
    if (now - ts_config.last_send >= THINGSPEAK_INTERVAL_MS) {
      ts_config.last_send = now;
      sendToThingSpeak();
    }
  }

  // Reseta acumulador pluviometrico diario
  if (now - model.last_rain_reset >= 86400000UL) {
    model.rain_accum_today = 0;
    model.last_rain_reset = now;
  }
}

// ============================================================
// BME280 - LEITURA E COMPENSAÇÃO (código do usuário)
// ============================================================
bool lerBME280(float &p, float &t, float &ur) {
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF7);
  if (Wire.endTransmission() != 0) return false;
  
  Wire.requestFrom(BME280_ADDR, 8);
  if (Wire.available() < 8) return false;
  
  uint32_t p_msb  = Wire.read(); uint32_t p_lsb  = Wire.read(); uint32_t p_xlsb = Wire.read();
  uint32_t t_msb  = Wire.read(); uint32_t t_lsb  = Wire.read(); uint32_t t_xlsb = Wire.read();
  uint32_t h_msb  = Wire.read(); uint32_t h_lsb  = Wire.read();

  int32_t adc_P = (p_msb << 12) | (p_lsb << 4) | (p_xlsb >> 4);
  int32_t adc_T = (t_msb << 12) | (t_lsb << 4) | (t_xlsb >> 4);
  int32_t adc_H = (h_msb << 8) | h_lsb;

  t = compensarTemperatura(adc_T);
  p = compensarPressao(adc_P);
  ur = compensarUmidade(adc_H);
  
  return true;
}

float compensarTemperatura(int32_t adc_T) {
  int32_t var1, var2;
  var1 = ((((adc_T >> 3) - ((int32_t)calib.dig_T1 << 1))) * ((int32_t)calib.dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((int32_t)calib.dig_T1)) * ((adc_T >> 4) - ((int32_t)calib.dig_T1))) >> 12) * ((int32_t)calib.dig_T3)) >> 14;
  t_fine = var1 + var2;
  return (float)((t_fine * 5 + 128) >> 8) / 100.0;
}

float compensarPressao(int32_t adc_P) {
  int64_t var1, var2, p;
  var1 = ((int64_t)t_fine) - 128000;
  var2 = var1 * var1 * (int64_t)calib.dig_P6;
  var2 = var2 + ((var1 * (int64_t)calib.dig_P5) << 17);
  var2 = var2 + (((int64_t)calib.dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)calib.dig_P3) >> 8) + ((var1 * (int64_t)calib.dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)calib.dig_P1) >> 33;
  if (var1 == 0) return 0;
  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)calib.dig_P8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)calib.dig_P7) << 4);
  return (float)p / 256.0 / 100.0;
}

float compensarUmidade(int32_t adc_H) {
  int32_t v_x1_u32r;
  v_x1_u32r = (t_fine - ((int32_t)76800));
  v_x1_u32r = (((((adc_H << 14) - (((int32_t)calib.dig_H4) << 20) - (((int32_t)calib.dig_H5) * v_x1_u32r)) + ((int32_t)16384)) >> 15) * (((((((v_x1_u32r * ((int32_t)calib.dig_H6)) >> 10) * (((v_x1_u32r * ((int32_t)calib.dig_H3)) >> 11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) * ((int32_t)calib.dig_H2) + 8192) >> 14));
  v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)calib.dig_H1)) >> 4));
  v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
  v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);
  return (float)(v_x1_u32r >> 12) / 1024.0;
}

void lerCoeficientesCalibracao() {
  uint8_t data[26];
  
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0x88);
  Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 24);
  for (int i = 0; i < 24; i++) data[i] = Wire.read();

  calib.dig_T1 = (data[1] << 8) | data[0];
  calib.dig_T2 = (data[3] << 8) | data[2];
  calib.dig_T3 = (data[5] << 8) | data[4];
  calib.dig_P1 = (data[7] << 8) | data[6];
  calib.dig_P2 = (data[9] << 8) | data[8];
  calib.dig_P3 = (data[11] << 8) | data[10];
  calib.dig_P4 = (data[13] << 8) | data[12];
  calib.dig_P5 = (data[15] << 8) | data[14];
  calib.dig_P6 = (data[17] << 8) | data[16];
  calib.dig_P7 = (data[19] << 8) | data[18];
  calib.dig_P8 = (data[21] << 8) | data[20];
  calib.dig_P9 = (data[23] << 8) | data[22];

  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xA1);
  Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 1);
  calib.dig_H1 = Wire.read();

  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xE1);
  Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 7);
  for (int i = 0; i < 7; i++) data[i] = Wire.read();

  calib.dig_H2 = (data[1] << 8) | data[0];
  calib.dig_H3 = data[2];
  calib.dig_H4 = (data[3] << 4) | (data[4] & 0x0F);
  calib.dig_H5 = (data[5] << 4) | (data[4] >> 4);
  calib.dig_H6 = (int8_t)data[6];
}

// ============================================================
// HISTÓRICO - Gerenciamento do Buffer Circular
// ============================================================
void addToHistory(float p, float t, float ur) {
  int idx = history.head;
  
  // Atualiza acumuladores
  history.P_acc += p - history.P[idx];
  history.T_acc += t - history.T[idx];
  history.UR_acc += ur - history.UR[idx];
  
  history.P[idx] = p;
  history.T[idx] = t;
  history.UR[idx] = ur;
  
  history.head = (history.head + 1) % HISTORY_SIZE;
  if (history.count < HISTORY_SIZE) history.count++;
  
  // Atualiza estatisticas do modelo para corretores
  model.sum_P += p; model.sum_T += t; model.sum_UR += ur;
  model.sum_P2 += p*p; model.sum_T2 += t*t; model.sum_UR2 += ur*ur;
  model.sum_count++;
}

// ============================================================
// FUNÇÕES AUXILIARES DO MODELO
// ============================================================
float getBase(int offset, float* buf) {
  int n = min(history.count, 144);
  if (n < 1) return buf[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float s = 0;
  for (int i = 0; i < n; i++) {
    int idx = (history.head - 1 - i + HISTORY_SIZE) % HISTORY_SIZE;
    s += buf[idx];
  }
  return s / n;
}

float getVar(float* buf, float base) {
  if (history.count < 2) return 1.0;
  int n = min(history.count, 144);
  float s = 0;
  for (int i = 0; i < n; i++) {
    int idx = (history.head - 1 - i + HISTORY_SIZE) % HISTORY_SIZE;
    s += pow(buf[idx] - base, 2);
  }
  return s / max(1, n - 1);
}

float getDelta1h(float* buf) {
  if (history.count < 2) return 0;
  int i0 = (history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE;
  int steps = min(6, history.count - 1);
  int i_prev = (history.head - 1 - steps + HISTORY_SIZE) % HISTORY_SIZE;
  return buf[i0] - buf[i_prev];
}

float getDelta10m(float* buf) {
  if (history.count < 2) return 0;
  int i0 = (history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE;
  int i1 = (history.head - 2 + HISTORY_SIZE) % HISTORY_SIZE;
  return buf[i0] - buf[i1];
}

// ============================================================
// MODELO PRINCIPAL - Atualização Completa
// ============================================================
void updateModel() {
  if (history.count < 1) return;

  int n = min(history.count, HISTORY_SIZE);
  float P0 = history.P[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float T0 = history.T[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];

  // Linhas de base 24h
  float P_base = getBase(0, history.P);
  float T_base = getBase(0, history.T);
  float UR_base = getBase(0, history.UR);

  // Variancias
  float var_P = getVar(history.P, P_base);
  float var_T = getVar(history.T, T_base);
  float var_UR = getVar(history.UR, UR_base);
  float sigma_P = sqrt(max(var_P, 0.01f));
  float sigma_T = sqrt(max(var_T, 0.01f));
  float sigma_UR = sqrt(max(var_UR, 0.01f));

  // Taxas de variacao
  float dP1h = getDelta1h(history.P);
  float dT1h = getDelta1h(history.T);
  float dUR1h = getDelta1h(history.UR);
  float dUR10m = getDelta10m(history.UR);
  float dP10m = getDelta10m(history.P);
  float dT10m = getDelta10m(history.T);

  // Climatologia do mes
  float P30 = model.P_clim;
  float T30 = model.T_clim;
  float UR30 = model.UR_clim;
  float R30 = model.R_clim;

  // --- CORRETORES ADAPTATIVOS ---
  // Equação: C_P(t) = C_P(t-1) + α_P * (ΔP1h/σ_P - μ_ΔP/σ_ΔP) * L_P(t)
  float L_P = exp(-fabs((UR0 - UR30) / max(UR30, 1.0f)));
  model.C_P += 0.01f * (dP1h / sigma_P) * L_P;
  model.C_P = constrain(model.C_P, -3, 3);

  // Corretor Umidade
  float sigmoide_UR = 1.0 / (1.0 + exp(-0.5 * (UR0 - 75.0)));
  model.C_UR += 0.015f * (dUR10m / sigma_UR) * sigmoide_UR;
  model.C_UR = constrain(model.C_UR, -3, 3);

  // Corretor Temperatura
  float L_T = 1.0 / (1.0 + pow(fabs(dT1h / max(sigma_T, 0.1f)), 2));
  model.C_T += 0.01f * (dT1h / sigma_T) * L_T;
  model.C_T = constrain(model.C_T, -3, 3);

  // Corretor Hibrido
  float sigma_PUR = sqrt(var_P + var_UR) / 2.0;
  float L_H = tanh(fabs((dP1h * dUR10m) / max(dT1h * dUR10m, 0.01f) + 0.001f));
  model.C_H += 0.008f * ((dP1h * dUR10m) / max(sigma_PUR, 0.1f)) * L_H;
  model.C_H = constrain(model.C_H, -3, 3);

  // Corretor Total Ensemble
  model.C_total = (1 + model.C_P) * (1 + model.C_UR) * (1 + model.C_T) * (1 + model.C_H);
  model.C_total = constrain(model.C_total, 0.01f, 10.0f);

  // Corretores de Longo Prazo
  model.C1_long += 0.005f * ((P0 - P30) / max(sigma_P, 0.1f));
  model.C2_long += 0.005f * ((UR0 - UR30) / max(sigma_UR, 0.1f));
  model.C3_long += 0.005f * ((T0 - T30) / max(sigma_T, 0.1f));
  model.C1_long = constrain(model.C1_long, -3, 3);
  model.C2_long = constrain(model.C2_long, -3, 3);
  model.C3_long = constrain(model.C3_long, -3, 3);
  model.C4_long += 0.002f * ((model.R_est - R30) / max(R30 * 0.1f, 1.0f));
  model.C4_long = constrain(model.C4_long, -3, 3);

  // --- DETECTOR DE CHUVA ATIVA ---
  calcRainDetector();

  // --- PREVISÃO CURTO PRAZO ---
  calcShortTermPrediction();

  // --- INTENSIDADE DE CHUVA ---
  calcRainIntensity();

  // --- PREVISÃO LONGO ALCANCE ---
  calcLongTermPrediction();

  // --- VENTO INDIRETO ---
  calcWindEstimation();

  // --- PLUVIOMETRIA INDIRETA ---
  calcPluviometric();

  // --- ENSEMBLE HÍBRIDO ---
  calcHybridEnsemble();

  // --- CALIBRAÇÃO ---
  model.calibrated = (history.count >= CALIBRATION_MIN_SAMPLES);

  // Salva estado na NVS a cada execução do modelo
  saveModelState();
}

// ============================================================
// MÓDULO I: PREVISÃO DE CURTO PRAZO (1-3h)
// ============================================================
void calcShortTermPrediction() {
  int n = min(history.count, HISTORY_SIZE);
  float P0 = history.P[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float T0 = history.T[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];

  float P_base = getBase(0, history.P);
  float T_base = getBase(0, history.T);
  float UR_base = getBase(0, history.UR);

  float var_P = getVar(history.P, P_base);
  float var_T = getVar(history.T, T_base);
  float var_UR = getVar(history.UR, UR_base);
  float sigma_P = sqrt(max(var_P, 0.01f));
  float sigma_T = sqrt(max(var_T, 0.01f));
  float sigma_UR = sqrt(max(var_UR, 0.01f));

  float dP1h = getDelta1h(history.P);
  float dT1h = getDelta1h(history.T);
  float dUR10m = getDelta10m(history.UR);

  float P30 = model.P_clim;
  float T30 = model.T_clim;
  float UR30 = model.UR_clim;

  // Sub-score Barométrico-Hídrico
  float w_p = 2.0 * (1 + 0.5 * (model.E_P / max(sigma_P, 0.1f)) + 0.3 * model.C_P);
  float S_pres = fabs(dP1h) * (UR0 / max(UR30, 1.0f)) * w_p * (1 + tanh(model.C_P));

  // Sub-score Térmico
  float theta_dT = 1.5 * (1 - model.C_P * model.C_UR);
  float w_t = 1.5 * (1 + 0.5 * (UR0 / max(UR30, 1.0f)) + 0.3 * model.C_T);
  float S_temp = 0;
  if (fabs(dT1h) > theta_dT) {
    S_temp = (fabs(dT1h) - theta_dT) * w_t * (1 + model.C_T);
  }

  // Sub-score Turbulência Mecânica
  float S_turb = 0;
  if (dP1h < 0 && dT1h < 0) {
    S_turb = 2.0 * fabs(dP1h * dT1h) * (UR0 / max(UR30, 1.0f)) * (1 + model.C_H);
  }

  // Sub-score Frente de Rajada
  float theta_dUR = 3.0 * pow(UR30 / max(UR0, 1.0f), 1.5) * (1 + model.C_UR);
  float S_front = 0;
  if (dUR10m > theta_dUR) {
    S_front = 2.0 * ((dUR10m - theta_dUR) / max(theta_dUR, 0.1f)) * (1 - exp(-(P0 - 980) / max(sigma_P, 0.1f))) * model.C_total;
  }

  // Score Final de Curto Prazo
  model.S_short = min(100.0f, model.C_total * (S_pres + S_temp + S_turb + S_front));
  model.S_short = max(0.0f, model.S_short);
}

// ============================================================
// MÓDULO II: DETECTOR DE CHUVA ATIVA
// ============================================================
void calcRainDetector() {
  int n = min(history.count, HISTORY_SIZE);
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float UR_base = getBase(0, history.UR);
  float var_UR = getVar(history.UR, UR_base);
  float sigma_UR = sqrt(max(var_UR, 0.01f));
  float dUR10m = getDelta10m(history.UR);
  float dUR1h = getDelta1h(history.UR);
  float UR30 = model.UR_clim;

  // Variavel corrigida de umidade
  float tau_chuva_factor = 1.0 - exp(-model.tau_chuva / 3.0);
  float UR_corr = UR0 + model.C_UR * sigma_UR * tau_chuva_factor;

  // Threshold dinamico
  float mem_UR = 0;
  int k = min(6, history.count);
  for (int i = 0; i < k; i++) {
    int idx = (history.head - 1 - i + HISTORY_SIZE) % HISTORY_SIZE;
    mem_UR += history.UR[idx];
  }
  mem_UR /= max(k, 1);
  
  float theta_dUR = 3.0 * pow(UR30 / max(UR0, 1.0f), 1.5) * (1 + model.C_UR) * (mem_UR / max(UR30, 1.0f));
  float UR_crit = 85.0 - 0.5 * ((UR30 - 65.0) / 100.0) + model.C_UR * 2.0;
  float UR_sat = 95.0 * (1 + 0.2 * ((UR30 - 70.0) / 100.0)) * (1 + model.C_UR * (UR0 / max(UR30, 1.0f)));

  // Detector
  float dUR10m_corr = dUR10m + 0.3 * model.C_UR * getDelta10m(history.UR);
  float dUR1h_corr = dUR1h + 0.2 * model.C_UR * max(0.0f, dUR10m_corr - theta_dUR);
  float delta_UR_min = 2.0;

  bool cond1 = (dUR10m_corr > theta_dUR && UR_corr > UR_crit);
  bool cond2 = (UR_corr >= UR_sat && dUR1h_corr > delta_UR_min);
  bool cond3 = (UR_corr >= UR_sat && model.I_chuva);

  model.I_chuva = (cond1 || cond2 || cond3);

  // Atualiza contador de saturacao
  if (UR0 > UR_base) {
    model.tau_UR += 1.0f / 6.0f;
  } else {
    model.tau_UR = 0;
  }

  // tau chuva
  if (model.I_chuva) {
    model.tau_chuva += (1.0f / 6.0f) * (1 + 0.3 * ((UR0 - UR30) / max(UR30, 1.0f))) * (1 + model.C_UR) * (1 + model.C_H);
  } else {
    model.tau_chuva = 0;
  }
}

// ============================================================
// MÓDULO III: ESTIMADOR DE INTENSIDADE DE CHUVA
// ============================================================
void calcRainIntensity() {
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float UR30 = model.UR_clim;
  float R30 = model.R_clim;
  float P_base = getBase(0, history.P);
  float T_base = getBase(0, history.T);
  float var_P = getVar(history.P, P_base);
  float var_T = getVar(history.T, T_base);
  float sigma_P = sqrt(max(var_P, 0.01f));
  float sigma_T = sqrt(max(var_T, 0.01f));
  float dP1h = getDelta1h(history.P);
  float dT1h = getDelta1h(history.T);
  float dUR10m = getDelta10m(history.UR);

  // Parametros corrigidos
  float gamma_real = 2.5 * (1 + 0.3 * (R30 / 100.0)) * (1 + model.C_UR * (UR0 / max(UR30, 1.0f))) * (1 + model.C_P * (fabs(dP1h) / max(sigma_P, 0.1f)));
  float beta_real = 0.8 * pow(UR0 / max(UR30, 1.0f), 0.7) * (1 + model.C_H * (dUR10m / max(sigma_P, 0.1f))) * (1 + model.C_T * (dT1h / max(sigma_T, 0.1f)));
  
  float Rmax_base = 50.0;
  float Rmax_real = Rmax_base * (1 + model.C_P * model.C_UR * (fabs(dP1h) / max(sigma_P, 0.1f))) * (1 + model.C_T * (dT1h / max(sigma_T, 0.1f)));

  // Estimador final
  if (model.I_chuva) {
    float dUR1h_init = getDelta1h(history.UR);
    float intensidade = gamma_real * max(1.0f, dUR1h_init / 5.0f) * (1.0f + beta_real * model.tau_chuva);
    intensidade = min(Rmax_real, intensidade);
    intensidade *= (1 + model.E_R);
    model.R_est = max(0.0f, intensidade);
  } else {
    model.R_est = 0;
  }

  // Atualiza corretor de erro de intensidade
  float eta_R = 0.05;
  model.E_R += eta_R * (model.R_est - (model.I_chuva ? model.R_est * 0.8f : 0)) * exp(-model.tau_chuva / 10.0);
  model.E_R = constrain(model.E_R, -0.5, 0.5);
}

// ============================================================
// MÓDULO IV: PREVISÃO DE LONGO ALCANCE (8-12h)
// ============================================================
void calcLongTermPrediction() {
  float P0 = history.P[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float T0 = history.T[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float P_base = getBase(0, history.P);
  float T_base = getBase(0, history.T);
  float UR_base = getBase(0, history.UR);

  float var_P = getVar(history.P, P_base);
  float var_UR = getVar(history.UR, UR_base);
  float sigma_P = sqrt(max(var_P, 0.01f));
  float sigma_UR = sqrt(max(var_UR, 0.01f));

  float P30 = model.P_clim;
  float T30 = model.T_clim;
  float UR30 = model.UR_clim;
  float R30 = model.R_clim;

  // Umidade Acumulada com Memória
  float A_UR = min(1.0f, (model.tau_UR / (12.0 * (1 + 0.2 * ((UR30 - 65.0) / 100.0)))) * (1 + model.C2_long * (UR0 / max(UR30, 1.0f))));

  // Redução Amplitude Térmica
  float dtr = 0;
  int ndtr = min(144, history.count);
  if (ndtr > 0) {
    float tmax = -999, tmin = 999;
    for (int i = 0; i < ndtr; i++) {
      int idx = (history.head - 1 - i + HISTORY_SIZE) % HISTORY_SIZE;
      if (history.T[idx] > tmax) tmax = history.T[idx];
      if (history.T[idx] < tmin) tmin = history.T[idx];
    }
    dtr = tmax - tmin;
  }

  float dtr_base = dtr;
  if (history.count >= 144) {
    dtr_base = 0;
    for (int j = 0; j < 7; j++) {
      float dtr_j = 0;
      int start = (history.head - 1 - 144*j + HISTORY_SIZE) % HISTORY_SIZE;
      float tjmax = -999, tjmin = 999;
      for (int i = 0; i < 144; i++) {
        int idx = (start - i + HISTORY_SIZE) % HISTORY_SIZE;
        if (history.T[idx] > tjmax) tjmax = history.T[idx];
        if (history.T[idx] < tjmin) tjmin = history.T[idx];
      }
      dtr_j = tjmax - tjmin;
      dtr_base += dtr_j;
    }
    dtr_base /= 7.0;
  }

  float R_DTR = max(0.0f, 1.0f - (dtr / max(dtr_base, 0.1f)) * (T30 / max(T0, 0.1f)));

  // Índice de Anomalia Climatológica
  float C_cli = ((UR0 - UR30) / max(UR30, 1.0f)) * ((T0 - T30) / max(T30, 0.1f)) * (R30 / 100.0);

  // Componente Sinótico
  float C_sinotic = 0;
  int n_sin = min(3, history.count / 24);
  if (n_sin > 0) {
    for (int i = 0; i < n_sin; i++) {
      int idx = (history.head - 1 - 24 * i + HISTORY_SIZE) % HISTORY_SIZE;
      C_sinotic += ((history.P[idx] - P30) / max(sigma_P, 0.1f)) * ((history.UR[idx] - UR30) / max(sigma_UR, 0.1f));
    }
    C_sinotic /= n_sin;
    float W_t = 1.0 / (1.0 + exp(-12.0 * (P0 / max(sigma_P, 0.1f))));
    C_sinotic *= W_t;
  }

  // Score Final de Longo Alcance
  float theta_P = 1.0 * (P0 / max(P30, 1.0f)) * (1 + model.C1_long * model.C2_long);
  float m_P24 = getDelta1h(history.P); // simplificado: tendencia = dP1h
  
  float alpha = 10.0 * (1 + model.C1_long) * (1 + 0.5 * model.C4_long);
  float beta = 2.0 * (UR30 / 75.0) * (1 + model.C2_long * (UR30 / max(UR0, 1.0f)));
  float gamma = 5.0 * (1 + model.C3_long) * (1 + 0.3 * model.C4_long);
  float delta = 8.0 * (1 + model.C2_long * model.C3_long) * (1 + R30 / 150.0);
  float epsilon = 3.0 * (1 + model.C1_long * model.C2_long * model.C3_long);

  float C_total_long = (1 + model.C1_long) * (1 + model.C2_long) * (1 + model.C3_long) * (1 + model.C4_long);
  C_total_long = constrain(C_total_long, 0.01f, 10.0f);

  float termo_pressao = alpha * max(0.0f, -m_P24 - theta_P) * (1 + tanh(beta * A_UR));
  float termo_dtr = gamma * R_DTR;
  float termo_cli = delta * C_cli;
  float termo_sin = epsilon * C_sinotic;

  model.S_long = C_total_long * (termo_pressao + termo_dtr + termo_cli + termo_sin);
  model.S_long = constrain(model.S_long, 0, 100);

  // Atualiza pesos dinamicos (para ensemble)
  // (calculado no hybrid ensemble)
}

// ============================================================
// MÓDULO V: SISTEMA HÍBRIDO INTEGRADO
// ============================================================
void calcHybridEnsemble() {
  float UR0 = history.UR[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float P0 = history.P[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float P_base = getBase(0, history.P);
  float UR_base = getBase(0, history.UR);
  float P30 = model.P_clim;
  float UR30 = model.UR_clim;
  float var_P = getVar(history.P, P_base);
  float var_UR = getVar(history.UR, UR_base);
  float sigma_P = sqrt(max(var_P, 0.01f));
  float sigma_UR = sqrt(max(var_UR, 0.01f));

  // Ciclo Diurno
  unsigned long ms = millis();
  float hour_angle = 2 * PI * ((ms % 86400000UL) / 86400000.0f * 24.0f) / 24.0f;
  float C_diurnal = sin(hour_angle) * (1 + model.C3_long) * (UR0 / max(UR30, 1.0f));

  // Componente Sazonal
  float C_seasonal = 0;
  int n_season = min(30, history.count / 24);
  if (n_season > 0) {
    for (int i = 0; i < n_season; i++) {
      int idx = (history.head - 1 - 24 * i + HISTORY_SIZE) % HISTORY_SIZE;
      C_seasonal += ((history.UR[idx] - UR30) / max(sigma_UR, 0.1f)) * ((history.P[idx] - P30) / max(sigma_P, 0.1f));
    }
    C_seasonal = (C_seasonal / max(n_season, 1)) * model.C4_long;
  }

  // Persistência Aprimorada
  float dC_up = 2.5 * (1 + (UR0 - UR30) / max(UR30, 1.0f)) * (1 + model.C2_long);
  float dC_down = 1.0 * (UR30 / max(UR0, 1.0f)) * (1 - model.C2_long);
  
  if (model.S_short > 30 && UR0 > UR30) {
    model.C_persist = min(100.0f, model.C_persist + dC_up * model.C_ensemble);
  } else {
    model.C_persist = max(0.0f, model.C_persist - dC_down * model.C_ensemble);
  }

  // Corretor Ensemble
  float eta_ens = 0.02;
  float Y_obs = UR0; // observacao para correcao
  float Y_hat = (model.S_short + model.S_long) / 2.0f;
  model.C_ensemble += eta_ens * ((Y_obs - Y_hat) / max(sigma_UR, 0.1f)) * (1 - model.C_ensemble);
  model.C_ensemble = constrain(model.C_ensemble, 0.1f, 3.0f);

  // Pesos Dinâmicos
  float w[6];
  float w_sum = 0;
  float C_long[4] = {model.C1_long, model.C2_long, model.C3_long, model.C4_long};
  for (int i = 0; i < 6; i++) {
    float c_val = (i < 4) ? C_long[i] : ((i == 4) ? model.C3_long : model.C4_long);
    w[i] = exp(c_val * (UR0 / max(UR30, 1.0f)));
    w_sum += w[i];
  }
  if (w_sum > 0) {
    for (int i = 0; i < 6; i++) w[i] /= w_sum;
  } else {
    for (int i = 0; i < 6; i++) w[i] = 1.0 / 6.0;
  }

  // Score Final Consolidado
  float M1 = model.S_short;
  float M2 = model.I_chuva ? model.R_est : 0;
  float M3 = model.S_long;
  float M4 = model.C_persist;

  float score = w[0]*M1 + w[1]*M2 + w[2]*M3 + w[3]*M4 + w[4]*C_diurnal + w[5]*C_seasonal;
  model.S_total = min(100.0f, model.C_ensemble * score);
  model.S_total = max(0.0f, model.S_total);
}

// ============================================================
// VENTO INDIRETO (equação baseada em gradiente de pressão)
// ============================================================
void calcWindEstimation() {
  if (history.count < 2) {
    model.wind_speed = 0;
    return;
  }

  float P0 = history.P[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float P_base = getBase(0, history.P);
  float var_P = getVar(history.P, P_base);
  float sigma_P = sqrt(max(var_P, 0.01f));

  float dP1h = getDelta1h(history.P);
  float dP10m = getDelta10m(history.P);
  
  // Vento estimado pela taxa de variação de pressão
  // V = k * |dP/dt| / sigma_P + correcao adaptativa
  float pressao_tendencia = fabs(dP1h);
  float vento_base = WIND_K * pressao_tendencia / max(sigma_P, 0.01f);
  
  // Componente de turbulencia (flutuacao rapida)
  float turbulencia = fabs(dP10m) * 2.0;
  
  // Correcao por temperatura (instabilidade)
  float T0 = history.T[(history.head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  float T_base = getBase(0, history.T);
  float instabilidade = fabs(T0 - T_base) * 0.3;

  model.wind_speed = vento_base + turbulencia + instabilidade;
  model.wind_speed = max(0.0f, model.wind_speed);
  
  // Aplica corretor adaptativo
  model.wind_speed *= (1 + 0.3 * model.C_H);
}

// ============================================================
// PLUVIOMETRIA INDIRETA
// ============================================================
void calcPluviometric() {
  // Acumulo diario baseado no estimador de intensidade
  if (model.I_chuva && model.R_est > 0.1) {
    // Cada passo do modelo = 10 min, entao R_est (mm/h) * (10/60) h = incremento
    float incremento = model.R_est * (10.0 / 60.0);
    model.rain_accum_today += incremento;
  }
  
  // Inicializa reset se necessario
  if (model.last_rain_reset == 0) {
    model.last_rain_reset = millis();
  }
}

// ============================================================
// MODELOS ALTERNATIVOS DE PREVISAO DE CHUVA
// ============================================================

// --- Modelo 1: Threshold Classico (regras meteorologicas) ---
float calcRainThreshold() {
  if (history.count < 1 || fast.count < 2) return 0;
  float ur = lastUR;
  float dP_10m = getDelta10m(history.P);
  float dP_1h = getDelta1h(history.P);
  float dUR_fast = alt.dUR_60s;
  float dP_fast = alt.dP_60s;
  float score = 0;
  if (ur > 85 && dP_fast < -0.05) score += 40;
  if (ur > 80 && dP_1h < -1.5) score += 30;
  if (ur > 70 && dUR_fast > 3) score += 20;
  if (ur > 90) score += 15;
  if (dP_1h < -3) score += 10;
  return min(99.0f, score);
}

// --- Modelo 2: Regressao Linear Simplificada ---
float calcRainLinear() {
  if (history.count < 2 || fast.count < 2) return 0;
  float ur = lastUR;
  float dP = -alt.dP_60s;
  float dT = -alt.dT_60s;
  float dUR = alt.dUR_60s;
  float w1 = 0.5f * max(0.0f, ur - 50) / 50.0f;
  float w2 = 0.2f * min(1.0f, max(0.0f, dP * 10)) / 10.0f;
  float w3 = 0.1f * min(1.0f, max(0.0f, dT * 10)) / 10.0f;
  float w4 = 0.1f * min(1.0f, max(0.0f, dUR) / 5.0f);
  float w5 = 0.1f * min(1.0f, max(0.0f, ur - 80) / 15.0f);
  return min(99.0f, (w1 + w2 + w3 + w4 + w5) * 100.0f);
}

// --- Modelo 3: Exponencial por Saturacao ---
float calcRainExp() {
  if (history.count < 2 || fast.count < 2) return 0;
  float ur = lastUR;
  float dP_30s = alt.dP_30s;
  float dUR_30s = alt.dUR_30s;
  float ur_exc = max(0.0f, ur - 75);
  float dp_neg = max(0.0f, -dP_30s * 3);
  float dur_pos = max(0.0f, dUR_30s);
  float arg = 0.5f * ur_exc * dp_neg + 0.3f * ur_exc * dur_pos;
  float prob = 1.0f - exp(-arg);
  return min(99.0f, prob * 100.0f);
}

// --- Modelo 4: Logica Fuzzy ---
float calcRainFuzzy() {
  if (history.count < 2 || fast.count < 2) return 0;
  float ur = lastUR;
  float dP = alt.dP_60s;
  float dT = alt.dT_60s;
  float ur_alto = max(0.0f, min(1.0f, (ur - 70) / 15.0f));
  float dp_neg = max(0.0f, min(1.0f, (-dP * 10) / 2.0f));
  float dt_neg = max(0.0f, min(1.0f, (-dT * 10) / 2.0f));
  float r1 = min(ur_alto, dp_neg);
  float r2 = min(ur_alto, dt_neg);
  float r3 = min(ur_alto, min(dp_neg, dt_neg));
  float r4 = ur_alto * 0.5f;
  float num = r1*75 + r2*60 + r3*90 + r4*40;
  float den = r1 + r2 + r3 + r4 + 0.001f;
  return min(99.0f, num / den);
}

// ============================================================
// MODELOS ALTERNATIVOS DE VENTO
// ============================================================

// --- Modelo 1: Bernoulli Simplificado ---
float calcWindBernoulli() {
  if (fast.count < 6) return 0;
  float dp_pa = fabs(alt.dP_60s) * 100.0f;
  float v = 0.5f * sqrt(dp_pa);
  return v;
}

// --- Modelo 2: Gradiente de Pressao / Densidade ---
float calcWindGradient() {
  if (fast.count < 6) return 0;
  float P_pa = lastP * 100.0f;
  float T_k = lastT + 273.15f;
  float R = 287.058f;
  float rho = P_pa / (R * T_k);
  float grad = fabs(alt.dP_60s) * 100.0f / 60.0f;
  float v = 2.0f * sqrt(grad / max(rho, 0.01f));
  return v;
}

// --- Modelo 3: Estatistico (multivariavel) ---
float calcWindStatistical() {
  if (fast.count < 6) return 0;
  float v = 2.0f * fabs(alt.dP_60s) + 0.5f * fabs(alt.dUR_60s) + 0.2f;
  return max(0.0f, v);
}

// ============================================================
// BUFFER DE ALTA FREQUENCIA (1 leitura/segundo)
// ============================================================
void addHFBuffer(float p, float t, float ur) {
  hf.P[hf.head] = p;
  hf.T[hf.head] = t;
  hf.UR[hf.head] = ur;
  hf.sum_P += p; hf.sum_T += t; hf.sum_UR += ur;
  hf.head = (hf.head + 1) % HF_SIZE;
  if (hf.count < HF_SIZE) hf.count++;
  // Atualiza ultimas leituras para display
  lastP = p; lastT = t; lastUR = ur;
}

// ============================================================
// PROCESSA BUFFER HF: media a cada 10s -> fast history
// ============================================================
void processHFBuffer() {
  if (hf.count < 1) return;
  int n = min(hf.count, HF_SIZE);
  float p = hf.sum_P / n;
  float t = hf.sum_T / n;
  float ur = hf.sum_UR / n;
  // Limpa acumuladores
  hf.sum_P = 0; hf.sum_T = 0; hf.sum_UR = 0;
  hf.count = 0; hf.head = 0;
  // Adiciona ao historico rapido (10s)
  addFastHistory(p, t, ur);
}

// ============================================================
// HISTORICO RAPIDO (medias de 10s, 60 entradas = 10 min)
// ============================================================
void addFastHistory(float p, float t, float ur) {
  fast.P[fast.head] = p;
  fast.T[fast.head] = t;
  fast.UR[fast.head] = ur;
  fast.head = (fast.head + 1) % FAST_HIST_SIZE;
  if (fast.count < FAST_HIST_SIZE) fast.count++;
}

// ============================================================
// DELTA NO HISTORICO RAPIDO (para calculo de variacao fina)
// ============================================================
float getFastDelta(float* buf, int steps) {
  if (fast.count < steps + 1) return 0;
  int newest = (fast.head - 1 + FAST_HIST_SIZE) % FAST_HIST_SIZE;
  int older = (fast.head - 1 - steps + FAST_HIST_SIZE) % FAST_HIST_SIZE;
  return buf[newest] - buf[older];
}

// ============================================================
// CALCULA TODOS OS MODELOS ALTERNATIVOS
// ============================================================
void calcAltRainModels() {
  alt.rain_threshold = calcRainThreshold();
  alt.rain_linear = calcRainLinear();
  alt.rain_exp = calcRainExp();
  alt.rain_fuzzy = calcRainFuzzy();
  // Deltas finos
  alt.dP_10s = getFastDelta(fast.P, 1);  // 10s
  alt.dT_10s = getFastDelta(fast.T, 1);
  alt.dUR_10s = getFastDelta(fast.UR, 1);
  alt.dP_30s = getFastDelta(fast.P, 3);  // 30s
  alt.dT_30s = getFastDelta(fast.T, 3);
  alt.dUR_30s = getFastDelta(fast.UR, 3);
  alt.dP_60s = getFastDelta(fast.P, 6);  // 60s
  alt.dT_60s = getFastDelta(fast.T, 6);
  alt.dUR_60s = getFastDelta(fast.UR, 6);
}

void calcAltWindModels() {
  alt.wind_bernoulli = calcWindBernoulli();
  alt.wind_gradient = calcWindGradient();
  alt.wind_statistical = calcWindStatistical();
}

// ============================================================
// TABELA DE DADOS PARA ANALISE (buffer circular na RAM)
// ============================================================
void addDataTableEntry() {
  int i = data_table_head;
  data_table[i].time = millis();
  data_table[i].P = lastP;
  data_table[i].T = lastT;
  data_table[i].UR = lastUR;
  data_table[i].S_main = model.S_total;
  data_table[i].S_thresh = alt.rain_threshold;
  data_table[i].S_linear = alt.rain_linear;
  data_table[i].S_exp = alt.rain_exp;
  data_table[i].S_fuzzy = alt.rain_fuzzy;
  data_table[i].W_main = model.wind_speed;
  data_table[i].W_bern = alt.wind_bernoulli;
  data_table[i].W_grad = alt.wind_gradient;
  data_table[i].W_stat = alt.wind_statistical;
  data_table[i].rain_now = model.I_chuva;
  data_table[i].rain_intensity = model.R_est;
  data_table[i].idx = data_table_count;
  data_table_head = (data_table_head + 1) % TABLE_SIZE;
  if (data_table_count < TABLE_SIZE) data_table_count++;
  else data_table_count = TABLE_SIZE;
}

// ============================================================
// ESTADO DO MODELO - Salvar/Carregar (NVS Preferences)
// ============================================================
void saveModelState() {
  prefs.begin("model", false);
  SavedState s;
  s.count = min(history.count, SAVED_HISTORY);
  s.head = history.head;
  for (int i = 0; i < s.count; i++) {
    int idx = (history.head - s.count + i + HISTORY_SIZE) % HISTORY_SIZE;
    s.P[i] = history.P[idx];
    s.T[i] = history.T[idx];
    s.UR[i] = history.UR[idx];
  }
  s.C_P = model.C_P; s.C_UR = model.C_UR; s.C_T = model.C_T; s.C_H = model.C_H;
  s.C_total = model.C_total;
  s.C1_long = model.C1_long; s.C2_long = model.C2_long;
  s.C3_long = model.C3_long; s.C4_long = model.C4_long;
  s.C_ensemble = model.C_ensemble; s.C_persist = model.C_persist;
  s.E_R = model.E_R;
  s.tau_UR = model.tau_UR; s.tau_chuva = model.tau_chuva;
  s.rain_accum_today = model.rain_accum_today; s.last_rain_reset = model.last_rain_reset;
  s.sum_count = model.sum_count;
  s.sum_P = model.sum_P; s.sum_T = model.sum_T; s.sum_UR = model.sum_UR;
  s.sum_P2 = model.sum_P2; s.sum_T2 = model.sum_T2; s.sum_UR2 = model.sum_UR2;
  prefs.putBytes("state", &s, sizeof(s));

  // Bloco 2: amostras mais antigas (antes das 40 mais recentes)
  if (history.count > SAVED_HISTORY) {
    SavedState2 s2;
    int n2 = min(history.count - SAVED_HISTORY, SAVED_HISTORY);
    s2.count = n2;
    int oldest = (history.head - history.count + HISTORY_SIZE) % HISTORY_SIZE;
    for (int i = 0; i < n2; i++) {
      int idx = (oldest + i + HISTORY_SIZE) % HISTORY_SIZE;
      s2.P[i] = history.P[idx];
      s2.T[i] = history.T[idx];
      s2.UR[i] = history.UR[idx];
    }
    prefs.putBytes("state2", &s2, sizeof(s2));
  } else {
    prefs.remove("state2");
  }

  prefs.putULong64("savedAt", millis());
  prefs.end();
  Serial.println("[SAVE] Estado do modelo salvo na NVS");
}

void loadModelState() {
  prefs.begin("model", true);
  size_t sz = prefs.getBytesLength("state");
  if (sz == sizeof(SavedState)) {
    SavedState s;
    if (prefs.getBytes("state", &s, sizeof(s)) == sizeof(s)) {
      size_t sz2 = prefs.getBytesLength("state2");
      bool hasState2 = (sz2 == sizeof(SavedState2));

      if (hasState2) {
        SavedState2 s2;
        prefs.getBytes("state2", &s2, sizeof(s2));
        int nTotal = s2.count + s.count;
        history.count = nTotal;
        history.head = s.head;
        for (int i = 0; i < s2.count; i++) {
          int idx = (history.head - nTotal + i + HISTORY_SIZE) % HISTORY_SIZE;
          history.P[idx] = s2.P[i];
          history.T[idx] = s2.T[i];
          history.UR[idx] = s2.UR[i];
        }
        for (int i = 0; i < s.count; i++) {
          int idx = (history.head - s.count + i + HISTORY_SIZE) % HISTORY_SIZE;
          history.P[idx] = s.P[i];
          history.T[idx] = s.T[i];
          history.UR[idx] = s.UR[i];
        }
        Serial.printf("[LOAD] Restaurado: %d antigas + %d recentes = %d total\n", s2.count, s.count, nTotal);
      } else {
        int n = s.count;
        history.count = n;
        history.head = s.head;
        for (int i = 0; i < n; i++) {
          int idx = (history.head - n + i + HISTORY_SIZE) % HISTORY_SIZE;
          history.P[idx] = s.P[i];
          history.T[idx] = s.T[i];
          history.UR[idx] = s.UR[i];
        }
      }

      model.C_P = s.C_P; model.C_UR = s.C_UR; model.C_T = s.C_T; model.C_H = s.C_H;
      model.C_total = s.C_total;
      model.C1_long = s.C1_long; model.C2_long = s.C2_long;
      model.C3_long = s.C3_long; model.C4_long = s.C4_long;
      model.C_ensemble = s.C_ensemble; model.C_persist = s.C_persist;
      model.E_R = s.E_R;
      model.start_time = millis();
      model.tau_UR = s.tau_UR; model.tau_chuva = s.tau_chuva;
      model.rain_accum_today = s.rain_accum_today;
      model.last_rain_reset = millis();
      model.sum_count = s.sum_count;
      model.sum_P = s.sum_P; model.sum_T = s.sum_T; model.sum_UR = s.sum_UR;
      model.sum_P2 = s.sum_P2; model.sum_T2 = s.sum_T2; model.sum_UR2 = s.sum_UR2;
      Serial.println("[LOAD] Estado do modelo restaurado da NVS");
    }
  } else {
    Serial.println("[LOAD] Nenhum estado salvo encontrado");
  }
  prefs.end();
}

bool hasSavedState() {
  prefs.begin("model", true);
  size_t sz = prefs.getBytesLength("state");
  prefs.end();
  return sz == sizeof(SavedState);
}

// ============================================================
// TABELA DE DADOS - Salvar/Carregar (NVS Preferences)
// ============================================================
#define NVS_TABLE_MAX 60

void saveTableToNvs() {
  prefs.begin("dtbl", false);
  int n = min(data_table_count, NVS_TABLE_MAX);
  prefs.putShort("n", n);
  if (n > 0) {
    byte buf[NVS_TABLE_MAX * sizeof(DataTableEntry)];
    for (int i = 0; i < n; i++) {
      int idx = (data_table_head - n + i + TABLE_SIZE) % TABLE_SIZE;
      memcpy(buf + i * sizeof(DataTableEntry), &data_table[idx], sizeof(DataTableEntry));
    }
    prefs.putBytes("data", buf, n * sizeof(DataTableEntry));
  }
  prefs.end();
}

void loadTableFromNvs() {
  prefs.begin("dtbl", true);
  int n = prefs.getShort("n", 0);
  if (n > 0 && n <= NVS_TABLE_MAX) {
    size_t sz = prefs.getBytesLength("data");
    if (sz == (size_t)n * sizeof(DataTableEntry)) {
      byte buf[NVS_TABLE_MAX * sizeof(DataTableEntry)];
      prefs.getBytes("data", buf, sz);
      data_table_head = 0;
      data_table_count = 0;
      for (int i = 0; i < n; i++) {
        memcpy(&data_table[i], buf + i * sizeof(DataTableEntry), sizeof(DataTableEntry));
        data_table_count++;
      }
      data_table_head = n % TABLE_SIZE;
      Serial.printf("[LOAD] Tabela carregada: %d entradas\n", n);
    }
  } else {
    Serial.println("[LOAD] Nenhuma tabela salva");
  }
  prefs.end();
}

void clearTableFromNvs() {
  prefs.begin("dtbl", false);
  prefs.remove("data");
  prefs.remove("n");
  prefs.end();
  data_table_count = 0;
  data_table_head = 0;
  Serial.println("[CLEAR] Tabela de dados apagada");
}

// ============================================================
// THINGSPEAK - Config NVS
// ============================================================
void loadThingSpeakConfig() {
  prefs.begin("tspeak", true);
  ts_config.write_key = prefs.getString("wkey", "9R43U2K63NBNSOQU");
  ts_config.read_key = prefs.getString("rkey", "FI880VTPER474GDI");
  ts_config.channel_id = prefs.getULong("cid", 3412475);
  ts_config.enabled = prefs.getBool("en", true);
  prefs.end();
  Serial.printf("[TS] Config carregada: CH=%lu, enabled=%d\n", ts_config.channel_id, ts_config.enabled);
}

void saveThingSpeakConfig() {
  prefs.begin("tspeak", false);
  prefs.putString("wkey", ts_config.write_key);
  prefs.putString("rkey", ts_config.read_key);
  prefs.putULong("cid", ts_config.channel_id);
  prefs.putBool("en", ts_config.enabled);
  prefs.end();
  Serial.println("[TS] Config salva");
}

// ============================================================
// THINGSPEAK - Envio dos 8 fields a cada 1 minuto
// ============================================================
void sendToThingSpeak() {
  if (!ts_config.enabled || ts_config.write_key.length() < 10) return;

  float cf = min(1.0f, (float)history.count / 144.0f);
  float pred3h = model.S_total * (0.6f + 0.4f * (model.calibrated ? 1.0f : 0.3f));
  float pred6h = model.S_long * (0.5f + 0.5f * (model.calibrated ? 1.0f : 0.2f));

  String body = "api_key=" + ts_config.write_key;
  body += "&field1=" + String(model.I_chuva ? 1 : 0);
  body += "&field2=" + String(model.rain_accum_today, 1);
  body += "&field3=" + String((int)round(pred3h));
  body += "&field4=" + String((int)round(pred6h));
  body += "&field5=" + String((int)round(alt.rain_threshold * (0.6f + 0.4f * cf)));
  body += "&field6=" + String((int)round(alt.rain_threshold * (0.7f + 0.3f * cf)));
  body += "&field7=" + String((int)round(alt.rain_linear * (0.6f + 0.4f * cf)));
  body += "&field8=" + String((int)round(alt.rain_linear * (0.7f + 0.3f * cf)));

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(15000);
  if (http.begin(client, "https://api.thingspeak.com/update.json")) {
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    int code = http.POST(body);
    Serial.printf("[TS] HTTP %d\n", code);
    http.end();
  }
}

// ============================================================
// DADOS CLIMATOLÓGICOS (30 anos) - Preferences NVS
// ============================================================
void initClimatologicalData() {
  // Defaults: Natal, RN - Normais Climatologicas 1991-2020 (INMET / Climate-Data.org)
  // Indices: 0=Jan, 11=Dec
  float default_P[12]  = {1011, 1011, 1011, 1012, 1013, 1014, 1014, 1014, 1013, 1012, 1011, 1011};
  float default_T[12]  = {27.7, 27.9, 27.9, 27.6, 27.0, 26.1, 25.5, 25.5, 26.0, 26.8, 27.3, 27.7};
  float default_UR[12] = {77, 78, 79, 82, 82, 82, 81, 77, 77, 75, 76, 77};
  float default_R[12]  = {86, 110, 155, 188, 155, 162, 141, 64, 40, 35, 37, 50};

  prefs.begin("climate", false);
  
  bool hasData = prefs.getBool("hasData", false);
  if (!hasData) {
    for (int m = 0; m < 12; m++) {
      char key[16];
      snprintf(key, sizeof(key), "P%d", m); prefs.putFloat(key, default_P[m]);
      snprintf(key, sizeof(key), "T%d", m); prefs.putFloat(key, default_T[m]);
      snprintf(key, sizeof(key), "U%d", m); prefs.putFloat(key, default_UR[m]);
      snprintf(key, sizeof(key), "R%d", m); prefs.putFloat(key, default_R[m]);
    }
    prefs.putBool("hasData", true);
  }
  
  prefs.end();
}

void loadClimatologicalData() {
  prefs.begin("climate", false);
  
  int m = model.current_month;
  char key[16];
  snprintf(key, sizeof(key), "P%d", m); model.P_clim = prefs.getFloat(key, 1013);
  snprintf(key, sizeof(key), "T%d", m); model.T_clim = prefs.getFloat(key, 20);
  snprintf(key, sizeof(key), "U%d", m); model.UR_clim = prefs.getFloat(key, 75);
  snprintf(key, sizeof(key), "R%d", m); model.R_clim = prefs.getFloat(key, 100);
  
  prefs.end();
}

void saveClimatologicalData() {
  // Salva via HTTP handler
}

// ============================================================
// WEB SERVER - Página Principal
// ============================================================
void handleRoot() {
  bool apMode = (WiFi.getMode() == WIFI_AP);
  String html = generateHTML();
  if (apMode) {
    html.replace("</title>", "</title><meta http-equiv=\"refresh\" content=\"30\">");
    html.replace("CALIBRANDO:", "MODO AP - SEM INTERNET - CALIBRANDO:");
    html.replace("Dados Climatol&oacute;gicos", "Dados Climatol&oacute;gicos");
    html.replace("Configurar WiFi</a>", "CONFIGURAR REDE</a>");
  }
  server.send(200, "text/html", html);
}

void handleData() {
  float P0 = lastP;
  float T0 = lastT;
  float UR0 = lastUR;

  // Tempo desde inicio em minutos
  unsigned long elapsed_min = (millis() - model.start_time) / 60000;
  bool calib = model.calibrated;

  // Previsoes em diferentes horizontes
  float pred3h = model.S_total * (0.6 + 0.4 * (model.calibrated ? 1.0 : 0.3));
  float pred6h = model.S_long * (0.5 + 0.5 * (model.calibrated ? 1.0 : 0.2));
  float pred8h = model.S_long * 0.8;
  float pred10h = model.S_long * 0.6;
  float pred12h = model.S_long * 0.4;

  // Pluviometria acumulada
  float pluv_3h = model.I_chuva ? model.R_est * 3 : 0;
  float pluv_6h = model.I_chuva ? model.R_est * 6 : 0;
  float pluv_12h = model.I_chuva ? model.R_est * 12 : 0;

  // Vento
  float vento = model.wind_speed;

  // Direcao do vento (estimada pela tendencia de pressao)
  float dP1h = getDelta1h(history.P);
  int wind_dir;
  if (fabs(dP1h) < 0.3) wind_dir = 0;
  else if (dP1h < 0) wind_dir = 180; // vento sul (ciclone)
  else wind_dir = 0; // vento norte (anticiclone)
  
  // Direcao refinada por umidade
  if (UR0 > 80 && dP1h < 0) wind_dir = 225; // SW
  else if (UR0 > 80) wind_dir = 135; // SE
  else if (dP1h < 0) wind_dir = 180; // S

  String json = "{";
  json += "\"temp\":" + String(T0, 1) + ",";
  json += "\"pressure\":" + String(P0, 1) + ",";
  json += "\"humidity\":" + String(UR0, 1) + ",";
  json += "\"calibrated\":" + String(calib ? "true" : "false") + ",";
  json += "\"calib_min\":" + String(max(0, (int)(10 - elapsed_min))) + ",";
  json += "\"rain_now\":" + String(model.I_chuva ? "true" : "false") + ",";
  json += "\"rain_intensity\":" + String(model.R_est, 1) + ",";
  json += "\"rain_total_today\":" + String(model.rain_accum_today, 1) + ",";
  json += "\"wind_speed\":" + String(vento, 1) + ",";
  json += "\"wind_dir\":" + String(wind_dir) + ",";
  json += "\"pred_3h\":" + String(pred3h, 0) + ",";
  json += "\"pred_6h\":" + String(pred6h, 0) + ",";
  json += "\"pred_8h\":" + String(pred8h, 0) + ",";
  json += "\"pred_10h\":" + String(pred10h, 0) + ",";
  json += "\"pred_12h\":" + String(pred12h, 0) + ",";
  json += "\"pluv_3h\":" + String(pluv_3h, 1) + ",";
  json += "\"pluv_6h\":" + String(pluv_6h, 1) + ",";
  json += "\"pluv_12h\":" + String(pluv_12h, 1) + ",";
  json += "\"score_short\":" + String(model.S_short, 0) + ",";
  json += "\"score_long\":" + String(model.S_long, 0) + ",";
  json += "\"score_total\":" + String(model.S_total, 0) + ",";
  json += "\"samples\":" + String(history.count) + ",";
  json += "\"c_total\":" + String(model.C_total, 2) + ",";
  json += "\"c_ensemble\":" + String(model.C_ensemble, 2) + ",";
  // Tempo ate proxima amostra do modelo
  unsigned long elapsedSinceLast = (millis() - lastModelRun) / 1000;
  int nextSample = (elapsedSinceLast < MODEL_INTERVAL_S) ? (MODEL_INTERVAL_S - (int)elapsedSinceLast) : 0;
  json += "\"next_sample_s\":" + String(nextSample) + ",";
  // Quantos dados salvos na NVS
  json += "\"saved_samples\":" + String(hasSavedState() ? min(history.count, SAVED_HISTORY * 2) : 0) + ",";

  // Modelos alternativos de chuva
  json += "\"alt_threshold\":" + String(alt.rain_threshold, 0) + ",";
  json += "\"alt_linear\":" + String(alt.rain_linear, 0) + ",";
  json += "\"alt_exp\":" + String(alt.rain_exp, 0) + ",";
  json += "\"alt_fuzzy\":" + String(alt.rain_fuzzy, 0) + ",";

  // Modelos alternativos de vento
  json += "\"wind_bernoulli\":" + String(alt.wind_bernoulli, 1) + ",";
  json += "\"wind_gradient\":" + String(alt.wind_gradient, 1) + ",";
  json += "\"wind_statistical\":" + String(alt.wind_statistical, 1) + ",";

  // Dados do buffer rapido (1s)
  json += "\"dP_10s\":" + String(alt.dP_10s, 3) + ",";
  json += "\"dT_10s\":" + String(alt.dT_10s, 3) + ",";
  json += "\"dUR_10s\":" + String(alt.dUR_10s, 2) + ",";
  json += "\"dP_30s\":" + String(alt.dP_30s, 3) + ",";
  json += "\"dT_30s\":" + String(alt.dT_30s, 3) + ",";
  json += "\"dUR_30s\":" + String(alt.dUR_30s, 2) + ",";
  json += "\"dP_60s\":" + String(alt.dP_60s, 3) + ",";
  json += "\"dT_60s\":" + String(alt.dT_60s, 3) + ",";
  json += "\"dUR_60s\":" + String(alt.dUR_60s, 2) + ",";

  // Status
  json += "\"hf_count\":" + String(hf.count) + ",";
  json += "\"fast_count\":" + String(fast.count) + ",";
  json += "\"table_count\":" + String(data_table_count) + ",";
  // Fator de calibracao para modelos alternativos (0..1)
  float calib_factor = min(1.0f, (float)history.count / 144.0f);
  json += "\"calib_factor\":" + String(calib_factor, 3);
  json += "}";

  server.send(200, "application/json", json);
}

void handleTable() {
  // Retorna a tabela de dados como JSON
  String json = "{\"rows\":[";
  int n = data_table_count;
  int start = 0;
  int entries = min(n, TABLE_SIZE);
  int idx = data_table_head;
  for (int i = 0; i < entries; i++) {
    int ri = (data_table_head - entries + i + TABLE_SIZE) % TABLE_SIZE;
    if (i > 0) json += ",";
    json += "{";
    json += "\"i\":" + String(data_table[ri].idx) + ",";
    json += "\"t\":" + String(data_table[ri].time / 1000) + ",";
    json += "\"P\":" + String(data_table[ri].P, 1) + ",";
    json += "\"T\":" + String(data_table[ri].T, 1) + ",";
    json += "\"U\":" + String(data_table[ri].UR, 0) + ",";
    json += "\"Sm\":" + String(data_table[ri].S_main, 0) + ",";
    json += "\"St\":" + String(data_table[ri].S_thresh, 0) + ",";
    json += "\"Sl\":" + String(data_table[ri].S_linear, 0) + ",";
    json += "\"Se\":" + String(data_table[ri].S_exp, 0) + ",";
    json += "\"Sf\":" + String(data_table[ri].S_fuzzy, 0) + ",";
    json += "\"Wm\":" + String(data_table[ri].W_main, 1) + ",";
    json += "\"Wb\":" + String(data_table[ri].W_bern, 1) + ",";
    json += "\"Wg\":" + String(data_table[ri].W_grad, 1) + ",";
    json += "\"Ws\":" + String(data_table[ri].W_stat, 1) + ",";
    json += "\"Rn\":" + String(data_table[ri].rain_now ? 1 : 0) + ",";
    json += "\"Ri\":" + String(data_table[ri].rain_intensity, 1);
    json += "}";
  }
  json += "],\"total\":" + String(n) + "}";
  server.send(200, "application/json", json);
}

void handleClearTable() {
  clearTableFromNvs();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleThingSpeak() {
  String html = R"rawliteral(
<!DOCTYPE html><html lang="pt-BR"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>ThingSpeak Config</title>
<style>
body{font-family:sans-serif;background:#0a0a1a;color:#e0e0e0;display:flex;align-items:center;justify-content:center;min-height:100vh;margin:0;padding:16px}
.card{background:rgba(255,255,255,0.05);backdrop-filter:blur(10px);border:1px solid rgba(255,255,255,0.1);border-radius:16px;padding:24px;max-width:450px;width:100%}
h1{font-size:1.2em;font-weight:300;background:linear-gradient(90deg,#00d2ff,#3a7bd5);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:4px}
.sub{font-size:0.75em;color:#666;margin-bottom:16px}
label{display:block;font-size:0.8em;color:#888;margin-bottom:2px;margin-top:10px}
input{width:100%;padding:8px 10px;background:rgba(255,255,255,0.05);border:1px solid rgba(255,255,255,0.15);border-radius:6px;color:#e0e0e0;font-size:0.9em;box-sizing:border-box}
input:focus{outline:none;border-color:#00d2ff}
.btn{background:linear-gradient(135deg,#00d2ff,#3a7bd5);border:none;color:#fff;padding:10px;border-radius:6px;font-size:0.9em;cursor:pointer;width:100%;margin-top:16px}
.btn:hover{opacity:0.85}
.msg{color:#00e676;font-size:0.8em;margin-top:8px}
</style></head><body>
<div class="card">
<h1>&#127760; ThingSpeak</h1>
<div class="sub">Configuracao do canal ThingSpeak para envio de dados.</div>
<form action="/savets" method="POST">
<label>Channel ID</label>
<input type="number" id="cid" name="cid" value=")"rawliteral" + String(ts_config.channel_id) + R"rawliteral(">
<label>Write API Key</label>
<input type="text" id="wkey" name="wkey" value=")"rawliteral" + ts_config.write_key + R"rawliteral(">
<label>Read API Key</label>
<input type="text" id="rkey" name="rkey" value=")"rawliteral" + ts_config.read_key + R"rawliteral(">
<label style="margin-top:12px;display:flex;align-items:center;gap:8px;">
  <input type="checkbox" id="en" name="en" value="1" style="width:auto;" )"rawliteral" + String(ts_config.enabled ? "checked" : "") + R"rawliteral(">
  <span>Habilitar envio</span>
</label>
<button class="btn" type="submit">Salvar</button>
</form>
<div class="msg" id="msg"></div>
<a href="/" style="display:block;text-align:center;color:#555;font-size:0.75em;margin-top:12px;">Voltar</a>
</div>
<script>if(location.search.includes('ok'))document.getElementById('msg').textContent='Configuracao salva!';</script>
</body></html>
)rawliteral";
  server.send(200, "text/html", html);
}

void handleSaveThingSpeak() {
  if (server.hasArg("cid")) ts_config.channel_id = server.arg("cid").toInt();
  if (server.hasArg("wkey")) ts_config.write_key = server.arg("wkey");
  if (server.hasArg("rkey")) ts_config.read_key = server.arg("rkey");
  ts_config.enabled = server.hasArg("en");
  saveThingSpeakConfig();
  server.sendHeader("Location", "/thingspeak?ok");
  server.send(303);
}

void handleSaveClimate() {
  if (!server.hasArg("month")) {
    server.send(400, "text/plain", "Missing month");
    return;
  }
  
  int month = server.arg("month").toInt();
  if (month < 0 || month > 11) { server.send(400, "text/plain", "Invalid month"); return; }

  prefs.begin("climate", false);
  
  if (server.hasArg("P")) { 
    float v = server.arg("P").toFloat();
    char k[16]; snprintf(k, sizeof(k), "P%d", month); prefs.putFloat(k, v);
  }
  if (server.hasArg("T")) { 
    float v = server.arg("T").toFloat();
    char k[16]; snprintf(k, sizeof(k), "T%d", month); prefs.putFloat(k, v);
  }
  if (server.hasArg("U")) { 
    float v = server.arg("U").toFloat();
    char k[16]; snprintf(k, sizeof(k), "U%d", month); prefs.putFloat(k, v);
  }
  if (server.hasArg("R")) { 
    float v = server.arg("R").toFloat();
    char k[16]; snprintf(k, sizeof(k), "R%d", month); prefs.putFloat(k, v);
  }

  prefs.end();
  
  // Recarrega dados do mes atual
  loadClimatologicalData();
  
  server.send(200, "text/plain", "OK");
}

// ============================================================
// WEB - Get Climate Data (JSON)
// ============================================================
void handleClimate() {
  prefs.begin("climate", true); // readonly
  String json = "[";
  for (int m = 0; m < 12; m++) {
    char k[16];
    snprintf(k, sizeof(k), "P%d", m); float P = prefs.getFloat(k, 1013);
    snprintf(k, sizeof(k), "T%d", m); float T = prefs.getFloat(k, 20);
    snprintf(k, sizeof(k), "U%d", m); float U = prefs.getFloat(k, 75);
    snprintf(k, sizeof(k), "R%d", m); float R = prefs.getFloat(k, 100);
    if (m > 0) json += ",";
    json += "{\"m\":" + String(m) + ",\"P\":" + String(P,1) + ",\"T\":" + String(T,1) + ",\"U\":" + String(U,1) + ",\"R\":" + String(R,1) + "}";
  }
  json += "]";
  prefs.end();
  server.send(200, "application/json", json);
}

// ============================================================
// WEB - Config WiFi (AP Portal)
// ============================================================
void handleWiFiConfig() {
  String html = R"rawliteral(
<!DOCTYPE html><html lang="pt-BR"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Configurar WiFi</title>
<style>
body{font-family:sans-serif;background:#0a0a1a;color:#e0e0e0;display:flex;align-items:center;justify-content:center;min-height:100vh;margin:0;padding:16px}
.card{background:rgba(255,255,255,0.05);backdrop-filter:blur(10px);border:1px solid rgba(255,255,255,0.1);border-radius:16px;padding:32px;max-width:400px;width:100%}
h1{font-size:1.3em;font-weight:300;background:linear-gradient(90deg,#00d2ff,#3a7bd5);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:8px}
.sub{font-size:0.75em;color:#666;margin-bottom:20px}
label{display:block;font-size:0.8em;color:#888;margin-bottom:4px;margin-top:12px}
input{width:100%;padding:10px 12px;background:rgba(255,255,255,0.05);border:1px solid rgba(255,255,255,0.15);border-radius:8px;color:#e0e0e0;font-size:1em;box-sizing:border-box}
input:focus{outline:none;border-color:#00d2ff}
.btn{background:linear-gradient(135deg,#00d2ff,#3a7bd5);border:none;color:#fff;padding:12px;border-radius:8px;font-size:1em;cursor:pointer;width:100%;margin-top:20px}
.btn:hover{opacity:0.85}
.msg{color:#00e676;font-size:0.8em;margin-top:8px}
</style></head><body>
<div class="card">
<h1>&#127760; Configurar Rede WiFi</h1>
<div class="sub">A estacao esta em modo AP. Apos configurar, ela reinicia e tenta conectar.</div>
<form action="/savewifi" method="POST">
<label for="ssid">Nome da Rede (SSID)</label>
<input type="text" id="ssid" name="ssid" placeholder="Digite o nome da WiFi" required>
<label for="pass">Senha</label>
<input type="password" id="pass" name="pass" placeholder="Digite a senha">
<button class="btn" type="submit">Salvar e Conectar</button>
</form></div></body></html>
)rawliteral";
  server.send(200, "text/html", html);
}

void handleSaveWiFi() {
  String ssid = server.hasArg("ssid") ? server.arg("ssid") : "";
  String pass = server.hasArg("pass") ? server.arg("pass") : "";
  if (ssid.length() == 0) { server.send(400, "text/plain", "SSID obrigatorio"); return; }
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  String resp = R"rawliteral(
<!DOCTYPE html><html lang="pt-BR"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Salvo</title><meta http-equiv="refresh" content="5">
<style>body{font-family:sans-serif;background:#0a0a1a;color:#e0e0e0;display:flex;align-items:center;justify-content:center;min-height:100vh;margin:0;padding:16px}
.card{background:rgba(255,255,255,0.05);border:1px solid rgba(255,255,255,0.1);border-radius:16px;padding:32px;text-align:center}
h2{color:#00e676;font-weight:300}</style></head><body>
<div class="card"><h2>&#10003; Credenciais salvas!</h2>
<p style="color:#888">Reiniciando e tentando conectar em <b>)rawliteral" + ssid + R"rawliteral(</b>...</p></div></body></html>
)rawliteral";
  server.send(200, "text/html", resp);
  delay(2000);
  ESP.restart();
}

void handleReset() {
  prefs.begin("model", false); prefs.clear(); prefs.end();
  prefs.begin("climate", false); prefs.clear(); prefs.end();
  prefs.begin("wifi", false); prefs.clear(); prefs.end();
  server.send(200, "text/plain", "OK. Dados apagados. Reiniciando...");
  delay(1000);
  ESP.restart();
}

// ============================================================
// HTML + CSS + JS (UI Dark Modern)
// ============================================================
String generateHTML() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Mini Esta&ccedil;&atilde;o Meteorol&oacute;gica</title>
<style>
  * { margin: 0; padding: 0; box-sizing: border-box; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
    background: linear-gradient(135deg, #0a0a1a 0%, #1a1a2e 50%, #16213e 100%);
    color: #e0e0e0;
    min-height: 100vh;
    padding: 16px;
  }
  .container { max-width: 900px; margin: 0 auto; }
  
  .header { text-align: center; padding: 16px 0 8px; }
  .header h1 {
    font-size: 1.5em; font-weight: 300; letter-spacing: 1px;
    background: linear-gradient(90deg, #00d2ff, #3a7bd5);
    -webkit-background-clip: text; -webkit-text-fill-color: transparent;
  }
  .header .subtitle { font-size: 0.8em; color: #555; margin-top: 4px; }
  
  .calib-banner {
    background: linear-gradient(90deg, #f39c12, #e74c3c); color: #fff;
    text-align: center; padding: 8px 16px; border-radius: 8px;
    font-size: 0.85em; margin: 6px 0; animation: pulse 2s infinite; display: none;
  }
  .calib-banner.show { display: block; }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.7; } }

  .row { display: flex; gap: 8px; margin: 6px 0; flex-wrap: wrap; }
  .card {
    flex: 1; min-width: 0;
    background: rgba(255,255,255,0.05);
    backdrop-filter: blur(10px);
    border: 1px solid rgba(255,255,255,0.08);
    border-radius: 10px; padding: 12px 8px; text-align: center;
  }
  .card .label { font-size: 0.7em; text-transform: uppercase; letter-spacing: 0.5px; color: #888; }
  .card .value { font-size: 1.5em; font-weight: 600; }
  .card .value .unit { font-size: 0.5em; font-weight: 300; color: #666; }
  .card .sub { font-size: 0.7em; color: #888; }

  .rain-indicator {
    display: flex; align-items: center; justify-content: center; gap: 8px;
    padding: 10px 16px; border-radius: 10px; margin: 4px 0; font-size: 0.95em; font-weight: 500;
  }
  .rain-yes { background: linear-gradient(135deg, #1a3a4a, #0d2137); border: 1px solid #00b4d8; color: #00d4ff; }
  .rain-no { background: rgba(255,255,255,0.03); border: 1px solid rgba(255,255,255,0.06); color: #999; }
  .rain-dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
  .rain-dot.active { background: #00d4ff; animation: blink 1s infinite; }
  .rain-dot.inactive { background: #555; }

  .compass { display: inline-block; font-size: 1.6em; transition: transform 0.5s ease; }

  /* Comparison grid */
  .cmp { margin: 6px 0; background: rgba(255,255,255,0.02); border-radius: 10px; padding: 10px 12px; border: 1px solid rgba(255,255,255,0.04); }
  .cmp-title { font-size: 0.8em; color: #888; letter-spacing: 0.5px; margin-bottom: 6px; display: flex; justify-content: space-between; }
  
  .cmp-row { display: flex; align-items: center; gap: 4px; margin: 3px 0; height: 28px; }
  .cmp-label { width: 80px; flex-shrink: 0; font-size: 0.75em; color: #999; text-align: right; padding-right: 6px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .cmp-bars { display: flex; gap: 3px; flex: 1; }
  .cmp-bar-bg { flex: 1; background: rgba(255,255,255,0.06); border-radius: 4px; height: 20px; overflow: hidden; position: relative; min-width: 0; }
  .cmp-bar-fill { height: 100%; border-radius: 4px; transition: width 0.5s ease; display: flex; align-items: center; justify-content: center; }
  .cmp-bar-fill span { font-size: 0.6em; font-weight: 700; color: #fff; text-shadow: 0 1px 3px rgba(0,0,0,0.8); }
  .cmp-bar-val { width: 48px; flex-shrink: 0; font-size: 0.85em; font-weight: 700; text-align: left; }
  .cmp-bar-hdr { width: 48px; flex-shrink: 0; font-size: 0.7em; color: #666; text-align: center; }
  .m-prin { background: linear-gradient(90deg, #00d2ff, #3a7bd5); }
  .m-thr  { background: linear-gradient(90deg, #f39c12, #e67e22); }
  .m-lin  { background: linear-gradient(90deg, #9b59b6, #8e44ad); }
  .m-exp  { background: linear-gradient(90deg, #1abc9c, #16a085); }
  .m-fuz  { background: linear-gradient(90deg, #e74c3c, #c0392b); }

  .cmp-wind-row { display: flex; align-items: center; gap: 4px; margin: 2px 0; height: 22px; }
  .cmp-wind-lbl { width: 80px; flex-shrink: 0; font-size: 0.75em; color: #999; text-align: right; padding-right: 6px; }
  .cmp-wind-bar { flex: 1; background: rgba(255,255,255,0.06); border-radius: 4px; height: 16px; overflow: hidden; }
  .cmp-wind-fill { height: 100%; border-radius: 4px; transition: width 0.5s ease; display: flex; align-items: center; justify-content: center; }
  .cmp-wind-fill span { font-size: 0.55em; font-weight: 700; color: #fff; text-shadow: 0 1px 3px rgba(0,0,0,0.8); }
  .cmp-wind-val { width: 60px; flex-shrink: 0; font-size: 0.85em; font-weight: 700; text-align: right; }

  /* Deltas */
  .drow { display: flex; gap: 4px; margin: 4px 0; flex-wrap: wrap; }
  .ditem { background: rgba(255,255,255,0.03); border-radius: 5px; padding: 4px 8px; text-align: center; flex: 1; min-width: 60px; }
  .ditem .v { font-size: 0.9em; font-weight: 600; }
  .ditem .l { font-size: 0.6em; color: #666; }

  /* Stats */
  .stats { display: flex; gap: 4px; margin: 4px 0; flex-wrap: wrap; font-size: 0.75em; color: #666; }
  .stats span { padding: 2px 8px; background: rgba(255,255,255,0.03); border-radius: 4px; }

  .btn {
    background: linear-gradient(135deg, #00d2ff, #3a7bd5);
    border: none; color: #fff; padding: 8px 18px; border-radius: 8px;
    font-size: 0.85em; cursor: pointer; transition: opacity 0.2s;
  }
  .btn:hover { opacity: 0.85; }
  .btn-s { font-size: 0.75em; padding: 5px 12px; }
  .btn-r { background: linear-gradient(135deg, #e74c3c, #c0392b); }

  .table-wrap { overflow-x: auto; margin: 6px 0; border-radius: 8px; border: 1px solid rgba(255,255,255,0.05); max-height: 400px; overflow-y: auto; display: none; }
  table { width: 100%; border-collapse: collapse; font-size: 0.7em; font-family: 'Consolas', 'Courier New', monospace; }
  thead { position: sticky; top: 0; }
  th { background: #1a1a2e; color: #00d2ff; padding: 6px 5px; text-align: center; font-weight: 500; border-bottom: 1px solid rgba(255,255,255,0.08); white-space: nowrap; }
  td { padding: 3px 5px; text-align: center; border-bottom: 1px solid rgba(255,255,255,0.02); white-space: nowrap; }
  tr:hover td { background: rgba(0,210,255,0.05); }
  .c-main { color: #00d2ff; } .c-alt1 { color: #f39c12; } .c-alt2 { color: #9b59b6; } .c-alt3 { color: #1abc9c; } .c-alt4 { color: #e74c3c; }
  .c-rain { color: #00e676; } .c-dry { color: #555; }

  @media (max-width: 600px) {
    body { padding: 8px; }
    .cmp-label { width: 60px; font-size: 0.65em; }
    .cmp-bar-hdr { width: 36px; font-size: 0.6em; }
    .cmp-bar-val { width: 36px; font-size: 0.7em; }
    .cmp-wind-lbl { width: 60px; font-size: 0.65em; }
    .cmp-wind-val { width: 48px; font-size: 0.7em; }
    .card .value { font-size: 1.2em; }
  }
</style>
</head>
<body>
<div class="container">
  <div class="header">
    <h1>&#9925; Mini Esta&ccedil;&atilde;o Meteorol&oacute;gica</h1>
    <div class="subtitle">BME280 &bull; 5 Modelos de Previs&atilde;o &bull; Buffer 1s</div>
  </div>

  <div class="calib-banner" id="calibBanner">
    &#9888; CALIBRANDO: <span id="calibTime">10</span> min restantes
  </div>

  <!-- Sensores -->
  <div class="row">
    <div class="card"><div class="label">Temperatura</div><div class="value" id="tempVal">-- <span class="unit">&deg;C</span></div></div>
    <div class="card"><div class="label">Umidade</div><div class="value" id="humVal">-- <span class="unit">%</span></div></div>
    <div class="card"><div class="label">Press&atilde;o</div><div class="value" id="presVal">-- <span class="unit">hPa</span></div></div>
    <div class="card"><div class="label">Vento</div><div class="value" id="windVal">-- <span class="unit">m/s</span></div><div class="sub"><span class="compass" id="windArrow">&#8593;</span> <span id="windDirText">--</span></div></div>
  </div>

  <!-- Chuva Agora -->
  <div class="rain-indicator rain-no" id="rainIndicator">
    <span class="rain-dot inactive" id="rainDot"></span>
    <span id="rainText">Sem chuva detectada</span>
  </div>

  <!-- Pluviometria -->
  <div class="row">
    <div class="card"><div class="label">Intensidade</div><div class="value" id="rainIntensity">0.0 <span class="unit">mm/h</span></div></div>
    <div class="card"><div class="label">Acumulado Hoje</div><div class="value" id="rainTotal">0.0 <span class="unit">mm</span></div></div>
    <div class="card"><div class="label">Chuva 3h</div><div class="value" id="pluv3h">0.0 <span class="unit">mm</span></div></div>
    <div class="card"><div class="label">Chuva 6h</div><div class="value" id="pluv6h">0.0 <span class="unit">mm</span></div></div>
  </div>

  <!-- COMPARACAO: Previsao de Chuva (5 modelos x 5 horizontes) -->
  <div class="cmp">
    <div class="cmp-title">
      <span>&#127782; Probabilidade de Chuva &mdash; 5 modelos &times; 5 horizontes</span>
    </div>
    <div class="cmp-row" style="margin-bottom:3px;">
      <span class="cmp-label"></span>
      <div class="cmp-bars">
        <span class="cmp-bar-hdr">3h</span>
        <span class="cmp-bar-hdr">6h</span>
        <span class="cmp-bar-hdr">8h</span>
        <span class="cmp-bar-hdr">10h</span>
        <span class="cmp-bar-hdr">12h</span>
      </div>
      <span class="cmp-bar-val" style="color:#666;">%</span>
    </div>
    <div class="cmp-row"><span class="cmp-label" style="color:#00d2ff;">Principal</span><div class="cmp-bars" id="cmpMain"></div><span class="cmp-bar-val c-main" id="cmpValMain">0</span></div>
    <div class="cmp-row"><span class="cmp-label" style="color:#f39c12;">Threshold</span><div class="cmp-bars" id="cmpThresh"></div><span class="cmp-bar-val c-alt1" id="cmpValThresh">0</span></div>
    <div class="cmp-row"><span class="cmp-label" style="color:#9b59b6;">Linear</span><div class="cmp-bars" id="cmpLinear"></div><span class="cmp-bar-val c-alt2" id="cmpValLinear">0</span></div>
    <div class="cmp-row"><span class="cmp-label" style="color:#1abc9c;">Exponencial</span><div class="cmp-bars" id="cmpExp"></div><span class="cmp-bar-val c-alt3" id="cmpValExp">0</span></div>
    <div class="cmp-row"><span class="cmp-label" style="color:#e74c3c;">Fuzzy</span><div class="cmp-bars" id="cmpFuzzy"></div><span class="cmp-bar-val c-alt4" id="cmpValFuzzy">0</span></div>
  </div>

  <!-- COMPARACAO: Vento -->
  <div class="cmp">
    <div class="cmp-title"><span>&#127744; Velocidade do Vento &mdash; 4 modelos</span></div>
    <div class="cmp-wind-row"><span class="cmp-wind-lbl" style="color:#00d2ff;">Principal</span><div class="cmp-wind-bar"><div class="cmp-wind-fill m-prin" id="windBarMain" style="width:0%"></div></div><span class="cmp-wind-val c-main" id="windValMain">0.0</span></div>
    <div class="cmp-wind-row"><span class="cmp-wind-lbl" style="color:#f39c12;">Bernoulli</span><div class="cmp-wind-bar"><div class="cmp-wind-fill m-thr" id="windBarBern" style="width:0%"></div></div><span class="cmp-wind-val c-alt1" id="windValBern">0.0</span></div>
    <div class="cmp-wind-row"><span class="cmp-wind-lbl" style="color:#9b59b6;">Gradiente</span><div class="cmp-wind-bar"><div class="cmp-wind-fill m-lin" id="windBarGrad" style="width:0%"></div></div><span class="cmp-wind-val c-alt2" id="windValGrad">0.0</span></div>
    <div class="cmp-wind-row"><span class="cmp-wind-lbl" style="color:#1abc9c;">Estat&iacute;stico</span><div class="cmp-wind-bar"><div class="cmp-wind-fill m-exp" id="windBarStat" style="width:0%"></div></div><span class="cmp-wind-val c-alt3" id="windValStat">0.0</span></div>
  </div>

  <!-- Deltas Rapidos -->
  <div class="cmp">
    <div class="cmp-title"><span>&#9201; Varia&ccedil;&otilde;es R&aacute;pidas (buffer 1s)</span></div>
    <div class="drow">
      <div class="ditem"><div class="v" id="dP10s">0.00</div><div class="l">&Delta;P 10s</div></div>
      <div class="ditem"><div class="v" id="dT10s">0.00</div><div class="l">&Delta;T 10s</div></div>
      <div class="ditem"><div class="v" id="dUR10s">0.0</div><div class="l">&Delta;UR 10s</div></div>
      <div class="ditem"><div class="v" id="dP30s">0.00</div><div class="l">&Delta;P 30s</div></div>
      <div class="ditem"><div class="v" id="dT30s">0.00</div><div class="l">&Delta;T 30s</div></div>
      <div class="ditem"><div class="v" id="dUR30s">0.0</div><div class="l">&Delta;UR 30s</div></div>
      <div class="ditem"><div class="v" id="dP60s">0.00</div><div class="l">&Delta;P 60s</div></div>
      <div class="ditem"><div class="v" id="dT60s">0.00</div><div class="l">&Delta;T 60s</div></div>
      <div class="ditem"><div class="v" id="dUR60s">0.0</div><div class="l">&Delta;UR 60s</div></div>
    </div>
  </div>

  <!-- Stats -->
  <div class="stats">
    <span>Amostras: <span id="samples">0</span>/144</span>
    <span>NVS: <span id="savedNvs">0</span></span>
    <span>Pr&oacute;x: <span id="nextSample">--</span></span>
    <span>C<sub>tot</sub>: <span id="cTotal">0.00</span></span>
    <span>1s: <span id="hfCount">0</span></span>
    <span>10s: <span id="fastCount">0</span></span>
    <span>Tabela: <span id="tableCount">0</span></span>
  </div>

  <!-- Acoes -->
  <div style="display:flex;gap:4px;margin:4px 0;flex-wrap:wrap;justify-content:center;">
    <button class="btn" onclick="openModal()">&#9881; Climatologia</button>
    <button class="btn btn-s" onclick="toggleTable()">&#128203; Tabela</button>
    <button class="btn btn-s btn-r" onclick="if(confirm('Apagar tabela de dados?')){fetch('/cleartable').then(r=>r.json()).then(()=>{document.getElementById('tableBody').innerHTML='';document.getElementById('tableCount').textContent='0';})}">&#128465; Limpar Tabela</button>
    <button class="btn btn-s btn-r" onclick="if(confirm('Zerar todos os dados e recalibrar?'))fetch('/reset').then(r=>r.text()).then(alert).then(()=>location.reload())">&#8635; Reset</button>
    <a href="/wificonfig" style="color:#555;font-size:0.6em;padding:4px;">WiFi</a>
    <a href="/thingspeak" style="color:#555;font-size:0.6em;padding:4px;">TS</a>
  </div>

  <!-- Tabela de Dados -->
  <div class="table-wrap" id="tableWrap">
    <table>
      <thead><tr>
        <th>#</th><th>P</th><th>T</th><th>UR</th>
        <th class="c-main">S<sub>M</sub></th><th class="c-alt1">S<sub>T</sub></th><th class="c-alt2">S<sub>L</sub></th><th class="c-alt3">S<sub>E</sub></th><th class="c-alt4">S<sub>F</sub></th>
        <th class="c-main">W<sub>M</sub></th><th class="c-alt1">W<sub>B</sub></th><th class="c-alt2">W<sub>G</sub></th><th class="c-alt3">W<sub>S</sub></th>
        <th>Chuva</th><th>R<sub>est</sub></th>
      </tr></thead>
      <tbody id="tableBody"></tbody>
    </table>
  </div>
</div>

<!-- Modal Climatologia -->
<div class="modal-overlay" id="climateModal">
  <div class="modal">
    <h2>&#127758; Normais Climatol&oacute;gicas (30 anos)</h2>
    <p style="font-size:0.7em;color:#888;margin-bottom:8px;">M&eacute;dias mensais para sua localidade.</p>
    <div id="monthTabs"></div>
    <div id="monthForms"></div>
    <div style="text-align:right;margin-top:8px;">
      <button class="btn btn-s" onclick="closeModal()" style="margin-right:6px;">Fechar</button>
      <button class="btn btn-s" onclick="saveAllClimate()">Salvar</button>
    </div>
  </div>
</div>

<style>
  .modal-overlay { display: none; position: fixed; top:0; left:0; right:0; bottom:0; background:rgba(0,0,0,0.7); backdrop-filter:blur(4px); z-index:1000; align-items:center; justify-content:center; }
  .modal-overlay.show { display: flex; }
  .modal { background:#1a1a2e; border:1px solid rgba(255,255,255,0.1); border-radius:14px; padding:20px; max-width:540px; width:90%; max-height:80vh; overflow-y:auto; }
  .modal h2 { font-weight:300; margin-bottom:14px; font-size:1.1em; color:#00d2ff; }
  .modal .form-grid { display:grid; grid-template-columns:1fr 1fr; gap:8px; }
  .modal label { display:block; font-size:0.75em; color:#888; margin-bottom:2px; }
  .modal input { width:100%; padding:6px 8px; background:rgba(255,255,255,0.05); border:1px solid rgba(255,255,255,0.1); border-radius:5px; color:#e0e0e0; font-size:0.85em; }
  .modal input:focus { outline:none; border-color:#00d2ff; }
  .modal .month-tab { display:inline-block; padding:4px 10px; margin:2px; border-radius:4px; font-size:0.75em; cursor:pointer; background:rgba(255,255,255,0.05); color:#888; }
  .modal .month-tab.active { background:#00d2ff; color:#000; }
  .modal .month-data { display:none; }
  .modal .month-data.show { display:block; }
</style>

<script>
const monthNames = 'Janeiro Fevereiro Marco Abril Maio Junho Julho Agosto Setembro Outubro Novembro Dezembro'.split(' ');

function initModal() {
  let tabs='', forms='';
  for(let m=0;m<12;m++){
    tabs+=`<span class="month-tab ${m===0?'active':''}" onclick="document.querySelectorAll('.month-data').forEach(e=>e.classList.remove('show'));document.getElementById('m'+m).classList.add('show');document.querySelectorAll('.month-tab').forEach((e,i)=>e.classList.toggle('active',i===m))">${monthNames[m].slice(0,3)}</span>`;
    forms+=`<div class="month-data ${m===0?'show':''}" id="m${m}"><div class="form-grid">
      <div><label>Press&atilde;o (hPa)</label><input type="number" step="0.1" id="P${m}"></div>
      <div><label>Temperatura (&deg;C)</label><input type="number" step="0.1" id="T${m}"></div>
      <div><label>Umidade (%)</label><input type="number" step="0.1" id="U${m}"></div>
      <div><label>Precip. (mm/m&ecirc;s)</label><input type="number" step="0.1" id="R${m}"></div>
    </div></div>`;
  }
  document.getElementById('monthTabs').innerHTML=tabs;
  document.getElementById('monthForms').innerHTML=forms;
}

function openModal(){document.getElementById('climateModal').classList.add('show');fetch('/climate').then(r=>r.json()).then(d=>d.forEach(d=>{document.getElementById('P'+d.m).value=d.P;document.getElementById('T'+d.m).value=d.T;document.getElementById('U'+d.m).value=d.U;document.getElementById('R'+d.m).value=d.R})).catch(()=>{});}
function closeModal(){document.getElementById('climateModal').classList.remove('show');}
function saveAllClimate(){for(let m=0;m<12;m++){fetch('/saveclimate?month='+m+'&P='+document.getElementById('P'+m).value+'&T='+document.getElementById('T'+m).value+'&U='+document.getElementById('U'+m).value+'&R='+document.getElementById('R'+m).value,{method:'POST'})}closeModal();}

let tblVis=false;
function toggleTable(){tblVis=!tblVis;document.getElementById('tableWrap').style.display=tblVis?'block':'none';if(tblVis)fetchTable();}

function fetchTable(){
  fetch('/table').then(r=>r.json()).then(d=>{
    const rows=d.rows.slice(-80);
    document.getElementById('tableBody').innerHTML=rows.map(r=>`<tr><td>${r.i}</td><td>${r.P}</td><td>${r.T}</td><td>${r.U}</td><td class="c-main">${r.Sm}</td><td class="c-alt1">${r.St}</td><td class="c-alt2">${r.Sl}</td><td class="c-alt3">${r.Se}</td><td class="c-alt4">${r.Sf}</td><td class="c-main">${r.Wm}</td><td class="c-alt1">${r.Wb}</td><td class="c-alt2">${r.Wg}</td><td class="c-alt3">${r.Ws}</td><td class="${r.Rn?'c-rain':'c-dry'}">${r.Rn?'SIM':'N'}</td><td>${r.Ri}</td></tr>`).join('');
  }).catch(()=>{});
}

function updateCmpBars(id, vals, valId, colorClass){
  const container=document.getElementById(id);
  container.innerHTML=vals.map(v=>`<div class="cmp-bar-bg"><div class="cmp-bar-fill ${colorClass}" style="width:${Math.min(100,Math.max(2,v))}%"><span>${Math.round(v)}%</span></div></div>`).join('');
  if(valId) document.getElementById(valId).textContent=Math.round(vals[0])+'%';
}

function updateUI(d){
  document.getElementById('tempVal').innerHTML=d.temp.toFixed(1)+' <span class="unit">&deg;C</span>';
  document.getElementById('humVal').innerHTML=d.humidity.toFixed(1)+' <span class="unit">%</span>';
  document.getElementById('presVal').innerHTML=d.pressure.toFixed(1)+' <span class="unit">hPa</span>';
  document.getElementById('windVal').innerHTML=d.wind_speed.toFixed(1)+' <span class="unit">m/s</span>';
  const dirs=['N','NE','E','SE','S','SW','W','NW'];
  const di=Math.round(d.wind_dir/45)%8;
  document.getElementById('windArrow').style.transform='rotate('+d.wind_dir+'deg)';
  document.getElementById('windDirText').textContent=dirs[di];

  const b=document.getElementById('calibBanner');
  if(!d.calibrated){b.classList.add('show');document.getElementById('calibTime').textContent=d.calib_min;}
  else b.classList.remove('show');

  const ri=document.getElementById('rainIndicator'),rd=document.getElementById('rainDot'),rt=document.getElementById('rainText');
  if(d.rain_now){ri.className='rain-indicator rain-yes';rd.className='rain-dot active';rt.textContent='Chuva detectada - '+d.rain_intensity.toFixed(1)+' mm/h';}
  else{ri.className='rain-indicator rain-no';rd.className='rain-dot inactive';rt.textContent='Sem chuva detectada';}
  document.getElementById('rainIntensity').innerHTML=d.rain_intensity.toFixed(1)+' <span class="unit">mm/h</span>';
  document.getElementById('rainTotal').innerHTML=d.rain_total_today.toFixed(1)+' <span class="unit">mm</span>';
  document.getElementById('pluv3h').innerHTML=d.pluv_3h.toFixed(1)+' <span class="unit">mm</span>';
  document.getElementById('pluv6h').innerHTML=d.pluv_6h.toFixed(1)+' <span class="unit">mm</span>';

  // Main model horizons
  const c3=Math.min(100,Math.max(0,d.pred_3h)), c6=Math.min(100,Math.max(0,d.pred_6h)), c8=Math.min(100,Math.max(0,d.pred_8h)), c10=Math.min(100,Math.max(0,d.pred_10h)), c12=Math.min(100,Math.max(0,d.pred_12h));
  updateCmpBars('cmpMain',[c3,c6,c8,c10,c12],'cmpValMain','m-prin');

  // Alt model horizons (compute from base * decay * calib)
  const cf=d.calib_factor||Math.min(1,d.samples/144);
  function altHorizons(base){return[
    Math.min(100,Math.max(0,base*(0.6+0.4*cf))),
    Math.min(100,Math.max(0,base*(0.7+0.3*cf))),
    Math.min(100,Math.max(0,base*(0.6+0.2*cf))),
    Math.min(100,Math.max(0,base*(0.5+0.1*cf))),
    Math.min(100,Math.max(0,base*(0.4+0.1*cf)))
  ];}
  const th=altHorizons(d.alt_threshold), ln=altHorizons(d.alt_linear), ex=altHorizons(d.alt_exp), fz=altHorizons(d.alt_fuzzy);
  updateCmpBars('cmpThresh',th,'cmpValThresh','m-thr');
  updateCmpBars('cmpLinear',ln,'cmpValLinear','m-lin');
  updateCmpBars('cmpExp',ex,'cmpValExp','m-exp');
  updateCmpBars('cmpFuzzy',fz,'cmpValFuzzy','m-fuz');

  // Wind comparison (m/s values)
  const wm=d.wind_speed,wb=d.wind_bernoulli,wg=d.wind_gradient,ws=d.wind_statistical;
  const wmax=Math.max(0.1,wm,wb,wg,ws);
  function setWindBar(id,valId,val){document.getElementById(id).style.width=Math.min(100,(val/wmax)*100)+'%';document.getElementById(id).innerHTML='<span>'+val.toFixed(1)+'</span>';document.getElementById(valId).textContent=val.toFixed(1)+' m/s';}
  setWindBar('windBarMain','windValMain',wm);
  setWindBar('windBarBern','windValBern',wb);
  setWindBar('windBarGrad','windValGrad',wg);
  setWindBar('windBarStat','windValStat',ws);

  // Deltas
  document.getElementById('dP10s').textContent=d.dP_10s.toFixed(3);
  document.getElementById('dT10s').textContent=d.dT_10s.toFixed(3);
  document.getElementById('dUR10s').textContent=d.dUR_10s.toFixed(1);
  document.getElementById('dP30s').textContent=d.dP_30s.toFixed(3);
  document.getElementById('dT30s').textContent=d.dT_30s.toFixed(3);
  document.getElementById('dUR30s').textContent=d.dUR_30s.toFixed(1);
  document.getElementById('dP60s').textContent=d.dP_60s.toFixed(3);
  document.getElementById('dT60s').textContent=d.dT_60s.toFixed(3);
  document.getElementById('dUR60s').textContent=d.dUR_60s.toFixed(1);

  // Stats
  document.getElementById('samples').textContent=d.samples;
  document.getElementById('cTotal').textContent=d.c_total.toFixed(2);
  document.getElementById('savedNvs').textContent=d.saved_samples;
  document.getElementById('hfCount').textContent=d.hf_count;
  document.getElementById('fastCount').textContent=d.fast_count;
  document.getElementById('tableCount').textContent=d.table_count;
  const ns=d.next_sample_s;
  document.getElementById('nextSample').textContent=ns>60?Math.floor(ns/60)+'m'+(ns%60>0?ns%60+'s':''):ns+'s';
}

function fetchData(){
  fetch('/data').then(r=>r.json()).then(d=>{updateUI(d);if(tblVis)fetchTable();}).catch(()=>{});
}

initModal();
fetchData();
setInterval(fetchData, 3000);
setInterval(()=>{if(tblVis)fetchTable();},10000);
</script>
</body>
</html>
)rawliteral";
  return html;
}
