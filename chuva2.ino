/*
 * Estação Meteorológica Avançada - Completa
 * ESP32 + BME280
 * - Configuração WiFi, ThingSpeak, limiar de chuva via web
 * - Verificação de acerto 30min, 3h, 6h
 * - 5 modelos de acumulado de chuva em mm
 * - Hora via NTP com economia de EEPROM (1 timestamp base)
 * - Persistência total em Preferences
 */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
#include <cmath>

#define BME280_ADDR 0x76
#define SAMPLE_INTERVAL_MS 10000
#define HISTORY_SIZE 80
#define MODEL_UPDATE_INTERVAL 60000
#define FORECAST_TABLE_SIZE 144
#define FORECAST_AVG_INTERVAL 10
#define HITRATE_NAMESPACE "verify"
#define DAILYRAIN_NS "dailyrain"
#define DEFAULT_SSID "brisa-4027989"
#define DEFAULT_PASS "lcja3298x"
#define DEFAULT_TS_KEY "DEO4BKOUN1DHX1OT"
#define DEFAULT_TS_INTERVAL 300000
#define DEFAULT_RAIN_THRESHOLD 90.0

WebServer server(80);
Preferences prefs;
WiFiClientSecure client;

// ========== CALIBRAÇÃO BME280 ==========
struct Calib {
  uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
  uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4;
  int16_t dig_P5; int16_t dig_P6; int16_t dig_P7; int16_t dig_P8; int16_t dig_P9;
  uint8_t  dig_H1; int16_t dig_H2; uint8_t  dig_H3; int16_t dig_H4; int16_t dig_H5; int8_t dig_H6;
} calib;
int32_t t_fine;

// ========== CONFIGURAÇÃO ==========
struct AppConfig {
  char wifi_ssid[64];
  char wifi_pass[64];
  char ts_key[32];
  unsigned long ts_interval_ms;
  float rain_threshold;
  unsigned long time_base_epoch; // epoch (s) salvo no boot
  unsigned long time_base_ms;    // millis() no momento do time_base_epoch
} cfg;

void carregarConfig();
void salvarConfig();
void salvarConfigTimeBase();
unsigned long lastTS = 0; // para ThingSpeak countdown

// ========== HISTÓRICO ==========
struct Sample {
  float P, T, UR;
  float IWV;
  float wind;
  float density;
  unsigned long time;
};
Sample history[HISTORY_SIZE];
int hist_head = 0, hist_count = 0;

// ========== ATUAL ==========
float lastP, lastT, lastUR;
unsigned long lastRead = 0, lastModelUpdate = 0;

// ========== PADRÕES ==========
struct PatternDetectors {
  bool picoT, minP, minUR, aumentoVento;
  bool flutuacaoIWV, preSquallMesolow, mesohigh, wakeLow, aumentoIWV;
  bool tendenciaPressaoQueda, umidadeAltaSustentada;
} patterns;

float prob[7];
float prob_acc[7] = {0,0,0,0,0,0,0};
int acc_count = 0;

// ========== TABELA DE PREVISÕES (economia de EEPROM) ==========
// Salva apenas forecast_base_epoch + posição*600 para cada entrada
struct ForecastEntry {
  float prob[7];
  bool rain_detected;
};
ForecastEntry forecastTable[FORECAST_TABLE_SIZE];
int forecast_head = 0, forecast_count = 0;
unsigned long forecast_base_epoch = 0; // epoch (s) do registro mais antigo

// ========== VERIFICAÇÃO DE ACERTO ==========
struct VerificationStats {
  unsigned int hit_30min;   // acertou que ia chover em 30min
  unsigned int total_30min; // total de previsões >80% para 30min
  unsigned int hit_3h;
  unsigned int total_3h;
  unsigned int hit_6h;
  unsigned int total_6h;
} verif;

void carregarVerificacao();
void salvarVerificacao();
void verificarPrevisoes(bool rain_now);

// ========== ACUMULADO DE CHUVA (5 modelos) ==========
float daily_rain[5] = {0,0,0,0,0};
int current_day = -1; // dia atual (epoch/86400)
float yesterday_rain[5] = {0,0,0,0,0};

void carregarDailyRain();
void salvarDailyRain();
void atualizarDailyRain(float P, float T, float UR, float IWV, float dPdt, unsigned long epoch_now);
void calcularChuvaModelos(float P, float T, float UR, float IWV, float dPdt, float taxas[5]);

// ========== MÉDIAS ==========
float mediaP_1h, mediaUR_1h, mediaT_1h;
float tendP_1h, tendUR_1h, tendT_1h;

// ========== PROTÓTIPOS ==========
bool lerCoeficientes();
float compensarT(int32_t adc_T);
float compensarP(int32_t adc_P);
float compensarH(int32_t adc_H);
bool lerBME280(float &p, float &t, float &ur);
float estimarIWV(float T, float UR, float P);
float estimarVento(float dPdt, float P, float T);
float estimarDensidade(float P, float T, float UR);
void detectarPadroes();
void atualizarProbabilidades();
bool detectarChuvaPorUmidade();
void salvarHistorico();
void carregarHistorico();
void salvarTabela();
void carregarTabela();
void limparDados();
void enviarThingSpeak();
String epochToTimeStr(unsigned long epoch);
String epochToDateStr(unsigned long epoch);
void handleRoot();
String gerarHTML();
void handleConfigPage();
void handleApiConfigGet();
void handleApiConfig();
void handleApiResetSamples();
void handleApiResetForecast();
void handleApiResetAll();
void handleData();

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!lerCoeficientes()) {
    Serial.println("Erro BME280");
    while(1) delay(100);
  }
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF2); Wire.write(0x01);
  Wire.endTransmission();
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF4); Wire.write(0x27);
  Wire.endTransmission();

  carregarConfig();
  carregarHistorico();
  carregarTabela();
  carregarVerificacao();
  carregarDailyRain();

  // Tenta NTP para obter time_base
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    int tent = 0;
    while (WiFi.status() != WL_CONNECTED && tent < 40) {
      delay(500); Serial.print(".");
      tent++;
    }
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK. IP: " + WiFi.localIP().toString());
    configTime(-10800, 0, "pool.ntp.org", "a.ntp.br"); // UTC-3 (Brasil)
    // Aguarda NTP
    time_t now = 0;
    int retry = 0;
    while (now < 100000 && retry < 20) {
      delay(500);
      time(&now);
      retry++;
    }
    if (now >= 100000) {
      cfg.time_base_epoch = (unsigned long)now;
      cfg.time_base_ms = millis();
      salvarConfigTimeBase();
      Serial.printf("NTP ok: %lu\n", cfg.time_base_epoch);
    }
  } else {
    Serial.println("\nWiFi falhou, modo AP");
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Estacao-Meteo", "meteocfg");
    // Se não tem time_base, usa millis() como referência
    if (cfg.time_base_epoch == 0) {
      cfg.time_base_epoch = 0;
      cfg.time_base_ms = millis();
    }
  }

  client.setInsecure();

  server.on("/", handleRoot);
  server.on("/config", handleConfigPage);
  server.on("/api/config", HTTP_GET, handleApiConfigGet);
  server.on("/api/config", HTTP_POST, handleApiConfig);
  server.on("/api/reset_samples", HTTP_POST, handleApiResetSamples);
  server.on("/api/reset_forecast", HTTP_POST, handleApiResetForecast);
  server.on("/api/reset_all", HTTP_POST, handleApiResetAll);
  server.on("/data", handleData);
  server.begin();

  lerBME280(lastP, lastT, lastUR);
  lastRead = millis();
  lastModelUpdate = millis();
  lastTS = millis(); // evita enviar ThingSpeak imediatamente
  acc_count = 0;
  for (int i = 0; i < 7; i++) prob_acc[i] = 0;
  // Inicializa current_day com base na hora atual
  unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;
  current_day = epoch_now / 86400;
}

// ========== LOOP ==========
void loop() {
  server.handleClient();
  unsigned long now = millis();

  // Leitura a cada 10s
  if (now - lastRead >= SAMPLE_INTERVAL_MS) {
    lastRead = now;
    float p, t, ur;
    if (lerBME280(p, t, ur)) {
      lastP = p; lastT = t; lastUR = ur;
      float iwv = estimarIWV(t, ur, p);
      float wind = estimarVento((hist_count > 0 ? (p - history[(hist_head - 1 + HISTORY_SIZE) % HISTORY_SIZE].P) / 10 : 0), p, t);
      float dens = estimarDensidade(p, t, ur);
      Sample s = {p, t, ur, iwv, wind, dens, now};
      history[hist_head] = s;
      hist_head = (hist_head + 1) % HISTORY_SIZE;
      if (hist_count < HISTORY_SIZE) hist_count++;
    }
  }

  // Modelo a cada 1 min
  if (now - lastModelUpdate >= MODEL_UPDATE_INTERVAL) {
    lastModelUpdate = now;
    detectarPadroes();
    atualizarProbabilidades();

    for (int i = 0; i < 7; i++) prob_acc[i] += prob[i];
    acc_count++;
    if (acc_count >= FORECAST_AVG_INTERVAL) {
      ForecastEntry entry;
      for (int i = 0; i < 7; i++) entry.prob[i] = prob_acc[i] / FORECAST_AVG_INTERVAL;
      entry.rain_detected = detectarChuvaPorUmidade();

      unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;
      // Se é a primeira entrada, define base_epoch
      if (forecast_count == 0) {
        forecast_base_epoch = epoch_now - 600; // 10min atrás
      }
      // Se o buffer já está cheio, avança base_epoch ao sobrescrever o mais antigo
      if (forecast_count == FORECAST_TABLE_SIZE) {
        forecast_base_epoch += 600;
      }

      forecastTable[forecast_head] = entry;
      forecast_head = (forecast_head + 1) % FORECAST_TABLE_SIZE;
      if (forecast_count < FORECAST_TABLE_SIZE) forecast_count++;

      // Verifica acerto: a previsão feita há 30min, 3h, 6h se concretizou?
      verificarPrevisoes(entry.rain_detected);

      // Atualiza acumulado de chuva com modelos
      float dP = (hist_count > 1) ? (lastP - history[(hist_head - 2 + HISTORY_SIZE) % HISTORY_SIZE].P) / 10 : 0;
      atualizarDailyRain(lastP, lastT, lastUR, estimarIWV(lastT, lastUR, lastP), dP, epoch_now);

      acc_count = 0;
      for (int i = 0; i < 7; i++) prob_acc[i] = 0;
      salvarTabela();
    }
    salvarHistorico();
    salvarVerificacao();
    salvarDailyRain();
  }

  // ThingSpeak com intervalo configurável
  if (WiFi.status() == WL_CONNECTED && (now - lastTS >= cfg.ts_interval_ms)) {
    lastTS = now;
    enviarThingSpeak();
  }
}

// ========== BME280 ==========
bool lerCoeficientes() {
  uint8_t data[26];
  Wire.beginTransmission(BME280_ADDR); Wire.write(0x88);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(BME280_ADDR, 24);
  for (int i = 0; i < 24; i++) data[i] = Wire.read();
  calib.dig_T1 = (data[1] << 8) | data[0]; calib.dig_T2 = (data[3] << 8) | data[2]; calib.dig_T3 = (data[5] << 8) | data[4];
  calib.dig_P1 = (data[7] << 8) | data[6]; calib.dig_P2 = (data[9] << 8) | data[8]; calib.dig_P3 = (data[11] << 8) | data[10];
  calib.dig_P4 = (data[13] << 8) | data[12]; calib.dig_P5 = (data[15] << 8) | data[14]; calib.dig_P6 = (data[17] << 8) | data[16];
  calib.dig_P7 = (data[19] << 8) | data[18]; calib.dig_P8 = (data[21] << 8) | data[20]; calib.dig_P9 = (data[23] << 8) | data[22];
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xA1); Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 1); calib.dig_H1 = Wire.read();
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xE1); Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 7);
  for (int i = 0; i < 7; i++) data[i] = Wire.read();
  calib.dig_H2 = (data[1] << 8) | data[0]; calib.dig_H3 = data[2];
  calib.dig_H4 = (data[3] << 4) | (data[4] & 0x0F);
  calib.dig_H5 = (data[5] << 4) | (data[4] >> 4);
  calib.dig_H6 = (int8_t)data[6];
  return true;
}
bool lerBME280(float &p, float &t, float &ur) {
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xF7);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(BME280_ADDR, 8);
  if (Wire.available() < 8) return false;
  uint32_t p_msb = Wire.read(), p_lsb = Wire.read(), p_xlsb = Wire.read();
  uint32_t t_msb = Wire.read(), t_lsb = Wire.read(), t_xlsb = Wire.read();
  uint32_t h_msb = Wire.read(), h_lsb = Wire.read();
  int32_t adc_P = (p_msb << 12) | (p_lsb << 4) | (p_xlsb >> 4);
  int32_t adc_T = (t_msb << 12) | (t_lsb << 4) | (t_xlsb >> 4);
  int32_t adc_H = (h_msb << 8) | h_lsb;
  t = compensarT(adc_T); p = compensarP(adc_P); ur = compensarH(adc_H);
  return true;
}
float compensarT(int32_t adc_T) {
  int32_t v1 = ((((adc_T >> 3) - ((int32_t)calib.dig_T1 << 1))) * ((int32_t)calib.dig_T2)) >> 11;
  int32_t v2 = (((((adc_T >> 4) - ((int32_t)calib.dig_T1)) * ((adc_T >> 4) - ((int32_t)calib.dig_T1))) >> 12) * ((int32_t)calib.dig_T3)) >> 14;
  t_fine = v1 + v2; return (float)((t_fine * 5 + 128) >> 8) / 100.0;
}
float compensarP(int32_t adc_P) {
  int64_t v1, v2, p;
  v1 = ((int64_t)t_fine) - 128000;
  v2 = v1 * v1 * (int64_t)calib.dig_P6;
  v2 = v2 + ((v1 * (int64_t)calib.dig_P5) << 17);
  v2 = v2 + (((int64_t)calib.dig_P4) << 35);
  v1 = ((v1 * v1 * (int64_t)calib.dig_P3) >> 8) + ((v1 * (int64_t)calib.dig_P2) << 12);
  v1 = (((((int64_t)1) << 47) + v1)) * ((int64_t)calib.dig_P1) >> 33;
  if (v1 == 0) return 0;
  p = 1048576 - adc_P;
  p = (((p << 31) - v2) * 3125) / v1;
  v1 = (((int64_t)calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  v2 = (((int64_t)calib.dig_P8) * p) >> 19;
  p = ((p + v1 + v2) >> 8) + (((int64_t)calib.dig_P7) << 4);
  return (float)p / 256.0 / 100.0;
}
float compensarH(int32_t adc_H) {
  int32_t v = (t_fine - 76800);
  v = (((((adc_H << 14) - (((int32_t)calib.dig_H4) << 20) - (((int32_t)calib.dig_H5) * v)) + 16384) >> 15) *
       (((((((v * ((int32_t)calib.dig_H6)) >> 10) * (((v * ((int32_t)calib.dig_H3)) >> 11) + 32768)) >> 10) + 2097152) * ((int32_t)calib.dig_H2) + 8192) >> 14));
  v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)calib.dig_H1)) >> 4));
  v = (v < 0 ? 0 : (v > 419430400 ? 419430400 : v));
  return (float)(v >> 12) / 1024.0;
}

// ========== ESTIMATIVAS ==========
float estimarIWV(float T, float UR, float P) {
  float es = 6.112 * exp((17.67 * T) / (T + 243.5));
  float e = es * (UR / 100.0);
  float mix = 0.622 * e / (P - e);
  float rho_ar = P * 100 / (287.058 * (T + 273.15));
  float rho_v = mix * rho_ar;
  return rho_v * 2000.0;
}
float estimarVento(float dPdt, float P, float T) {
  float rho = estimarDensidade(P, T, 50);
  if (rho < 0.01) rho = 1.2;
  return 0.5 * sqrt(fabs(dPdt * 100) / rho);
}
float estimarDensidade(float P, float T, float UR) {
  float Tk = T + 273.15;
  float es = 6.112 * exp((17.67 * T) / (T + 243.5));
  float e = es * (UR / 100.0);
  float Pv = e, Pd = P - Pv;
  return (Pd * 100) / (287.058 * Tk) + (Pv * 100) / (461.495 * Tk);
}

// ========== AUXILIARES ==========
float getMedia(int n, float *field) {
  if (hist_count < n) n = hist_count;
  if (n <= 0) return 0;
  float s = 0; int idx = hist_head;
  for (int i = 0; i < n; i++) { idx = (idx - 1 + HISTORY_SIZE) % HISTORY_SIZE; s += field[idx]; }
  return s / n;
}
float getDerivada(int n, float *field) {
  if (hist_count < n + 1) return 0;
  int idx = hist_head;
  float recente = 0, antiga = 0;
  for (int i = 0; i < n; i++) { idx = (idx - 1 + HISTORY_SIZE) % HISTORY_SIZE; if (i == n - 1) antiga = field[idx]; }
  recente = field[(hist_head - 1 + HISTORY_SIZE) % HISTORY_SIZE];
  return (recente - antiga) / (n * SAMPLE_INTERVAL_MS / 3600000.0);
}

// ========== DETECTOR DE CHUVA (limiar configurável) ==========
bool detectarChuvaPorUmidade() {
  if (hist_count < 10) return false;
  float mediaUR = getMedia(60, &history[0].UR);
  float desvio = 0;
  int n = min(hist_count, 60);
  int idx = hist_head;
  for (int i = 0; i < n; i++) { idx = (idx - 1 + HISTORY_SIZE) % HISTORY_SIZE; desvio += pow(history[idx].UR - mediaUR, 2); }
  desvio = sqrt(desvio / n);
  if (lastUR > cfg.rain_threshold) return true;
  if (desvio > 0 && lastUR > mediaUR + 2.0 * desvio) return true;
  return false;
}

// ========== PADRÕES ==========
void detectarPadroes() {
  if (hist_count < 6) return;
  float dT_10min = getDerivada(60, &history[0].T);
  float dT_2min = getDerivada(12, &history[0].T);
  patterns.picoT = (dT_10min > 0.3 && dT_2min < -0.2);
  float dP_10min = getDerivada(60, &history[0].P);
  float dP_2min = getDerivada(12, &history[0].P);
  patterns.minP = (dP_10min < -0.5 && dP_2min > -0.1);
  float dUR_10min = getDerivada(60, &history[0].UR);
  float dUR_2min = getDerivada(12, &history[0].UR);
  patterns.minUR = (dUR_10min < -2.0 && dUR_2min > 0.5);
  float wind_atual = history[(hist_head - 1 + HISTORY_SIZE) % HISTORY_SIZE].wind;
  int idx = hist_head; for (int i = 0; i < 60; i++) idx = (idx - 1 + HISTORY_SIZE) % HISTORY_SIZE;
  float wind_10min_ago = history[idx].wind;
  patterns.aumentoVento = (wind_atual - wind_10min_ago > 0.5);
  if (hist_count >= 60) {
    float soma = 0, soma2 = 0; int idx2 = hist_head;
    for (int i = 0; i < 60; i++) { idx2 = (idx2 - 1 + HISTORY_SIZE) % HISTORY_SIZE; float iwv = history[idx2].IWV; soma += iwv; soma2 += iwv * iwv; }
    float media = soma / 60, std = sqrt(soma2 / 60 - media * media);
    patterns.flutuacaoIWV = (std > 0.15);
  }
  float dP_1h = getDerivada(60, &history[0].P);
  patterns.preSquallMesolow = (dP_1h < -1.0);
  float dP_2min_meso = getDerivada(12, &history[0].P);
  patterns.mesohigh = (dP_2min_meso > 0.5 && lastUR > 80);
  patterns.wakeLow = (dP_2min_meso < -0.5 && lastUR > 80);
  float dIWV_10min = getDerivada(60, &history[0].IWV);
  patterns.aumentoIWV = (dIWV_10min > 0.1);
  float dP_6h = getDerivada(60, &history[0].P);
  patterns.tendenciaPressaoQueda = (dP_6h < -0.5);
  float mediaUR_2h = getMedia(60, &history[0].UR);
  patterns.umidadeAltaSustentada = (mediaUR_2h > 75.0);
}

// ========== PROBABILIDADES ==========
void atualizarProbabilidades() {
  float pesos[7] = {0, 0, 0, 0, 0, 0, 0};
  if (patterns.picoT) { pesos[0] += 20; pesos[1] += 15; pesos[2] += 10; }
  if (patterns.minP)  { pesos[0] += 25; pesos[1] += 20; pesos[2] += 15; }
  if (patterns.minUR) { pesos[0] += 20; pesos[1] += 15; pesos[2] += 10; }
  if (patterns.aumentoVento) { pesos[0] += 15; pesos[1] += 10; pesos[2] += 5; }
  if (patterns.flutuacaoIWV) { pesos[2] += 15; pesos[3] += 20; pesos[4] += 15; }
  if (patterns.preSquallMesolow) { pesos[2] += 20; pesos[3] += 25; pesos[4] += 20; }
  if (patterns.mesohigh) { pesos[2] += 10; pesos[3] += 10; pesos[4] += 5; }
  if (patterns.wakeLow) { pesos[2] += 5; pesos[3] += 5; pesos[4] += 5; }
  if (patterns.aumentoIWV) { pesos[2] += 15; pesos[3] += 20; pesos[4] += 15; }
  if (patterns.tendenciaPressaoQueda) { pesos[4] += 20; pesos[5] += 25; pesos[6] += 20; }
  if (patterns.umidadeAltaSustentada) { pesos[4] += 15; pesos[5] += 20; pesos[6] += 15; }
  float maxPeso = 0; for (int i = 0; i < 7; i++) if (pesos[i] > maxPeso) maxPeso = pesos[i];
  if (maxPeso > 0) for (int i = 0; i < 7; i++) prob[i] = constrain((pesos[i] / maxPeso) * 100, 0, 100);
  else for (int i = 0; i < 7; i++) prob[i] = 0;
}

// ========== VERIFICAÇÃO DE ACERTO ==========
void verificarPrevisoes(bool rain_now) {
  if (forecast_count < 4) return;

  // 30min: 3 entradas atrás (3 * 600s = 1800s = 30min)
  int idx_30 = (forecast_head - 1 - 3 + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
  if (forecastTable[idx_30].prob[0] > 80.0) {
    verif.total_30min++;
    if (rain_now) verif.hit_30min++;
  }

  // 3h: 18 entradas atrás (18 * 600s = 10800s = 3h)
  if (forecast_count >= 19) {
    int idx_3h = (forecast_head - 1 - 18 + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
    if (forecastTable[idx_3h].prob[3] > 80.0) {
      verif.total_3h++;
      if (rain_now) verif.hit_3h++;
    }
  }

  // 6h: 36 entradas atrás (36 * 600s = 21600s = 6h)
  if (forecast_count >= 37) {
    int idx_6h = (forecast_head - 1 - 36 + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
    if (forecastTable[idx_6h].prob[4] > 80.0) {
      verif.total_6h++;
      if (rain_now) verif.hit_6h++;
    }
  }
}

// ========== 5 MODELOS DE ACUMULADO DE CHUVA (mm) ==========
// Cada modelo retorna a taxa (mm/h) e acumulamos no intervalo
void calcularChuvaModelos(float P, float T, float UR, float IWV, float dPdt, float taxas[5]) {
  float th = cfg.rain_threshold;
  // Modelo 1 - Humidade Simples: taxa = (UR - th)/(100-th) * 5 mm/h (apenas se UR > th)
  if (UR > th) taxas[0] = ((UR - th) / (100.0 - th)) * 5.0;
  else taxas[0] = 0;

  // Modelo 2 - IWV: taxa = IWV * 0.02 * (UR - th)/10 (apenas se UR > th)
  if (UR > th) taxas[1] = IWV * 0.02 * ((UR - th) / 10.0);
  else taxas[1] = 0;

  // Modelo 3 - Pressão: taxa = max(0, -dPdt * 2.0) mm/h (apenas se UR > th)
  if (UR > th) taxas[2] = max(0.0f, -dPdt * 2.0f);
  else taxas[2] = 0;

  // Modelo 4 - Combinado Ponderado: média dos 3 primeiros
  taxas[3] = (taxas[0] + taxas[1] + taxas[2]) / 3.0;

  // Modelo 5 - Empírico: (UR-75)*0.15 + max(0,-dPdt*0.8) (se UR > 75%)
  if (UR > 75.0) taxas[4] = (UR - 75.0) * 0.15 + max(0.0f, -dPdt * 0.8f);
  else taxas[4] = 0;
}

void atualizarDailyRain(float P, float T, float UR, float IWV, float dPdt, unsigned long epoch_now) {
  int hoje = epoch_now / 86400;
  if (hoje != current_day) {
    if (current_day >= 0) {
      for (int i = 0; i < 5; i++) yesterday_rain[i] = daily_rain[i];
    }
    current_day = hoje;
    for (int i = 0; i < 5; i++) daily_rain[i] = 0;
  }

  float taxas[5] = {0, 0, 0, 0, 0};
  calcularChuvaModelos(P, T, UR, IWV, dPdt, taxas);
  // Acumula: taxa (mm/h) * intervalo (h) = mm adicionados
  // O intervalo de amostragem é SAMPLE_INTERVAL_MS (10s), mas atualizamos a cada 1 min
  float intervalo_h = MODEL_UPDATE_INTERVAL / 3600000.0; // 1 min em horas
  for (int i = 0; i < 5; i++) {
    daily_rain[i] += taxas[i] * intervalo_h;
  }
}

// ========== PERSISTÊNCIA CONFIG ==========
void carregarConfig() {
  prefs.begin("config", true);
  String ssid = prefs.getString("ssid", DEFAULT_SSID);
  String pass = prefs.getString("pass", DEFAULT_PASS);
  String tsk = prefs.getString("tskey", DEFAULT_TS_KEY);
  unsigned long tsint = prefs.getULong("tsint", DEFAULT_TS_INTERVAL);
  float rth = prefs.getFloat("rainth", DEFAULT_RAIN_THRESHOLD);
  unsigned long tmb = prefs.getULong("tmbase", 0);
  unsigned long tmms = prefs.getULong("tmms", 0);
  prefs.end();

  if (ssid.length() == 0) ssid = DEFAULT_SSID;
  if (pass.length() == 0) pass = DEFAULT_PASS;
  if (tsk.length() == 0) tsk = DEFAULT_TS_KEY;
  ssid.toCharArray(cfg.wifi_ssid, 64);
  pass.toCharArray(cfg.wifi_pass, 64);
  tsk.toCharArray(cfg.ts_key, 32);
  cfg.ts_interval_ms = tsint;
  cfg.rain_threshold = rth;
  cfg.time_base_epoch = tmb;
  cfg.time_base_ms = tmms;
}
void salvarConfig() {
  prefs.begin("config", false);
  prefs.putString("ssid", String(cfg.wifi_ssid));
  prefs.putString("pass", String(cfg.wifi_pass));
  prefs.putString("tskey", String(cfg.ts_key));
  prefs.putULong("tsint", cfg.ts_interval_ms);
  prefs.putFloat("rainth", cfg.rain_threshold);
  prefs.putULong("tmbase", cfg.time_base_epoch);
  prefs.putULong("tmms", cfg.time_base_ms);
  prefs.end();
}
void salvarConfigTimeBase() {
  prefs.begin("config", false);
  prefs.putULong("tmbase", cfg.time_base_epoch);
  prefs.putULong("tmms", cfg.time_base_ms);
  prefs.end();
}

// ========== PERSISTÊNCIA HISTÓRICO ==========
void salvarHistorico() {
  prefs.begin("hist", false);
  int n = min(hist_count, 80);
  prefs.putInt("count", n); prefs.putInt("head", hist_head);
  size_t total = (size_t)n * sizeof(Sample);
  byte *buf = (byte*)malloc(total);
  if (!buf) { prefs.end(); return; }
  for (int i = 0; i < n; i++) { int idx = (hist_head - n + i + HISTORY_SIZE) % HISTORY_SIZE; memcpy(buf + i * sizeof(Sample), &history[idx], sizeof(Sample)); }
  prefs.putBytes("data", buf, total);
  free(buf);
  prefs.end();
}
void carregarHistorico() {
  prefs.begin("hist", true);
  int n = prefs.getInt("count", 0);
  if (n > 0 && n <= 80) {
    size_t sz = prefs.getBytesLength("data");
    if (sz == (size_t)n * sizeof(Sample)) {
      byte *buf = (byte*)malloc(sz);
      if (!buf) { prefs.end(); return; }
      prefs.getBytes("data", buf, sz);
      for (int i = 0; i < n; i++) memcpy(&history[i], buf + i * sizeof(Sample), sizeof(Sample));
      free(buf);
      hist_count = n; hist_head = n % HISTORY_SIZE;
    }
  }
  prefs.end();
}

// ========== PERSISTÊNCIA TABELA (economia: salva só base_epoch) ==========
void salvarTabela() {
  prefs.begin("forecast", false);
  int n = min(forecast_count, FORECAST_TABLE_SIZE);
  prefs.putInt("count", n);
  prefs.putInt("head", forecast_head);
  prefs.putULong("base_epoch", forecast_base_epoch);
  int entrySize = sizeof(float) * 7 + 1;
  size_t total = (size_t)n * entrySize;
  byte *buf = (byte*)malloc(total);
  if (!buf) { prefs.end(); return; }
  int oldest = (forecast_head - n + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
  for (int i = 0; i < n; i++) {
    int idx = (oldest + i) % FORECAST_TABLE_SIZE;
    memcpy(buf + i * entrySize, forecastTable[idx].prob, sizeof(float) * 7);
    buf[i * entrySize + sizeof(float) * 7] = forecastTable[idx].rain_detected ? 1 : 0;
  }
  prefs.putBytes("data", buf, total);
  free(buf);
  prefs.end();
}
void carregarTabela() {
  prefs.begin("forecast", true);
  int n = prefs.getInt("count", 0);
  forecast_head = prefs.getInt("head", 0);
  unsigned long base = prefs.getULong("base_epoch", 0);
  if (n > 0 && n <= FORECAST_TABLE_SIZE) {
    int entrySize = sizeof(float) * 7 + 1;
    size_t sz = prefs.getBytesLength("data");
    if (sz == (size_t)n * entrySize) {
      byte *buf = (byte*)malloc(sz);
      if (!buf) { prefs.end(); return; }
      prefs.getBytes("data", buf, sz);
      int oldest = (forecast_head - n + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
      for (int i = 0; i < n; i++) {
        int idx = (oldest + i) % FORECAST_TABLE_SIZE;
        memcpy(forecastTable[idx].prob, buf + i * entrySize, sizeof(float) * 7);
        forecastTable[idx].rain_detected = (buf[i * entrySize + sizeof(float) * 7] != 0);
      }
      free(buf);
      forecast_base_epoch = base;
      forecast_count = n;
    }
  }
  prefs.end();
}

// ========== PERSISTÊNCIA VERIFICAÇÃO ==========
void carregarVerificacao() {
  prefs.begin(HITRATE_NAMESPACE, true);
  verif.hit_30min = prefs.getUInt("h30", 0);
  verif.total_30min = prefs.getUInt("t30", 0);
  verif.hit_3h = prefs.getUInt("h3", 0);
  verif.total_3h = prefs.getUInt("t3", 0);
  verif.hit_6h = prefs.getUInt("h6", 0);
  verif.total_6h = prefs.getUInt("t6", 0);
  prefs.end();
}
void salvarVerificacao() {
  prefs.begin(HITRATE_NAMESPACE, false);
  prefs.putUInt("h30", verif.hit_30min);
  prefs.putUInt("t30", verif.total_30min);
  prefs.putUInt("h3", verif.hit_3h);
  prefs.putUInt("t3", verif.total_3h);
  prefs.putUInt("h6", verif.hit_6h);
  prefs.putUInt("t6", verif.total_6h);
  prefs.end();
}

// ========== PERSISTÊNCIA ACUMULADO DIÁRIO ==========
void carregarDailyRain() {
  prefs.begin(DAILYRAIN_NS, true);
  current_day = prefs.getInt("day", -1);
  for (int i = 0; i < 5; i++) {
    daily_rain[i] = prefs.getFloat(("d" + String(i)).c_str(), 0);
    yesterday_rain[i] = prefs.getFloat(("y" + String(i)).c_str(), 0);
  }
  prefs.end();
}
void salvarDailyRain() {
  prefs.begin(DAILYRAIN_NS, false);
  prefs.putInt("day", current_day);
  for (int i = 0; i < 5; i++) {
    prefs.putFloat(("d" + String(i)).c_str(), daily_rain[i]);
    prefs.putFloat(("y" + String(i)).c_str(), yesterday_rain[i]);
  }
  prefs.end();
}

// ========== LIMPAR DADOS ==========
void limparDados() {
  prefs.begin("hist", false); prefs.remove("data"); prefs.remove("count"); prefs.remove("head"); prefs.end();
  prefs.begin("forecast", false); prefs.remove("data"); prefs.remove("count"); prefs.remove("head"); prefs.remove("base_epoch"); prefs.end();
  prefs.begin(HITRATE_NAMESPACE, false); prefs.clear(); prefs.end();
  prefs.begin(DAILYRAIN_NS, false); prefs.clear(); prefs.end();
  hist_count = 0; hist_head = 0; forecast_count = 0; forecast_head = 0; forecast_base_epoch = 0;
  verif.hit_30min = verif.total_30min = verif.hit_3h = verif.total_3h = verif.hit_6h = verif.total_6h = 0;
  for (int i = 0; i < 5; i++) daily_rain[i] = yesterday_rain[i] = 0;
  current_day = -1;
}

// ========== THINGSPEAK ==========
void enviarThingSpeak() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (strlen(cfg.ts_key) == 0) return;
  String body = "api_key=" + String(cfg.ts_key);
  body += "&field1=" + String(prob[0], 0);
  body += "&field2=" + String(prob[1], 0);
  body += "&field3=" + String(lastUR, 1);
  body += "&field4=" + String(prob[2], 0);
  body += "&field5=" + String(prob[3], 0);
  body += "&field6=" + String(prob[4], 0);
  body += "&field7=" + String(estimarIWV(lastT, lastUR, lastP), 1);
  WiFiClientSecure tsClient;
  tsClient.setInsecure();
  HTTPClient http;
  http.setTimeout(15000);
  if (http.begin(tsClient, "https://api.thingspeak.com/update.json")) {
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    int code = http.POST(body);
    Serial.printf("TS: HTTP %d\n", code);
    http.end();
  }
}

// ========== FORMATAÇÃO DE TEMPO ==========
String epochToTimeStr(unsigned long epoch) {
  time_t t = (time_t)epoch;
  struct tm *ti = localtime(&t);
  if (ti == NULL) return "--:--";
  char buf[6];
  snprintf(buf, 6, "%02d:%02d", ti->tm_hour, ti->tm_min);
  return String(buf);
}
String epochToDateStr(unsigned long epoch) {
  time_t t = (time_t)epoch;
  struct tm *ti = localtime(&t);
  if (ti == NULL) return "--/--";
  char buf[6];
  snprintf(buf, 6, "%02d/%02d", ti->tm_mday, ti->tm_mon + 1);
  return String(buf);
}

// ========== WEB ==========
void handleRoot() { server.send(200, "text/html", gerarHTML()); }

void handleConfigPage() {
  server.send(200, "text/html", R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Configuração - Estação Meteorológica</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:'Segoe UI',sans-serif;background:#0a0a1a;color:#e0e0e0;padding:16px}
.container{max-width:600px;margin:0 auto}
h1{text-align:center;font-weight:300;font-size:1.6em;background:linear-gradient(90deg,#00d2ff,#3a7bd5);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:16px}
.section{background:rgba(255,255,255,0.03);border-radius:10px;padding:14px;margin-bottom:12px;border:1px solid rgba(255,255,255,0.06)}
.section h2{font-size:1em;color:#00d2ff;margin-bottom:10px;font-weight:400}
label{display:block;font-size:0.8em;color:#888;margin-top:8px;margin-bottom:2px}
input{width:100%;padding:8px 10px;border-radius:6px;border:1px solid rgba(255,255,255,0.1);background:rgba(255,255,255,0.05);color:#e0e0e0;font-size:0.9em;outline:none}
input:focus{border-color:#00d2ff}
.btn{display:inline-block;padding:8px 18px;border:none;border-radius:6px;cursor:pointer;font-size:0.85em;margin-top:10px;color:#fff}
.btn-primary{background:linear-gradient(90deg,#00d2ff,#3a7bd5)}
.btn-danger{background:#d32f2f}
.btn-warning{background:#f57c00}
.btn-sm{padding:5px 12px;font-size:0.75em;margin:2px}
.msg{padding:8px;border-radius:6px;margin:8px 0;font-size:0.8em;display:none}
.msg.ok{background:rgba(0,230,118,0.15);color:#00e676;display:block}
.msg.err{background:rgba(211,47,47,0.15);color:#ff5252;display:block}
a{color:#00d2ff;text-decoration:none;font-size:0.85em}
.mt{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}
</style>
</head>
<body>
<div class="container">
<h1>&#9881; Configurações</h1>
<div id="msg" class="msg"></div>
<form id="configForm">
<div class="section"><h2>Wi-Fi</h2>
<label>SSID</label><input type="text" id="wifi_ssid" name="wifi_ssid">
<label>Senha</label><input type="password" id="wifi_pass" name="wifi_pass">
</div>
<div class="section"><h2>ThingSpeak</h2>
<label>API Key</label><input type="text" id="ts_key" name="ts_key">
<label>Intervalo (min)</label><input type="number" id="ts_interval" name="ts_interval" min="1" max="60">
</div>
<div class="section"><h2>Gatilho de Chuva</h2>
<label>Umidade minima (%)</label><input type="number" id="rain_threshold" name="rain_threshold" min="50" max="100">
</div>
<button type="submit" class="btn btn-primary">Salvar</button>
</form>
<div class="section"><h2>Reset</h2>
<div class="mt">
<button class="btn btn-warning btn-sm" onclick="resetAction('samples')">Resetar Amostras</button>
<button class="btn btn-warning btn-sm" onclick="resetAction('forecast')">Resetar Tabela</button>
<button class="btn btn-danger btn-sm" onclick="resetAction('all')">Resetar Tudo</button>
</div>
</div>
<p style="text-align:center;margin-top:12px"><a href="/">&larr; Voltar</a></p>
</div>
<script>
function showMsg(t,c){document.getElementById('msg').textContent=t;document.getElementById('msg').className='msg '+c;}
document.getElementById('configForm').addEventListener('submit',function(e){
  e.preventDefault();
  fetch('/api/config',{method:'POST',body:new URLSearchParams(new FormData(this))})
  .then(r=>r.json()).then(d=>{if(d.success)showMsg('Salvo!','ok');else showMsg('Erro','err');}).catch(()=>showMsg('Erro conexao','err'));
});
function resetAction(t){
  if(!confirm('Resetar '+t+'?'))return;
  fetch('/api/reset_'+t,{method:'POST'}).then(r=>r.json()).then(d=>{if(d.success)showMsg('Reset OK','ok');else showMsg('Erro','err');}).catch(()=>showMsg('Erro','err'));
}
fetch('/api/config').then(r=>r.json()).then(d=>{
  document.getElementById('wifi_ssid').value=d.wifi_ssid;
  document.getElementById('wifi_pass').value=d.wifi_pass;
  document.getElementById('ts_key').value=d.ts_key;
  document.getElementById('ts_interval').value=d.ts_interval;
  document.getElementById('rain_threshold').value=d.rain_threshold;
}).catch(()=>{});
</script>
</body>
</html>
)rawliteral");
}

void handleApiConfigGet() {
  String json = "{";
  json += "\"wifi_ssid\":\"" + String(cfg.wifi_ssid) + "\",";
  json += "\"wifi_pass\":\"" + String(cfg.wifi_pass) + "\",";
  json += "\"ts_key\":\"" + String(cfg.ts_key) + "\",";
  json += "\"ts_interval\":" + String(cfg.ts_interval_ms / 60000) + ",";
  json += "\"rain_threshold\":" + String(cfg.rain_threshold, 0);
  json += "}";
  server.send(200, "application/json", json);
}

void handleApiConfig() {
  if (server.hasArg("wifi_ssid")) {
    String ssid = server.arg("wifi_ssid");
    String pass = server.arg("wifi_pass");
    String tsk = server.arg("ts_key");
    String tsint = server.arg("ts_interval");
    String rth = server.arg("rain_threshold");
    ssid.toCharArray(cfg.wifi_ssid, 64);
    pass.toCharArray(cfg.wifi_pass, 64);
    tsk.toCharArray(cfg.ts_key, 32);
    cfg.ts_interval_ms = tsint.toInt() * 60000;
    if (cfg.ts_interval_ms < 60000) cfg.ts_interval_ms = 60000;
    cfg.rain_threshold = rth.toFloat();
    if (cfg.rain_threshold < 50) cfg.rain_threshold = 50;
    if (cfg.rain_threshold > 100) cfg.rain_threshold = 100;
    salvarConfig();
    // Reconecta WiFi com novas credenciais
    WiFi.disconnect(false);
    WiFi.mode(WIFI_STA);
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    int tent = 0;
    while (WiFi.status() != WL_CONNECTED && tent < 20) {
      delay(250);
      tent++;
    }
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.mode(WIFI_AP);
      WiFi.softAP("Estacao-Meteo", "meteocfg");
    }
    server.send(200, "application/json", "{\"success\":true}");
  } else {
    server.send(400, "application/json", "{\"success\":false,\"error\":\"missing fields\"}");
  }
}

void handleApiResetSamples() {
  prefs.begin("hist", false); prefs.remove("data"); prefs.remove("count"); prefs.remove("head"); prefs.end();
  hist_count = 0; hist_head = 0;
  server.send(200, "application/json", "{\"success\":true}");
}
void handleApiResetForecast() {
  prefs.begin("forecast", false); prefs.remove("data"); prefs.remove("count"); prefs.remove("head"); prefs.remove("base_epoch"); prefs.end();
  forecast_count = 0; forecast_head = 0; forecast_base_epoch = 0;
  server.send(200, "application/json", "{\"success\":true}");
}
void handleApiResetAll() {
  limparDados();
  server.send(200, "application/json", "{\"success\":true}");
}

void handleData() {
  unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;
  String json = "{";
  json += "\"temp\":" + String(lastT, 1) + ",";
  json += "\"pressure\":" + String(lastP, 1) + ",";
  json += "\"humidity\":" + String(lastUR, 1) + ",";
  json += "\"iwv\":" + String(estimarIWV(lastT, lastUR, lastP), 2) + ",";
  json += "\"wind\":" + String(estimarVento((hist_count > 1 ? (lastP - history[(hist_head - 2 + HISTORY_SIZE) % HISTORY_SIZE].P) / 10 : 0), lastP, lastT), 1) + ",";
  json += "\"density\":" + String(estimarDensidade(lastP, lastT, lastUR), 3) + ",";
  json += "\"rain_now\":" + String(detectarChuvaPorUmidade() ? "true" : "false") + ",";
  json += "\"epoch\":" + String(epoch_now) + ",";
  json += "\"patterns\":{";
  json += "\"picoT\":" + String(patterns.picoT) + ",";
  json += "\"minP\":" + String(patterns.minP) + ",";
  json += "\"minUR\":" + String(patterns.minUR) + ",";
  json += "\"aumentoVento\":" + String(patterns.aumentoVento) + ",";
  json += "\"flutuacaoIWV\":" + String(patterns.flutuacaoIWV) + ",";
  json += "\"preSquallMesolow\":" + String(patterns.preSquallMesolow) + ",";
  json += "\"mesohigh\":" + String(patterns.mesohigh) + ",";
  json += "\"wakeLow\":" + String(patterns.wakeLow) + ",";
  json += "\"aumentoIWV\":" + String(patterns.aumentoIWV) + ",";
  json += "\"tendenciaPressaoQueda\":" + String(patterns.tendenciaPressaoQueda) + ",";
  json += "\"umidadeAltaSustentada\":" + String(patterns.umidadeAltaSustentada);
  json += "},";
  json += "\"prob\":[";
  for (int i = 0; i < 7; i++) { json += String(prob[i], 0); if (i < 6) json += ","; }
  json += "],";
  json += "\"samples\":" + String(hist_count) + ",";
  // Verificação
  json += "\"verify\":{";
  json += "\"hit30\":" + String(verif.hit_30min) + ",";
  json += "\"tot30\":" + String(verif.total_30min) + ",";
  json += "\"hit3\":" + String(verif.hit_3h) + ",";
  json += "\"tot3\":" + String(verif.total_3h) + ",";
  json += "\"hit6\":" + String(verif.hit_6h) + ",";
  json += "\"tot6\":" + String(verif.total_6h);
  json += "},";
  // Acumulado de chuva
  json += "\"daily_rain\":[";
  for (int i = 0; i < 5; i++) { json += String(daily_rain[i], 2); if (i < 4) json += ","; }
  json += "],";
  json += "\"yesterday_rain\":[";
  for (int i = 0; i < 5; i++) { json += String(yesterday_rain[i], 2); if (i < 4) json += ","; }
  json += "],";
  json += "\"rain_threshold\":" + String(cfg.rain_threshold, 0) + ",";
  // ThingSpeak status
  unsigned long now_ms = millis();
  unsigned long ts_remaining = (now_ms - lastTS >= cfg.ts_interval_ms) ? 0 : (cfg.ts_interval_ms - (now_ms - lastTS));
  json += "\"ts_next\":" + String(epoch_now + ts_remaining / 1000) + ",";
  json += "\"ts_interval\":" + String(cfg.ts_interval_ms / 60000) + ",";
  json += "\"ts_key_set\":" + String(strlen(cfg.ts_key) > 0 ? "true" : "false") + ",";
  json += "\"wifi_ok\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  // Tabela de previsões
  json += "\"forecast\":[";
  int n = min(forecast_count, 24);
  int start = (forecast_head - n + FORECAST_TABLE_SIZE) % FORECAST_TABLE_SIZE;
  for (int i = 0; i < n; i++) {
    int idx = (start + i) % FORECAST_TABLE_SIZE;
    unsigned long entry_epoch = forecast_base_epoch + (unsigned long)i * 600;
    if (i > 0) json += ",";
    json += "{";
    json += "\"t\":" + String(entry_epoch) + ",";
    json += "\"p\":[";
    for (int j = 0; j < 7; j++) { json += String(forecastTable[idx].prob[j], 0); if (j < 6) json += ","; }
    json += "],";
    json += "\"rain\":" + String(forecastTable[idx].rain_detected);
    json += "}";
  }
  json += "]";
  json += "}";
  server.send(200, "application/json", json);
}

String gerarHTML() {
  String page = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Previsão de Chuva - Estação Avançada</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:'Segoe UI',sans-serif;background:#0a0a1a;color:#e0e0e0;padding:16px}
.container{max-width:1100px;margin:0 auto}
h1{text-align:center;font-weight:300;font-size:1.8em;background:linear-gradient(90deg,#00d2ff,#3a7bd5);-webkit-background-clip:text;-webkit-text-fill-color:transparent}
.sub{text-align:center;font-size:0.75em;color:#666;margin-bottom:10px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:6px}
.card{flex:1;min-width:70px;background:rgba(255,255,255,0.04);border-radius:10px;padding:8px 6px;text-align:center;border:1px solid rgba(255,255,255,0.06)}
.card .label{font-size:0.6em;color:#888;text-transform:uppercase}
.card .value{font-size:1.1em;font-weight:600}
.card.rain-active{border-color:#00e676;background:rgba(0,230,118,0.08)}
.patterns{display:flex;flex-wrap:wrap;gap:3px;margin:4px 0;justify-content:center}
.pat{background:rgba(255,255,255,0.05);border-radius:4px;padding:2px 6px;font-size:0.65em;border:1px solid rgba(255,255,255,0.05)}
.pat.active{background:rgba(0,210,255,0.2);border-color:#00d2ff;color:#00d2ff}
.prob-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(80px,1fr));gap:4px;margin:6px 0}
.prob-item{background:rgba(255,255,255,0.03);border-radius:8px;padding:4px;text-align:center}
.prob-item .label{font-size:0.55em;color:#888}
.prob-bar{height:14px;background:rgba(255,255,255,0.06);border-radius:10px;overflow:hidden;margin:2px 0}
.prob-fill{height:100%;border-radius:10px;background:linear-gradient(90deg,#00d2ff,#3a7bd5);transition:width 0.5s}
.prob-val{font-size:0.85em;font-weight:600}
.section-title{font-size:0.85em;color:#00d2ff;margin:10px 0 4px;font-weight:300;border-bottom:1px solid rgba(0,210,255,0.15);padding-bottom:2px}
.verify-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:6px 0}
.verify-item{background:rgba(255,255,255,0.03);border-radius:6px;padding:6px;text-align:center}
.verify-item .label{font-size:0.55em;color:#888}
.verify-item .value{font-size:1.1em;font-weight:600}
.verify-item .sub{font-size:0.6em;color:#555;margin-top:1px}
.rain-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:4px;margin:6px 0}
.rain-card{background:rgba(255,255,255,0.03);border-radius:6px;padding:4px 6px;text-align:center}
.rain-card .label{font-size:0.55em;color:#888}
.rain-card .value{font-size:0.85em;font-weight:600;color:#00e676}
.rain-card .yesterday{font-size:0.6em;color:#555}
.table-wrap{overflow-x:auto;margin:6px 0;border-radius:8px;border:1px solid rgba(255,255,255,0.05)}
table{width:100%;border-collapse:collapse;font-size:0.65em;font-family:'Consolas','Courier New',monospace}
th{background:#1a1a2e;color:#00d2ff;padding:3px 5px;text-align:center;border-bottom:1px solid rgba(255,255,255,0.08);white-space:nowrap}
td{padding:2px 4px;text-align:center;border-bottom:1px solid rgba(255,255,255,0.02);white-space:nowrap}
.rain-true{color:#00e676;font-weight:bold}
.footer{display:flex;gap:6px;flex-wrap:wrap;font-size:0.6em;color:#555;margin-top:6px;justify-content:center}
.footer span{background:rgba(255,255,255,0.03);padding:2px 8px;border-radius:4px}
.footer a{color:#00d2ff;text-decoration:none}
@media(max-width:600px){.card{min-width:50px;padding:4px}.card .value{font-size:0.9em}.verify-grid{grid-template-columns:repeat(3,1fr)}}
</style>
</head>
<body>
<div class="container">
<h1>&#9925; Previsão de Chuva</h1>
<div class="sub">Padrões micro/meso/macro &bull; Verificação de acerto &bull; Acumulado diário</div>
<div class="row">
  <div class="card"><div class="label">Temp</div><div class="value" id="temp">--<span> °C</span></div></div>
  <div class="card" id="humCard"><div class="label">Umidade</div><div class="value" id="hum">--<span> %</span></div></div>
  <div class="card"><div class="label">Pressão</div><div class="value" id="pres">--<span> hPa</span></div></div>
  <div class="card"><div class="label">Vento</div><div class="value" id="wind">--<span> m/s</span></div></div>
  <div class="card"><div class="label">IWV</div><div class="value" id="iwv">--<span> mm</span></div></div>
  <div class="card"><div class="label">Densidade</div><div class="value" id="dens">--<span> kg/m³</span></div></div>
</div>
<div class="patterns" id="patterns"></div>
<div class="prob-grid" id="probGrid"></div>

<div class="section-title">&#9989; Taxa de Acerto das Previsões</div>
<div class="verify-grid">
  <div class="verify-item"><div class="label">30 min</div><div class="value" id="v30">--</div><div class="sub" id="v30sub">0/0 previsões</div></div>
  <div class="verify-item"><div class="label">3 horas</div><div class="value" id="v3">--</div><div class="sub" id="v3sub">0/0 previsões</div></div>
  <div class="verify-item"><div class="label">6 horas</div><div class="value" id="v6">--</div><div class="sub" id="v6sub">0/0 previsões</div></div>
</div>

<div class="section-title">&#9748; Acumulado de Chuva (mm) - Hoje</div>
<div class="rain-grid" id="rainGrid"></div>

<div class="section-title" style="margin-top:4px">&#128200; ThingSpeak</div>
<div class="verify-grid" style="grid-template-columns:repeat(3,1fr);margin:4px 0">
  <div class="verify-item"><div class="label">Status</div><div class="value" id="tsStatus" style="font-size:0.9em">--</div></div>
  <div class="verify-item"><div class="label">Proximo envio</div><div class="value" id="tsCountdown" style="font-size:0.9em">--</div></div>
  <div class="verify-item"><div class="label">WiFi</div><div class="value" id="tsWifi" style="font-size:0.9em">--</div></div>
</div>

<div class="table-wrap"><table><thead><tr><th>Hora</th><th>30min</th><th>1h</th><th>2h</th><th>3h</th><th>6h</th><th>8h</th><th>10h</th><th>Chuva</th></tr></thead><tbody id="forecastBody"></tbody></table></div>
<div class="footer">
  <span>Amostras: <span id="samples">0</span></span>
  <span>Limiar: <span id="rainTh">--</span>%</span>
  <span>Atualizado: <span id="uptime">--</span></span>
  <span><a href="/config">&#9881; Config</a></span>
</div>
</div>
<script>
const labels=['30min','1h','2h','3h','6h','8h','10h'];
const modelNames=['Humidade','IWV','Pressão','Combinado','Empírico'];
const patKeys=['picoT','minP','minUR','aumentoVento','flutuacaoIWV','preSquallMesolow','mesohigh','wakeLow','aumentoIWV','tendenciaPressaoQueda','umidadeAltaSustentada'];
const patNames=['Pico T','Min P','Min UR','Vento↑','Flut IWV','Pré-Squall','Mesohigh','Wake Low','Aum IWV','Tend P↓','UR alta'];

function updateUI(d){
  document.getElementById('temp').innerHTML=d.temp.toFixed(1)+'<span> °C</span>';
  document.getElementById('hum').innerHTML=d.humidity.toFixed(1)+'<span> %</span>';
  document.getElementById('pres').innerHTML=d.pressure.toFixed(1)+'<span> hPa</span>';
  document.getElementById('wind').innerHTML=d.wind.toFixed(1)+'<span> m/s</span>';
  document.getElementById('iwv').innerHTML=d.iwv.toFixed(1)+'<span> mm</span>';
  document.getElementById('dens').innerHTML=d.density.toFixed(3)+'<span> kg/m³</span>';
  document.getElementById('rainTh').textContent=d.rain_threshold;
  const humCard=document.getElementById('humCard');
  if(d.rain_now){humCard.classList.add('rain-active');}else{humCard.classList.remove('rain-active');}

  let patHtml='';
  patKeys.forEach((k,i)=>{
    let active=d.patterns[k]?'active':'';
    patHtml+='<span class="pat '+active+'">'+patNames[i]+'</span>';
  });
  document.getElementById('patterns').innerHTML=patHtml;

  let probHtml='';
  for(let i=0;i<7;i++){
    let p=d.prob[i]||0;
    probHtml+='<div class="prob-item"><div class="label">'+labels[i]+'</div><div class="prob-bar"><div class="prob-fill" style="width:'+p+'%"></div></div><div class="prob-val">'+Math.round(p)+'%</div></div>';
  }
  document.getElementById('probGrid').innerHTML=probHtml;
  document.getElementById('samples').textContent=d.samples;

  // Verification
  const v=d.verify;
  const p30=v.tot30>0?(v.hit30/v.tot30*100).toFixed(0):'--';
  const p3=v.tot3>0?(v.hit3/v.tot3*100).toFixed(0):'--';
  const p6=v.tot6>0?(v.hit6/v.tot6*100).toFixed(0):'--';
  document.getElementById('v30').textContent=p30+'%';
  document.getElementById('v30sub').textContent=v.hit30+'/'+v.tot30+' acertos';
  document.getElementById('v3').textContent=p3+'%';
  document.getElementById('v3sub').textContent=v.hit3+'/'+v.tot3+' acertos';
  document.getElementById('v6').textContent=p6+'%';
  document.getElementById('v6sub').textContent=v.hit6+'/'+v.tot6+' acertos';

  // Rain accumulation
  let rainHtml='';
  for(let i=0;i<5;i++){
    let val=d.daily_rain[i]||0;
    let yest=d.yesterday_rain[i]||0;
    rainHtml+='<div class="rain-card"><div class="label">'+modelNames[i]+'</div><div class="value">'+val.toFixed(1)+' mm</div><div class="yesterday">Ontem: '+yest.toFixed(1)+' mm</div></div>';
  }
  document.getElementById('rainGrid').innerHTML=rainHtml;

  // Forecast table
  let tbl='';
  if(d.forecast){
    d.forecast.forEach(f=>{
      let t=new Date((f.t)*1000);
      let hora=t.toLocaleTimeString('pt-BR',{hour:'2-digit',minute:'2-digit'});
      tbl+='<tr><td>'+hora+'</td>';
      f.p.forEach(p=>{tbl+='<td>'+Math.round(p)+'%</td>';});
      tbl+='<td class="'+(f.rain?'rain-true':'')+'">'+(f.rain?'✔ Sim':'Não')+'</td></tr>';
    });
  }
  document.getElementById('forecastBody').innerHTML=tbl;
  document.getElementById('uptime').textContent=new Date().toLocaleTimeString();

  // ThingSpeak countdown
  const tsStat=document.getElementById('tsStatus');
  const tsCd=document.getElementById('tsCountdown');
  const tsWifi=document.getElementById('tsWifi');
  tsWifi.textContent=d.wifi_ok?'OK':'Offline';
  tsWifi.style.color=d.wifi_ok?'#00e676':'#ff5252';
  if(d.ts_key_set&&d.wifi_ok){
    tsStat.textContent='Ativo';
    tsStat.style.color='#00e676';
    let sec=Math.max(0,Math.round((d.ts_next-Date.now()/1000)));
    let m=Math.floor(sec/60), s=sec%60;
    tsCd.textContent=m+'m '+s+'s';
  }else{
    tsStat.textContent=d.ts_key_set?'Aguardando WiFi':'Sem API Key';
    tsStat.style.color='#ffa726';
    tsCd.textContent='--';
  }
}

function fetchData(){fetch('/data').then(r=>r.json()).then(updateUI).catch(()=>{});}
fetchData();
setInterval(fetchData, 2000);
</script>
</body>
</html>
)rawliteral";
  return page;
}
