/*
 * Estacao Meteorologica por Reconstrucao Termodinamica
 * ESP32 + BME280
 * Modelos matematicos integrados (sem IA/TinyML):
 *   - Subvariaveis termodinamicas (es, ea, rho_v, Td, rho)
 *   - Filtro de mare barometrica (S1, S2)
 *   - Velocidade do vento (flutuacoes de pressao 1Hz)
 *   - Direcao do vento (advecao termica)
 *   - Deteccao e taxa de precipitacao
 *   - Previsao Zambretti + gradientes de saturacao
 *   - Cobertura de nuvens (Sundqvist, Slingo, DTR)
 * Salvamento em NVS a cada 10 min
 * Envio para TagoIO
 * Web UI embarcada
 */

#define _USE_MATH_DEFINES
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
#include <cmath>

// ======================== CONSTANTES ========================

#define BME280_ADDR 0x76
#define RD 287.05
#define RV 461.495

// Intervalos de tempo (ms)
#define FAST_SAMPLE_MS 1000
#define COMPRESS_INTERVAL 10
#define COMPRESSED_SIZE 360
#define MODEL_INTERVAL_MS 60000
#define NVS_SAVE_INTERVAL_MS 600000
#define WIND_BUFFER_SIZE 600

#define DEFAULT_SSID "brisa-4027989"
#define DEFAULT_PASS "lcja3298x"
#define DEFAULT_TAGO_TOKEN ""
#define DEFAULT_TAGO_INTERVAL 300000
#define DEFAULT_ALTITUDE 100.0
#define DEFAULT_LATITUDE -23.55

// Coeficientes dos modelos
#define A_S1 0.4
#define A_S2 1.0
#define PHI_1 5.0
#define PHI_2 9.7
#define ALPHA_WIND 1.8
#define CCAL_WIND 0.5
#define RH_CRIT 0.70f
#define BETA_PRECIP 2.5
#define LAMBDA_RAIN 0.15
#define KT_DTR 0.16
#define GAMMA_CLOUD 0.8

// ======================== ESTRUTURAS ========================

struct Calib {
  uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
  uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4;
  int16_t dig_P5; int16_t dig_P6; int16_t dig_P7; int16_t dig_P8; int16_t dig_P9;
  uint8_t  dig_H1; int16_t dig_H2; uint8_t  dig_H3; int16_t dig_H4; int16_t dig_H5; int8_t dig_H6;
} calib;
int32_t t_fine;

struct AppConfig {
  char wifi_ssid[64];
  char wifi_pass[64];
  char tago_token[64];
  unsigned long tago_interval_ms;
  float altitude;
  float latitude;
  unsigned long time_base_epoch;
  unsigned long time_base_ms;
} cfg;

struct CompressedSample {
  float P, T, UR;
};

// ======================== VARIAVEIS GLOBAIS ========================

WebServer server(80);
Preferences prefs;

// Buffer de historico comprimido (1 sample a cada ~100s = 10h total)
CompressedSample compHist[COMPRESSED_SIZE];
int compHead = 0;
int compCount = 0;
float compAccP = 0, compAccT = 0, compAccUR = 0;
int compAccCount = 0;

// Buffer de pressao para vento (1Hz, 10min)
float windPressBuffer[WIND_BUFFER_SIZE];
int windHead = 0;
int windCount = 0;

// Estado do modelo DTR
float dailyTmax = -100.0;
float dailyTmin = 100.0;
unsigned long dayStartMs = 0;

// Leituras atuais
float lastP, lastT, lastUR;
float lastP0;
unsigned long lastFastRead = 0;
unsigned long lastModelRun = 0;
unsigned long lastNvsSave = 0;
unsigned long bootTime = 0;
unsigned long lastTagoSend = 0;
int tagoSuccessCount = 0, tagoFailCount = 0;
bool tagoConnected = false;

// Historico de derivadas (filtro EMA)
float dTdt = 0, dRHdt = 0, dPdt = 0;
float dRhodt_v = 0;
float dTTd_dt = 0;
float prevT, prevRH, prevP, prevRho_v, prevTTd;

// Resultados dos modelos
float e_s = 0, e_a = 0, rho_v = 0, Td = 0, rho = 0;
float Ptide = 0, Pcorrected = 0, deltaP3h = 0;
float sigmaP = 0, vWind = 0;
float windDirDeg = 0;
bool rainDetected = false;
float rainRate = 0;
float zambrettiProb = 0;
float satGradProb = 0;
float ccSundqvist = 0, ccSlingo = 0, ccDTR = 0;
float probRain30m = 0, probRain1h = 0, probRain3h = 0;

// ======================== PROTOTIPOS ========================

bool  lerCoeficientes();
float compensarT(int32_t);
float compensarP(int32_t);
float compensarH(int32_t);
bool  lerBME280(float&, float&, float&);

float calcEs(float T);
float calcEa(float T, float UR);
float calcRhoV(float T, float UR);
float calcTd(float T, float UR);
float calcRho(float P, float T);
float calcP0(float P, float T, float h);
float calcPtide(float hourLocal);
float calcSigmaP();
float calcVento(float sigma, float dens);
float calcDTR(float tmax, float tmin, int doy, float lat);
float sundqvistCC(float rh);
float slingoCC(float rh);

void carregarConfig();
void salvarConfig();
void salvarNvsState();
void carregarNvsState();
void salvarTimeBase();

void enviarTagoIO();
String epochToTimeStr(unsigned long);
void handleRoot();
void handleConfigPage();
void handleApiConfigGet();
void handleApiConfig();
void handleData();
String gerarHTML();

// Amplitude termica diaria - radiacao extraterrestre simplificada
float calcRa(int doy, float latDeg);

// ======================== FUNCOES TERMODINAMICAS ========================

float calcEs(float T) {
  return 0.6112 * exp((17.67 * T) / (T + 243.5));
}

float calcEa(float T, float UR) {
  return (UR / 100.0) * calcEs(T);
}

float calcRhoV(float T, float UR) {
  float ea = calcEa(T, UR);
  return 216.7 * ea / (T + 273.15);
}

float calcTd(float T, float UR) {
  float alpha = (17.27 * T) / (237.7 + T) + log(UR / 100.0);
  return (237.7 * alpha) / (17.27 - alpha);
}

float calcRho(float P, float T) {
  return (P * 100.0) / (RD * (T + 273.15));
}

float calcP0(float P, float T, float h) {
  return P * pow(1.0 - (0.0065 * h) / (T + 273.15 + 0.0065 * h), -5.257);
}

// ======================== FILTRO DE MARE BAROMETRICA ========================

float calcPtide(float hourLocal) {
  float t = hourLocal;
  return A_S1 * cos(2.0 * M_PI / 24.0 * (t - PHI_1))
       + A_S2 * cos(4.0 * M_PI / 24.0 * (t - PHI_2));
}

// ======================== VELOCIDADE DO VENTO ========================

float calcSigmaP() {
  if (windCount < 2) return 0;
  float sum = 0, sumSq = 0;
  int n = min(windCount, WIND_BUFFER_SIZE);
  for (int i = 0; i < n; i++) {
    int idx = (windHead - n + i + WIND_BUFFER_SIZE) % WIND_BUFFER_SIZE;
    sum += windPressBuffer[idx];
  }
  float mean = sum / n;
  for (int i = 0; i < n; i++) {
    int idx = (windHead - n + i + WIND_BUFFER_SIZE) % WIND_BUFFER_SIZE;
    float d = windPressBuffer[idx] - mean;
    sumSq += d * d;
  }
  return sqrt(sumSq / (n - 1));
}

float calcVento(float sigma, float dens) {
  if (sigma <= 0 || dens <= 0) return 0;
  return CCAL_WIND * pow(sigma / dens, 1.0 / ALPHA_WIND);
}

// ======================== DIREcaO DO VENTO (ADVECcaO) ========================

float calcularDirecaoVento(float dT, float dP) {
  if (dT < -0.01 && dP > 0.01) return 180.0;
  if (dT > 0.01 && dP < -0.01) return 0.0;
  return -1.0;
}

// ======================== COBERTURA DE NUVENS ========================

float sundqvistCC(float rh) {
  float rhFrac = rh / 100.0;
  float x = min(1.0f, max(rhFrac, RH_CRIT));
  float denom = 1.0 - x;
  if (denom <= 0.001f) return 1.0f;
  float cc = 1.0f - (1.0f - RH_CRIT) / denom;
  if (cc < 0) cc = 0;
  if (cc > 1) cc = 1;
  return cc;
}

float slingoCC(float rh) {
  float rhFrac = rh / 100.0;
  float x = min(1.0f, max(rhFrac, RH_CRIT));
  float num = x - RH_CRIT;
  float denom = 1.0f - RH_CRIT;
  if (denom <= 0) return 0;
  float ratio = num / denom;
  if (ratio < 0) ratio = 0;
  if (ratio > 1) ratio = 1;
  return ratio * ratio;
}

// Radiação extraterrestre (MJ/m2/dia) - Allen et al. 1998
float calcRa(int doy, float latDeg) {
  float phi = latDeg * M_PI / 180.0;
  float delta = 0.4093 * sin(2.0 * M_PI * (284.0 + doy) / 365.0);
  float wsArg = -tan(phi) * tan(delta);
  if (wsArg < -1.0f) wsArg = -1.0f;
  if (wsArg > 1.0f) wsArg = 1.0f;
  float ws = acos(wsArg);
  float dr = 1.0 + 0.033 * cos(2.0 * M_PI * doy / 365.0);
  float Gsc = 0.0820;
  float Ra = (24.0 * 60.0 / M_PI) * Gsc * dr
           * (ws * sin(phi) * sin(delta) + cos(phi) * cos(delta) * sin(ws));
  return Ra; // MJ/m2/dia
}

float calcRs(float tmax, float tmin, float Ra) {
  float dtr = tmax - tmin;
  if (dtr < 0.1) dtr = 0.1;
  return KT_DTR * sqrt(dtr) * Ra;
}

float calcDTRcloud(float Rs, float Rso) {
  if (Rso <= 0) return 0;
  float cc = 1.0f - GAMMA_CLOUD * (Rs / Rso);
  if (cc < 0) cc = 0;
  if (cc > 1) cc = 1;
  return cc;
}

// ======================== BME280 ========================

bool lerCoeficientes() {
  uint8_t data[26];
  Wire.beginTransmission(BME280_ADDR); Wire.write(0x88);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(BME280_ADDR, 24);
  for (int i = 0; i < 24; i++) data[i] = Wire.read();
  calib.dig_T1 = (data[1]<<8)|data[0]; calib.dig_T2 = (data[3]<<8)|data[2]; calib.dig_T3 = (data[5]<<8)|data[4];
  calib.dig_P1 = (data[7]<<8)|data[6]; calib.dig_P2 = (data[9]<<8)|data[8]; calib.dig_P3 = (data[11]<<8)|data[10];
  calib.dig_P4 = (data[13]<<8)|data[12]; calib.dig_P5 = (data[15]<<8)|data[14]; calib.dig_P6 = (data[17]<<8)|data[16];
  calib.dig_P7 = (data[19]<<8)|data[18]; calib.dig_P8 = (data[21]<<8)|data[20]; calib.dig_P9 = (data[23]<<8)|data[22];
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xA1); Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 1); calib.dig_H1 = Wire.read();
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xE1); Wire.endTransmission();
  Wire.requestFrom(BME280_ADDR, 7);
  for (int i = 0; i < 7; i++) data[i] = Wire.read();
  calib.dig_H2 = (data[1]<<8)|data[0]; calib.dig_H3 = data[2];
  calib.dig_H4 = (data[3]<<4)|(data[4]&0x0F); calib.dig_H5 = (data[5]<<4)|(data[4]>>4);
  calib.dig_H6 = (int8_t)data[6];
  return true;
}

bool lerBME280(float &p, float &t, float &ur) {
  Wire.beginTransmission(BME280_ADDR); Wire.write(0xF7);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(BME280_ADDR, 8);
  if (Wire.available() < 8) return false;
  uint32_t p_msb=Wire.read(),p_lsb=Wire.read(),p_xlsb=Wire.read();
  uint32_t t_msb=Wire.read(),t_lsb=Wire.read(),t_xlsb=Wire.read();
  uint32_t h_msb=Wire.read(),h_lsb=Wire.read();
  int32_t adc_P=(p_msb<<12)|(p_lsb<<4)|(p_xlsb>>4);
  int32_t adc_T=(t_msb<<12)|(t_lsb<<4)|(t_xlsb>>4);
  int32_t adc_H=(h_msb<<8)|h_lsb;
  t=compensarT(adc_T); p=compensarP(adc_P); ur=compensarH(adc_H);
  return true;
}

float compensarT(int32_t adc_T) {
  int32_t v1=((((adc_T>>3)-((int32_t)calib.dig_T1<<1)))*((int32_t)calib.dig_T2))>>11;
  int32_t v2=(((((adc_T>>4)-((int32_t)calib.dig_T1))*((adc_T>>4)-((int32_t)calib.dig_T1)))>>12)*((int32_t)calib.dig_T3))>>14;
  t_fine=v1+v2; return (float)((t_fine*5+128)>>8)/100.0;
}

float compensarP(int32_t adc_P) {
  int64_t v1,v2,p; v1=((int64_t)t_fine)-128000;
  v2=v1*v1*(int64_t)calib.dig_P6; v2=v2+((v1*(int64_t)calib.dig_P5)<<17); v2=v2+(((int64_t)calib.dig_P4)<<35);
  v1=((v1*v1*(int64_t)calib.dig_P3)>>8)+((v1*(int64_t)calib.dig_P2)<<12);
  v1=((((((int64_t)1)<<47)+v1))*((int64_t)calib.dig_P1))>>33; if(v1==0)return 0;
  p=1048576-adc_P; p=(((p<<31)-v2)*3125)/v1;
  v1=(((int64_t)calib.dig_P9)*(p>>13)*(p>>13))>>25; v2=(((int64_t)calib.dig_P8)*p)>>19;
  p=((p+v1+v2)>>8)+(((int64_t)calib.dig_P7)<<4); return (float)p/256.0/100.0;
}

float compensarH(int32_t adc_H) {
  int32_t v=(t_fine-76800);
  v=(((((adc_H<<14)-(((int32_t)calib.dig_H4)<<20)-(((int32_t)calib.dig_H5)*v))+16384)>>15)*
    (((((((v*((int32_t)calib.dig_H6))>>10)*(((v*((int32_t)calib.dig_H3))>>11)+32768))>>10)+2097152)*((int32_t)calib.dig_H2)+8192)>>14));
  v=(v-(((((v>>15)*(v>>15))>>7)*((int32_t)calib.dig_H1))>>4));
  v=(v<0?0:(v>419430400?419430400:v)); return (float)(v>>12)/1024.0;
}

// ======================== MODELOS PRINCIPAIS ========================

void executarModelos() {
  unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;
  time_t t = (time_t)epoch_now;
  struct tm *ti = localtime(&t);
  float hourLocal = (ti != NULL) ? (float)(ti->tm_hour + ti->tm_min / 60.0) : 12.0;

  // Subvariaveis termodinamicas
  e_s = calcEs(lastT);
  e_a = calcEa(lastT, lastUR);
  rho_v = calcRhoV(lastT, lastUR);
  Td = calcTd(lastT, lastUR);
  rho = calcRho(lastP, lastT);
  lastP0 = calcP0(lastP, lastT, cfg.altitude);

  // Derivadas temporais (EMA com tau ~ 5 min = 5 amostras a 1min)
  float alphaEMA = 0.3;
  float currTd = Td;
  if (lastModelRun == 0) {
    prevT = lastT; prevRH = lastUR; prevP = lastP;
    prevRho_v = rho_v; prevTTd = lastT - currTd;
  }
  float dt = max(1.0f, (float)(MODEL_INTERVAL_MS / 1000));
  float rawDT = (lastT - prevT) / dt;
  float rawDRH = (lastUR - prevRH) / dt;
  float rawDP = (lastP - prevP) / dt;
  float rawDRhoV = (rho_v - prevRho_v) / dt;
  float rawDTTd = ((lastT - currTd) - prevTTd) / dt;
  dTdt = (1 - alphaEMA) * dTdt + alphaEMA * rawDT;
  dRHdt = (1 - alphaEMA) * dRHdt + alphaEMA * rawDRH;
  dPdt = (1 - alphaEMA) * dPdt + alphaEMA * rawDP;
  dRhodt_v = (1 - alphaEMA) * dRhodt_v + alphaEMA * rawDRhoV;
  dTTd_dt = (1 - alphaEMA) * dTTd_dt + alphaEMA * rawDTTd;
  prevT = lastT; prevRH = lastUR; prevP = lastP;
  prevRho_v = rho_v; prevTTd = lastT - currTd;

  // Mare barometrica
  Ptide = calcPtide(hourLocal);
  Pcorrected = lastP - Ptide;

  // DeltaP3h (usando historico comprimido: 18 amostras ~ 3h a 100s cada)
  deltaP3h = 0;
  if (compCount >= 18) {
    int idx = (compHead - 18 + COMPRESSED_SIZE) % COMPRESSED_SIZE;
    float pAnt = compHist[idx].P;
    float pAntCorr = pAnt - calcPtide(hourLocal - 3.0);
    deltaP3h = Pcorrected - pAntCorr;
  }

  // Velocidade do vento
  sigmaP = calcSigmaP();
  vWind = calcVento(sigmaP, rho);

  // Direcao do vento (adveccao)
  windDirDeg = calcularDirecaoVento(dTdt, dPdt);

  // Deteccao de chuva
  rainDetected = (lastUR >= 92.0 && (lastT - Td) <= 1.2 && lastP0 <= 1011.0);

  // Taxa de precipitacao
  float lnRH = log(lastUR / 100.0);
  if (lnRH > -0.001) lnRH = -0.001;
  rainRate = BETA_PRECIP * lnRH * dTdt * dRhodt_v;
  if (rainRate < 0) rainRate = 0;

  // Zambretti
  zambrettiProb = 50.0;
  if (deltaP3h <= -1.5) zambrettiProb = 85.0;
  else if (deltaP3h <= -0.5) zambrettiProb = 65.0;
  else if (deltaP3h >= 1.5) zambrettiProb = 20.0;
  else if (deltaP3h >= 0.5) zambrettiProb = 35.0;

  // Gradiente de saturacao (previsao sem pressao)
  float satTerm = pow(lastUR / 100.0, 2) * dRHdt * (-dTTd_dt);
  if (satTerm < 0) satTerm = 0;
  satGradProb = 1.0 - exp(-LAMBDA_RAIN * satTerm);
  satGradProb *= 100.0;

  // Probabilidades finais para horizontes
  probRain30m = (zambrettiProb * 0.5 + satGradProb * 0.5);
  probRain1h  = max(0.0f, probRain30m * 0.85f);
  probRain3h  = max(0.0f, probRain30m * 0.65f);

  // Cobertura de nuvens
  ccSundqvist = sundqvistCC(lastUR);
  ccSlingo = slingoCC(lastUR);

  if (ti != NULL) {
    int doy = ti->tm_yday + 1;
    float Ra = calcRa(doy, cfg.latitude);
    if (dailyTmax > -90 && dailyTmin < 90) {
      float Rs = calcRs(dailyTmax, dailyTmin, Ra);
      float Rso = Ra * (0.75 + 2e-5 * cfg.altitude);
      ccDTR = calcDTRcloud(Rs, Rso);
    }
  }
}

// ======================== PERSISTENCIA EM NVS ========================

void carregarConfig() {
  prefs.begin("config", true);
  cfg.time_base_epoch = prefs.getULong("tmbase", 0);
  cfg.time_base_ms = prefs.getULong("tmms", 0);
  cfg.altitude = prefs.getFloat("alt", DEFAULT_ALTITUDE);
  cfg.latitude = prefs.getFloat("lat", DEFAULT_LATITUDE);
  String t = prefs.getString("tagotok", DEFAULT_TAGO_TOKEN);
  t.toCharArray(cfg.tago_token, 64);
  cfg.tago_interval_ms = prefs.getULong("tagoint", DEFAULT_TAGO_INTERVAL);
  String ssid = prefs.getString("ssid", DEFAULT_SSID);
  String pass = prefs.getString("pass", DEFAULT_PASS);
  prefs.end();
  if (ssid.length()==0) ssid=DEFAULT_SSID;
  if (pass.length()==0) pass=DEFAULT_PASS;
  ssid.toCharArray(cfg.wifi_ssid,64);
  pass.toCharArray(cfg.wifi_pass,64);
  if (t.length()==0) cfg.tago_token[0]=0;
  if (cfg.tago_interval_ms < 60000) cfg.tago_interval_ms = 60000;
}

void salvarConfig() {
  prefs.begin("config", false);
  prefs.putString("ssid", String(cfg.wifi_ssid));
  prefs.putString("pass", String(cfg.wifi_pass));
  prefs.putString("tagotok", String(cfg.tago_token));
  prefs.putULong("tagoint", cfg.tago_interval_ms);
  prefs.putFloat("alt", cfg.altitude);
  prefs.putFloat("lat", cfg.latitude);
  prefs.putULong("tmbase", cfg.time_base_epoch);
  prefs.putULong("tmms", cfg.time_base_ms);
  prefs.end();
}

void salvarTimeBase() {
  prefs.begin("config", false);
  prefs.putULong("tmbase", cfg.time_base_epoch);
  prefs.putULong("tmms", cfg.time_base_ms);
  prefs.end();
}

// Salva estado completo dos modelos a cada 10 min
void salvarNvsState() {
  prefs.begin("meteo", false);
  prefs.putInt("compHead", compHead);
  prefs.putInt("compCount", compCount);
  prefs.putBytes("compHist", (uint8_t*)compHist, sizeof(CompressedSample) * COMPRESSED_SIZE);
  prefs.putFloat("dTmax", dailyTmax);
  prefs.putFloat("dTmin", dailyTmin);
  prefs.putULong("dayStart", dayStartMs);
  prefs.putFloat("prevT", prevT);
  prefs.putFloat("prevRH", prevRH);
  prefs.putFloat("prevP", prevP);
  prefs.putFloat("prevRhoV", prevRho_v);
  prefs.putFloat("prevTTd", prevTTd);
  prefs.putFloat("dTdt", dTdt);
  prefs.putFloat("dRHdt", dRHdt);
  prefs.putFloat("dPdt", dPdt);
  prefs.putFloat("dRhodt", dRhodt_v);
  prefs.putFloat("dTTddt", dTTd_dt);
  prefs.end();
  Serial.println("NVS: estado salvo");
}

void carregarNvsState() {
  prefs.begin("meteo", true);
  compHead = prefs.getInt("compHead", 0);
  compCount = prefs.getInt("compCount", 0);
  if (compCount > 0) {
    prefs.getBytes("compHist", (uint8_t*)compHist, sizeof(CompressedSample) * COMPRESSED_SIZE);
  }
  dailyTmax = prefs.getFloat("dTmax", -100.0);
  dailyTmin = prefs.getFloat("dTmin", 100.0);
  dayStartMs = prefs.getULong("dayStart", 0);
  prevT = prefs.getFloat("prevT", 0);
  prevRH = prefs.getFloat("prevRH", 0);
  prevP = prefs.getFloat("prevP", 0);
  prevRho_v = prefs.getFloat("prevRhoV", 0);
  prevTTd = prefs.getFloat("prevTTd", 0);
  dTdt = prefs.getFloat("dTdt", 0);
  dRHdt = prefs.getFloat("dRHdt", 0);
  dPdt = prefs.getFloat("dPdt", 0);
  dRhodt_v = prefs.getFloat("dRhodt", 0);
  dTTd_dt = prefs.getFloat("dTTddt", 0);
  prefs.end();
  if (compCount > 0) {
    Serial.printf("NVS: estado restaurado (%d amostras comp)\n", compCount);
  }
}

// ======================== SETUP ========================

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!lerCoeficientes()) { Serial.println("Erro BME280"); while(1) delay(100); }
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF2); Wire.write(0x01); Wire.endTransmission();
  Wire.beginTransmission(BME280_ADDR);
  Wire.write(0xF4); Wire.write(0x27); Wire.endTransmission();

  carregarConfig();
  carregarNvsState();

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    int tent = 0;
    while (WiFi.status() != WL_CONNECTED && tent < 40) {
      delay(500); Serial.print("."); tent++;
    }
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK: " + WiFi.localIP().toString());
    configTime(-10800, 0, "pool.ntp.org", "a.ntp.br");
    time_t now = 0; int retry = 0;
    while (now < 100000 && retry < 20) { delay(500); time(&now); retry++; }
    if (now >= 100000) {
      cfg.time_base_epoch = (unsigned long)now;
      cfg.time_base_ms = millis();
      salvarTimeBase();
    }
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Estacao-Meteo", "meteocfg");
    if (cfg.time_base_epoch == 0) {
      cfg.time_base_epoch = 0;
      cfg.time_base_ms = millis();
    }
  }

  server.on("/", handleRoot);
  server.on("/config", handleConfigPage);
  server.on("/api/config", HTTP_GET, handleApiConfigGet);
  server.on("/api/config", HTTP_POST, handleApiConfig);
  server.on("/data", handleData);
  server.begin();

  // Primeira leitura
  if (lerBME280(lastP, lastT, lastUR)) {
    lastP0 = calcP0(lastP, lastT, cfg.altitude);
  }
  bootTime = millis();

  // Inicializa contadores de derivadas se veio do NVS
  lastFastRead = millis();
  lastModelRun = millis();
  lastNvsSave = millis();
  lastTagoSend = millis();
  if (dayStartMs == 0) dayStartMs = millis();

  Serial.println("Sistema iniciado. Modelos matematicos ativos.");
}

// ======================== LOOP PRINCIPAL ========================

void loop() {
  server.handleClient();
  unsigned long now = millis();

  // Amostragem rapida a 1Hz para vento
  if (now - lastFastRead >= FAST_SAMPLE_MS) {
    lastFastRead = now;
    float p, t, ur;
    if (lerBME280(p, t, ur)) {
      lastP = p; lastT = t; lastUR = ur;

      // Buffer de pressao para vento (std dev)
      windPressBuffer[windHead] = p;
      windHead = (windHead + 1) % WIND_BUFFER_SIZE;
      if (windCount < WIND_BUFFER_SIZE) windCount++;

      // Acumulacao para historico comprimido
      compAccP += p; compAccT += t; compAccUR += ur;
      compAccCount++;
      if (compAccCount >= COMPRESS_INTERVAL) {
        compHist[compHead] = {
          compAccP / COMPRESS_INTERVAL,
          compAccT / COMPRESS_INTERVAL,
          compAccUR / COMPRESS_INTERVAL
        };
        compHead = (compHead + 1) % COMPRESSED_SIZE;
        if (compCount < COMPRESSED_SIZE) compCount++;
        compAccP = 0; compAccT = 0; compAccUR = 0; compAccCount = 0;
      }

      // Atualizacao de Tmax/Tmin diarios
      if (t > dailyTmax) dailyTmax = t;
      if (t < dailyTmin) dailyTmin = t;

      // Reset diario do DTR (a meia-noite)
      unsigned long epoch = cfg.time_base_epoch + (now - cfg.time_base_ms) / 1000;
      time_t tt = (time_t)epoch;
      struct tm *ti = localtime(&tt);
      if (ti != NULL && ti->tm_hour == 0 && ti->tm_min == 0) {
        if (now - dayStartMs > 3600000) {
          dailyTmax = t;
          dailyTmin = t;
          dayStartMs = now;
        }
      }
    }
  }

  // Execucao dos modelos a cada 60s
  if (now - lastModelRun >= MODEL_INTERVAL_MS) {
    lastModelRun = now;
    executarModelos();
  }

  // Salvamento em NVS a cada 10 min
  if (now - lastNvsSave >= NVS_SAVE_INTERVAL_MS) {
    lastNvsSave = now;
    salvarNvsState();
  }

  // Envio para TagoIO
  if (WiFi.status() == WL_CONNECTED &&
      (now - lastTagoSend >= cfg.tago_interval_ms) &&
      strlen(cfg.tago_token) > 0) {
    lastTagoSend = now;
    enviarTagoIO();
  }
}

// ======================== TAGO IO ========================

void enviarTagoIO() {
  if (WiFi.status() != WL_CONNECTED) { tagoFailCount++; return; }
  unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;

  HTTPClient http;
  http.begin("https://api.tago.io/data");
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Device-Token", cfg.tago_token);

  time_t t = (time_t)epoch_now;
  struct tm *ti = localtime(&t);
  char timeStr[22];
  if (ti != NULL) {
    snprintf(timeStr, 22, "%04d-%02d-%02d %02d:%02d:%02d",
      ti->tm_year + 1900, ti->tm_mon + 1, ti->tm_mday,
      ti->tm_hour, ti->tm_min, ti->tm_sec);
  } else {
    snprintf(timeStr, 22, "%lu", epoch_now);
  }

  String body = "[";
  body += "{\"variable\":\"temp\",\"value\":" + String(lastT,1) + ",\"unit\":\"C\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"umid\",\"value\":" + String(lastUR,1) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"press\",\"value\":" + String(lastP,1) + ",\"unit\":\"hPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"press_nv_mar\",\"value\":" + String(lastP0,1) + ",\"unit\":\"hPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"ponto_orvalho\",\"value\":" + String(Td,1) + ",\"unit\":\"C\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"umid_abs\",\"value\":" + String(rho_v,1) + ",\"unit\":\"g_m3\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"pressao_vapor_sat\",\"value\":" + String(e_s,2) + ",\"unit\":\"kPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"pressao_vapor_real\",\"value\":" + String(e_a,2) + ",\"unit\":\"kPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"dens_ar\",\"value\":" + String(rho,3) + ",\"unit\":\"kg_m3\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"pressao_corrigida\",\"value\":" + String(Pcorrected,1) + ",\"unit\":\"hPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"delta_p_3h\",\"value\":" + String(deltaP3h,2) + ",\"unit\":\"hPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"vento_vel\",\"value\":" + String(vWind,1) + ",\"unit\":\"m_s\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"vento_dir\",\"value\":" + String(windDirDeg,0) + ",\"unit\":\"graus\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"chuva_detect\",\"value\":" + String(rainDetected ? "true" : "false") + ",\"unit\":\"\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"chuva_taxa\",\"value\":" + String(rainRate,2) + ",\"unit\":\"mm_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"prob_chuva_30m\",\"value\":" + String((int)round(probRain30m)) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"prob_chuva_1h\",\"value\":" + String((int)round(probRain1h)) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"prob_chuva_3h\",\"value\":" + String((int)round(probRain3h)) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"nuvem_sundqvist\",\"value\":" + String(ccSundqvist,2) + ",\"unit\":\"frac\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"nuvem_slingo\",\"value\":" + String(ccSlingo,2) + ",\"unit\":\"frac\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"nuvem_dtr\",\"value\":" + String(ccDTR,2) + ",\"unit\":\"frac\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"sigma_pressao\",\"value\":" + String(sigmaP,3) + ",\"unit\":\"hPa\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"temp_max_dia\",\"value\":" + String(dailyTmax,1) + ",\"unit\":\"C\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"temp_min_dia\",\"value\":" + String(dailyTmin,1) + ",\"unit\":\"C\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"zambretti_prob\",\"value\":" + String((int)round(zambrettiProb)) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"sat_grad_prob\",\"value\":" + String((int)round(satGradProb)) + ",\"unit\":\"%\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"dTdt\",\"value\":" + String(dTdt,2) + ",\"unit\":\"C_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"drhdt\",\"value\":" + String(dRHdt,1) + ",\"unit\":\"pct_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"dPdt\",\"value\":" + String(dPdt,2) + ",\"unit\":\"hPa_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"dRhodt_v\",\"value\":" + String(dRhodt_v,2) + ",\"unit\":\"g_m3_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += ",{\"variable\":\"dTTd_dt\",\"value\":" + String(dTTd_dt,2) + ",\"unit\":\"C_h\",\"time\":\"" + String(timeStr) + "\"}";
  body += "]";

  int httpCode = http.POST(body);
  String response = http.getString();

  if (httpCode > 0 && httpCode < 400) {
    tagoSuccessCount++; tagoConnected = true;
    Serial.printf("TagoIO OK: HTTP %d\n", httpCode);
  } else {
    tagoFailCount++; tagoConnected = false;
    Serial.printf("TagoIO FAIL: HTTP %d\n", httpCode);
  }
  http.end();
}

// ======================== WEB UI ========================

String epochToTimeStr(unsigned long epoch) {
  time_t t = (time_t)epoch;
  struct tm *ti = localtime(&t);
  if (ti == NULL) return "--:--";
  char buf[6];
  snprintf(buf, 6, "%02d:%02d", ti->tm_hour, ti->tm_min);
  return String(buf);
}

void handleRoot() {
  server.send(200, "text/html", gerarHTML());
}

void handleConfigPage() {
  server.send(200, "text/html", R"rawliteral(
<!DOCTYPE html><html lang="pt-BR"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Config - Estacao Meteo</title><style>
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
a{color:#00d2ff;text-decoration:none;font-size:0.85em}
</style></head><body><div class="container">
<h1>&#9881; Configuracoes</h1><div id="msg" style="display:none"></div>
<form id="configForm">
<div class="section"><h2>Wi-Fi</h2>
<label>SSID</label><input type="text" id="wifi_ssid" name="wifi_ssid">
<label>Senha</label><input type="password" id="wifi_pass" name="wifi_pass"></div>
<div class="section"><h2>TagoIO</h2>
<label>Device Token</label><input type="text" id="tago_token" name="tago_token">
<label>Intervalo (min)</label><input type="number" id="tago_interval" name="tago_interval" min="1" max="60"></div>
<div class="section"><h2>Estacao</h2>
<label>Altitude (m)</label><input type="number" id="altitude" name="altitude" min="0" max="5000" step="1">
<label>Latitude</label><input type="number" id="latitude" name="latitude" min="-90" max="90" step="0.01">
<label style="font-size:0.7em;color:#666">Negativo para Sul</label></div>
<button type="submit" class="btn btn-primary">Salvar</button></form>
<p style="text-align:center;margin-top:12px"><a href="/">&larr; Voltar</a></p></div>
<script>
function showMsg(t,c){var m=document.getElementById('msg');m.textContent=t;m.className='msg '+c;m.style.display='block';}
document.getElementById('configForm').addEventListener('submit',function(e){
  e.preventDefault();
  fetch('/api/config',{method:'POST',body:new URLSearchParams(new FormData(this))})
  .then(r=>r.json()).then(d=>{if(d.success)showMsg('Salvo!','ok');else showMsg('Erro','err');}).catch(()=>showMsg('Erro conexao','err'));
});
fetch('/api/config').then(r=>r.json()).then(d=>{
  document.getElementById('wifi_ssid').value=d.wifi_ssid;
  document.getElementById('wifi_pass').value=d.wifi_pass;
  document.getElementById('tago_token').value=d.tago_token;
  document.getElementById('tago_interval').value=d.tago_interval;
  document.getElementById('altitude').value=d.altitude;
  document.getElementById('latitude').value=d.latitude;
}).catch(()=>{});
</script></body></html>
  )rawliteral");
}

void handleApiConfigGet() {
  String json = "{\"wifi_ssid\":\"" + String(cfg.wifi_ssid) +
    "\",\"wifi_pass\":\"" + String(cfg.wifi_pass) +
    "\",\"tago_token\":\"" + String(cfg.tago_token) +
    "\",\"tago_interval\":" + String(cfg.tago_interval_ms / 60000) +
    ",\"altitude\":" + String(cfg.altitude, 0) +
    ",\"latitude\":" + String(cfg.latitude, 2) + "}";
  server.send(200, "application/json", json);
}

void handleApiConfig() {
  if (!server.hasArg("wifi_ssid")) {
    server.send(400, "application/json", "{\"success\":false}");
    return;
  }
  String(server.arg("wifi_ssid")).toCharArray(cfg.wifi_ssid, 64);
  String(server.arg("wifi_pass")).toCharArray(cfg.wifi_pass, 64);
  String(server.arg("tago_token")).toCharArray(cfg.tago_token, 64);
  cfg.tago_interval_ms = max(60000UL, String(server.arg("tago_interval")).toInt() * 60000UL);
  if (server.hasArg("altitude")) cfg.altitude = String(server.arg("altitude")).toFloat();
  if (server.hasArg("latitude")) cfg.latitude = String(server.arg("latitude")).toFloat();
  salvarConfig();
  WiFi.disconnect(false);
  WiFi.mode(WIFI_STA);
  WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
  int t = 0;
  while (WiFi.status() != WL_CONNECTED && t < 20) { delay(250); t++; }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Estacao-Meteo", "meteocfg");
  }
  server.send(200, "application/json", "{\"success\":true}");
}

String gerarHTML() {
  return R"rawliteral(
<!DOCTYPE html><html lang="pt-BR"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Estacao Meteorologica - Modelos Matematicos</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:'Segoe UI',system-ui,sans-serif;background:#0a0a1a;color:#e0e0e0;padding:16px;font-size:16px}
.container{max-width:700px;margin:0 auto}
h1{text-align:center;font-weight:300;font-size:1.5em;background:linear-gradient(90deg,#00d2ff,#3a7bd5);-webkit-background-clip:text;-webkit-text-fill-color:transparent;margin-bottom:12px}
h2{font-size:1.0em;color:#00d2ff;margin:12px 0 6px;font-weight:400;border-bottom:1px solid rgba(0,210,255,0.15);padding-bottom:3px}
.row{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:6px}
.card{flex:1;min-width:80px;background:rgba(255,255,255,0.04);border-radius:10px;padding:8px 6px;text-align:center;border:1px solid rgba(255,255,255,0.07)}
.card .label{font-size:0.65em;color:#888;text-transform:uppercase;letter-spacing:0.5px}
.card .value{font-size:1.1em;font-weight:600}
.card .unit{font-size:0.6em;color:#666}
.prob-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(100px,1fr));gap:5px;margin:6px 0}
.prob-item{background:rgba(255,255,255,0.03);border-radius:8px;padding:6px;text-align:center}
.prob-item .label{font-size:0.6em;color:#888}
.prob-bar{height:14px;background:rgba(255,255,255,0.06);border-radius:10px;overflow:hidden;margin:3px 0}
.prob-fill{height:100%;border-radius:10px;transition:width 0.5s;background:linear-gradient(90deg,#00d2ff,#3a7bd5)}
.prob-val{font-size:0.8em;font-weight:600}
.status-row{display:flex;justify-content:space-between;padding:4px 0;font-size:0.75em;border-bottom:1px solid rgba(255,255,255,0.04)}
.status-row .label{color:#888}
.rain-active{background:rgba(0,200,255,0.08);border-color:rgba(0,200,255,0.3)}
.footer{display:flex;gap:6px;flex-wrap:wrap;font-size:0.7em;color:#555;margin-top:12px;justify-content:center}
.footer span{background:rgba(255,255,255,0.03);padding:3px 8px;border-radius:4px}
.footer a{color:#00d2ff;text-decoration:none}
@media(max-width:480px){body{padding:10px;font-size:14px}.card{min-width:65px;padding:6px 4px}.card .value{font-size:0.95em}}
</style></head><body>
<div class="container">
<h1>&#9729; Estacao Meteorologica</h1>

<h2>&#127777; Sensor BME280</h2>
<div class="row">
  <div class="card"><div class="label">Temp</div><div class="value" id="temp">--<span class="unit"> &deg;C</span></div></div>
  <div class="card" id="humCard"><div class="label">Umidade</div><div class="value" id="hum">--<span class="unit"> %</span></div></div>
  <div class="card"><div class="label">Pressao</div><div class="value" id="pres">--<span class="unit"> hPa</span></div></div>
  <div class="card"><div class="label">P. Nivel Mar</div><div class="value" id="p0">--<span class="unit"> hPa</span></div></div>
</div>

<h2>&#128200; Termodinamica</h2>
<div class="row">
  <div class="card"><div class="label">P. Orvalho</div><div class="value" id="td">--<span class="unit"> &deg;C</span></div></div>
  <div class="card"><div class="label">Umidade Abs</div><div class="value" id="rhov">--<span class="unit"> g/m3</span></div></div>
  <div class="card"><div class="label">Dens. Ar</div><div class="value" id="rho">--<span class="unit"> kg/m3</span></div></div>
  <div class="card"><div class="label">e_s / e_a</div><div class="value" id="esea">--</div></div>
</div>

<h2>&#127788; Vento (Reconstruido)</h2>
<div class="row">
  <div class="card"><div class="label">Velocidade</div><div class="value" id="vwind">--<span class="unit"> m/s</span></div></div>
  <div class="card"><div class="label">Direcao</div><div class="value" id="wd">--<span class="unit"> graus</span></div></div>
  <div class="card"><div class="label">sigmaP</div><div class="value" id="sp">--<span class="unit"> hPa</span></div></div>
</div>

<h2>&#127782; Previsao de Chuva</h2>
<div class="prob-grid" id="probGrid"></div>
<div class="row">
  <div class="card" id="rainCard"><div class="label">Chuva Agora</div><div class="value" id="rainnow">--</div></div>
  <div class="card"><div class="label">Taxa mm/h</div><div class="value" id="rainrate">--</div></div>
  <div class="card"><div class="label">dT/dt</div><div class="value" id="dtdt">--<span class="unit"> C/h</span></div></div>
  <div class="card"><div class="label">dRH/dt</div><div class="value" id="drhdt">--<span class="unit"> %/h</span></div></div>
</div>

<h2>&#9925; Cobertura de Nuvens</h2>
<div class="row">
  <div class="card"><div class="label">Sundqvist</div><div class="value" id="ccs">--</div></div>
  <div class="card"><div class="label">Slingo</div><div class="value" id="ccsl">--</div></div>
  <div class="card"><div class="label">DTR</div><div class="value" id="ccd">--</div></div>
  <div class="card"><div class="label">Tmax/Tmin</div><div class="value" id="tmtm">--</div></div>
</div>

<h2>&#128200; TagoIO</h2>
<div class="row">
  <div class="card" style="min-width:80px"><div class="label">Prox</div><div class="value" id="tsCountdown" style="font-size:0.85em">--</div></div>
  <div class="card" style="min-width:80px"><div class="label">WiFi</div><div class="value" id="tsWifi" style="font-size:0.85em">--</div></div>
  <div class="card" style="min-width:80px"><div class="label">TagoIO</div><div class="value" id="tsTago" style="font-size:0.85em">--</div></div>
</div>

<div class="status-row"><span class="label">Historico</span><span id="compStatus">0/360</span></div>
<div class="status-row"><span class="label">TagoIO</span><span id="tagoCounts">0 OK, 0 fail</span></div>
<div class="status-row"><span class="label">NVS Salvo em</span><span id="nvsStatus">--</span></div>

<div class="footer">
  <span><a href="/config">&#9881; Config</a></span>
  <span id="uptime"></span>
</div></div>

<script>
const labelsProb=['30min','1h','3h'];
function updateUI(d){
  document.getElementById('temp').innerHTML=d.temp.toFixed(1)+'<span class="unit"> &deg;C</span>';
  document.getElementById('hum').innerHTML=d.humidity.toFixed(1)+'<span class="unit"> %</span>';
  document.getElementById('pres').innerHTML=d.pressure.toFixed(1)+'<span class="unit"> hPa</span>';
  document.getElementById('p0').innerHTML=d.p0.toFixed(1)+'<span class="unit"> hPa</span>';
  document.getElementById('humCard').classList.toggle('rain-active',d.rain_now);
  
  document.getElementById('td').innerHTML=d.td.toFixed(1)+'<span class="unit"> &deg;C</span>';
  document.getElementById('rhov').innerHTML=d.rhov.toFixed(1)+'<span class="unit"> g/m3</span>';
  document.getElementById('rho').innerHTML=d.rho.toFixed(3)+'<span class="unit"> kg/m3</span>';
  document.getElementById('esea').innerHTML=d.es.toFixed(2)+' / '+d.ea.toFixed(2);
  
  document.getElementById('vwind').innerHTML=d.vwind.toFixed(1)+'<span class="unit"> m/s</span>';
  let dirStr='--';const dirs=['N','NE','E','SE','S','SW','W','NW'];
  if(d.wdir>=0){let idx=Math.round(d.wdir/45)%8;dirStr=d.wdir.toFixed(0)+'&deg; ('+dirs[idx]+')';}
  document.getElementById('wd').innerHTML=dirStr;
  document.getElementById('sp').innerHTML=d.sigmap.toFixed(3)+'<span class="unit"> hPa</span>';
  
  let ph='';
  const probs=[d.prob30,d.prob1h,d.prob3h];
  for(let i=0;i<3;i++){ph+='<div class="prob-item"><div class="label">'+labelsProb[i]+'</div><div class="prob-bar"><div class="prob-fill" style="width:'+probs[i]+'%"></div></div><div class="prob-val">'+Math.round(probs[i])+'%</div></div>';}
  document.getElementById('probGrid').innerHTML=ph;
  
  document.getElementById('rainnow').textContent=d.rain_now?'SIM':'NAO';
  document.getElementById('rainnow').style.color=d.rain_now?'#00e676':'#888';
  document.getElementById('rainCard').classList.toggle('rain-active',d.rain_now);
  document.getElementById('rainrate').innerHTML=d.rainrate.toFixed(2)+'<span class="unit"> mm/h</span>';
  document.getElementById('dtdt').innerHTML=d.dtdt.toFixed(2)+'<span class="unit"> C/h</span>';
  document.getElementById('drhdt').innerHTML=d.drhdt.toFixed(1)+'<span class="unit"> %/h</span>';
  
  document.getElementById('ccs').textContent=(d.ccs*100).toFixed(0)+'%';
  document.getElementById('ccsl').textContent=(d.ccsl*100).toFixed(0)+'%';
  document.getElementById('ccd').textContent=(d.ccd*100).toFixed(0)+'%';
  document.getElementById('tmtm').innerHTML=d.tmax.toFixed(1)+' / '+d.tmin.toFixed(1)+'<span class="unit"> &deg;C</span>';
  
  const w=document.getElementById('tsWifi');w.textContent=d.wifi_ok?'OK':'Offline';w.style.color=d.wifi_ok?'#00e676':'#ff5252';
  if(d.ts_key_set&&d.wifi_ok){let sec=Math.max(0,Math.round(d.ts_next-Date.now()/1000));document.getElementById('tsCountdown').textContent=Math.floor(sec/60)+'m '+sec%60+'s';}else{document.getElementById('tsCountdown').textContent='--';}
  document.getElementById('tsTago').textContent=d.tago_connected?'Online':'Offline';
  document.getElementById('tsTago').style.color=d.tago_connected?'#00e676':'#ff5252';
  document.getElementById('compStatus').textContent=d.comp_count+'/'+d.comp_size;
  document.getElementById('tagoCounts').textContent=d.tago_ok+' OK, '+d.tago_fail+' fail';
  document.getElementById('nvsStatus').textContent=d.nvs_time;
  document.getElementById('uptime').textContent=new Date().toLocaleTimeString();
}
function fetchData(){fetch('/data').then(r=>r.json()).then(updateUI).catch(()=>{});}
fetchData();setInterval(fetchData,2000);
</script></body></html>
  )rawliteral";
}

void handleData() {
  unsigned long epoch_now = cfg.time_base_epoch + (millis() - cfg.time_base_ms) / 1000;
  unsigned long remaining = (millis() - lastTagoSend >= cfg.tago_interval_ms) ? 0 : (cfg.tago_interval_ms - (millis() - lastTagoSend));

  // Tempo do ultimo NVS save
  unsigned long nvsSec = (millis() - lastNvsSave) / 1000;
  char nvsStr[16];
  snprintf(nvsStr, 16, "%lum %lus", nvsSec / 60, nvsSec % 60);

  String json = "{";
  json += "\"temp\":" + String(lastT, 1) + ",";
  json += "\"pressure\":" + String(lastP, 1) + ",";
  json += "\"humidity\":" + String(lastUR, 1) + ",";
  json += "\"p0\":" + String(lastP0, 1) + ",";
  json += "\"td\":" + String(Td, 1) + ",";
  json += "\"rhov\":" + String(rho_v, 1) + ",";
  json += "\"rho\":" + String(rho, 3) + ",";
  json += "\"es\":" + String(e_s, 2) + ",";
  json += "\"ea\":" + String(e_a, 2) + ",";
  json += "\"sigmap\":" + String(sigmaP, 3) + ",";
  json += "\"vwind\":" + String(vWind, 1) + ",";
  json += "\"wdir\":" + String(windDirDeg, 0) + ",";
  json += "\"rain_now\":" + String(rainDetected ? "true" : "false") + ",";
  json += "\"rainrate\":" + String(rainRate, 2) + ",";
  json += "\"dtdt\":" + String(dTdt, 2) + ",";
  json += "\"drhdt\":" + String(dRHdt, 1) + ",";
  json += "\"prob30\":" + String((int)round(probRain30m)) + ",";
  json += "\"prob1h\":" + String((int)round(probRain1h)) + ",";
  json += "\"prob3h\":" + String((int)round(probRain3h)) + ",";
  json += "\"ccs\":" + String(ccSundqvist, 3) + ",";
  json += "\"ccsl\":" + String(ccSlingo, 3) + ",";
  json += "\"ccd\":" + String(ccDTR, 3) + ",";
  json += "\"tmax\":" + String(dailyTmax, 1) + ",";
  json += "\"tmin\":" + String(dailyTmin, 1) + ",";
  json += "\"epoch\":" + String(epoch_now) + ",";
  json += "\"comp_count\":" + String(compCount) + ",";
  json += "\"comp_size\":" + String(COMPRESSED_SIZE) + ",";
  json += "\"ts_next\":" + String(epoch_now + remaining / 1000) + ",";
  json += "\"ts_interval\":" + String(cfg.tago_interval_ms / 60000) + ",";
  json += "\"ts_key_set\":" + String(strlen(cfg.tago_token) > 0 ? "true" : "false") + ",";
  json += "\"tago_connected\":" + String(tagoConnected ? "true" : "false") + ",";
  json += "\"tago_ok\":" + String(tagoSuccessCount) + ",";
  json += "\"tago_fail\":" + String(tagoFailCount) + ",";
  json += "\"wifi_ok\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  json += "\"nvs_time\":\"" + String(nvsStr) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}
