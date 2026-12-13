/*
 * PiZaff Termostato MQTT per Home Assistant (firmware ESP8266)
 * Copyright (C) 2026 Pietro Zaffarano
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 */

/*
 * v2.3.0 (spegnimento dalla manopola)
 * - Setpoint da 12 a 30 °C (prima 5-30): 12 è il minimo sensato in casa.
 * - Girando la manopola sotto i 12 °C il termostato si spegne (OFF, valvola
 *   chiusa, "off" anche in Home Assistant); girando in su si riaccende a 12.
 *   Un giro veloce si ferma prima a 12: per spegnere serve uno scatto in più.
 * - Isteresi regolabile dal portale (Impostazioni), da 0.1 a 1.0 °C, 0.3 di
 *   serie: si accende sotto setpoint - isteresi, si spegne sopra setpoint +
 *   isteresi. Visibile anche nella pagina di stato.
 *
 * v2.2.0 (display)
 * - Numeri grandi con carattere FreeSans grassetto e simbolo dei gradi.
 * - Setpoint sempre visibile in piccolo accanto alla temperatura.
 * - Icona sempre visibile, con lo stato reale del relè letto dalla centralina
 *   (riscaldamento/<Zona>/state): fiamma vuota = relè spento, piena = acceso,
 *   lampeggia piena/vuota quando richiesta e relè non coincidono ancora,
 *   triangolo = centralina offline mentre si chiede calore. Estate: fiocco a
 *   righe sottili a riposo, fiocco in un dischetto pieno col raffrescamento.
 * - Icone WiFi e frecce MQTT (barrate senza connessione) al posto di cerchio
 *   e quadrato; avviso di connessione in carattere grande.
 * - Pressione breve dell'encoder: schermata info (IP, nome .local, segnale
 *   WiFi, MQTT, zona, versione) per 8 s; un'altra pressione la chiude.
 * - Spegnimento completo del display dopo N minuti senza interazione
 *   (impostabile dal portale, 0 = mai): il primo tocco dell'encoder lo
 *   riaccende soltanto, senza cambiare nulla.
 * - Con la rete ESP_Config aperta il display alterna le istruzioni e la
 *   temperatura (etichetta CONFIG).
 * - Triangolo "centralina ferma" anche senza il suo LWT: basta che lo stato
 *   della zona (ripubblicato dalla centralina ogni 5 s) manchi da 30 s,
 *   oppure se si chiede calore da 5 min e il relè resta spento.
 * - Correzione: cambiando stagione con la temperatura dentro la banda di
 *   isteresi la richiesta della stagione precedente restava attiva (es. da
 *   estate a inverno a 21.1 con setpoint 21: heating=ON). Ora si azzera.
 *
 * v2.1.0
 * - Portale web sempre raggiungibile dall'IP di casa (http://<IP> o
 *   http://termostato-<zona>.local): configurazione, aggiornamento .bin,
 *   stato completo e log degli eventi. La rete ESP_Config resta per quando
 *   il WiFi non c'è (encoder 8 s o primo avvio).
 * - Pagina /stato (si aggiorna da sola), /stato.json, /log; riquadro di stato
 *   nella home del portale.
 * - Log eventi in RAM (ultimi 40): avvio, WiFi, MQTT, comandi, richiesta
 *   calore, sensore, portale, OTA. Ora reale via NTP quando disponibile.
 * - Comando MQTT termostato/<Zona>/cmd = restart.
 *
 * v2.0.1
 * - heating=ON solo in inverno: in estate la richiesta di raffrescamento non
 *   arriva più alla centralina del riscaldamento (resta in action=cooling).
 * - Correzione sensore normalizzata ("-2,5" -> "-2.50"): con la virgola il
 *   JSON di .../info non era valido.
 * - Compila di nuovo con Arduino IDE / arduino-cli: enum Screen spostato prima
 *   dei prototipi generati in automatico.
 *
 * v2.0.0
 * - Un solo firmware per tutte le stanze: zona, correzione sensore, MQTT e
 *   password OTA si impostano dal portale web (niente più sketch duplicati).
 * - OTA: da Arduino IDE (porta di rete) o caricando il .bin dal portale web.
 * - WiFi: rimosso WiFi.disconnect() dal watchdog (cancellava le credenziali
 *   salvate in flash: era la causa dei termostati che "dimenticavano" il WiFi).
 * - Config su LittleFS con scrittura atomica; credenziali e stato in due file
 *   separati; nessuna scrittura in flash a ogni avvio.
 * - Portale non bloccante: il termostato continua a funzionare mentre è aperto.
 * - Encoder su interrupt, display ridisegnato a intervalli fissi, OLED
 *   attenuato a riposo e con micro-spostamento anti burn-in.
 */

#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ESP8266WebServer.h>
#include <ArduinoOTA.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <FS.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <math.h>
#include "PiZaffLog.h"

#define FW_VERSION "2.3.0"

#if ARDUINOJSON_VERSION_MAJOR >= 7
  #define JSON_DOC(name, size) JsonDocument name
#else
  #define JSON_DOC(name, size) DynamicJsonDocument name(size)
#endif

// Tipi usati come parametri di funzione: vanno definiti prima della prima
// funzione dello sketch, perché l'IDE Arduino inserisce lì i prototipi che
// genera in automatico (altrimenti: "'Screen' was not declared in this scope").
enum Screen { SCR_AMBIENT, SCR_SETPOINT, SCR_SEASON, SCR_ALERT, SCR_INFO };

// ===================== PIN =====================
#define PIN_FLASH    0    // GPIO0 (tasto FLASH): tenuto 5 s = reset di fabbrica
#define PIN_ONEWIRE  16   // D0  DS18B20 (DQ)
#define PIN_ENC_CLK  5    // D1
#define PIN_ENC_DT   4    // D2
#define PIN_ENC_SW   13   // D7
#define PIN_SDA      12   // D6
#define PIN_SCL      14   // D5

// ===================== TEMPI / LIMITI =====================
const uint32_t SENSOR_PERIOD_MS   = 2000;
const uint32_t CONV_MS            = 750;      // conversione DS18B20 a 12 bit
const uint8_t  SENSOR_BAD_LIMIT   = 3;        // letture errate consecutive prima di dichiarare guasto
const uint32_t PUBLISH_PERIOD_MS  = 10000;
const uint32_t INFO_PERIOD_MS     = 300000;
const uint32_t MQTT_RETRY_MS      = 5000;
const uint32_t WIFI_KICK_MS       = 60000;    // WiFi giù: ritenta la connessione ogni 60 s
const uint32_t WIFI_REBOOT_MS     = 600000;   // WiFi giù da 10 min: riavvio
const uint32_t STATE_SAVE_DELAY_MS = 10000;   // salva setpoint/modo 10 s dopo l'ultima modifica
const uint32_t RESTART_DELAY_MS   = 3000;
const uint32_t UI_TIMEOUT_MS      = 3000;
const uint32_t SEASON_SHOW_MS     = 2000;
const uint32_t ALERT_MS           = 2500;
const uint32_t INFO_SHOW_MS       = 8000;     // schermata info (pressione breve encoder)
const uint32_t BLINK_MS           = 500;      // icona lampeggiante: mezzo secondo accesa, mezzo spenta
const uint16_t OLED_OFF_MAX_MIN   = 240;
const uint32_t CTRL_SILENT_MS     = 30000;    // nessuno stato dalla centralina da 30 s = non risponde
                                              // (la centralina lo ripubblica ogni 5 s, anche la v1)
const uint32_t RELAY_WAIT_MS      = 300000;   // richiesta ON ma relè ancora OFF da 5 min = non esegue
                                              // (attesa normale massima ~4 min: OFF minimo 2 min
                                              //  + 2 min dopo un riavvio della centralina)
const uint32_t DIM_AFTER_MS       = 60000;    // OLED attenuato dopo 1 min senza interazione
const uint32_t SHIFT_PERIOD_MS    = 120000;   // micro-spostamento anti burn-in ogni 2 min
const uint32_t RENDER_PERIOD_MS   = 150;
const uint32_t BTN_DEBOUNCE_MS    = 30;
const uint32_t SEASON_PRESS_MS    = 2000;     // pressione lunga encoder = cambio stagione
const uint32_t PORTAL_PRESS_MS    = 8000;     // pressione 8 s encoder = apre il portale
const uint32_t FACTORY_PRESS_MS   = 5000;     // FLASH tenuto 5 s = reset di fabbrica
const uint16_t PORTAL_TIMEOUT_S   = 300;      // portale aperto a mano: si chiude dopo 5 min

const float HYST_MIN = 0.1f, HYST_MAX = 1.0f;   // isteresi regolabile dal portale
const float SP_MIN = 12.0f;   // sotto: OFF girando la manopola
const float SP_MAX = 30.0f;
const float OFFSET_LIMIT = 10.0f;

const char* AP_PASS = "pizaff123";            // password dell'AP del portale
const char* TZ_ITALIA = "CET-1CEST,M3.5.0,M10.5.0/3";
const char* NTP_SERVER = "pool.ntp.org";

const uint8_t CONTRAST_ON  = 0x8F;
const uint8_t CONTRAST_DIM = 0x05;

// ===================== OLED 128x32 =====================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ===================== CONFIGURAZIONE =====================
struct NetConfig {
  char server[64];
  char port[6];
  char user[64];
  char pass[64];
  char zona[24];
  char offset[8];
  char otaPass[33];
  char oledOff[4];   // minuti senza interazione prima di spegnere il display, "0" = mai
  char hyst[6];      // isteresi in °C, "0.3" di serie
};
NetConfig cfg = { "", "1883", "", "", "", "-2.5", "", "0", "0.3" };
float hystC = 0.3f;
uint16_t oledOffMin = 0;
float tempOffset = -2.5f;

struct ThermoState {
  float setpoint;
  bool  winter;    // true = riscaldamento, false = raffrescamento
  bool  enabled;   // false = modo "off"
};
ThermoState st      = { 21.0f, true, true };
ThermoState stSaved = st;
bool     stateDirty = false;
uint32_t stateChangedAt = 0;

bool fsOk = false;
const char* NET_FILE   = "/net.json";
const char* STATE_FILE = "/state.json";

// ===================== RETE =====================
WiFiClient   net;
PubSubClient mqtt(net);
WiFiManager  wm;

WiFiManagerParameter *pServer, *pPort, *pUser, *pPass, *pZona, *pOffset, *pOta, *pOled, *pHyst;

bool configured     = false;   // WiFi + server MQTT + zona impostati
bool portalActive   = false;   // portale con rete ESP_Config (AP) aperto
bool mdnsStarted    = false;
char menuHtml[480]  = "";      // riquadro di stato nella home del portale
bool otaStarted     = false;
bool otaRunning     = false;
bool portalOta      = false;   // aggiornamento caricato dal portale web
uint32_t otaSince   = 0;
bool restartPending = false;
uint32_t restartAt  = 0;

char hostName[40];
char apName[24];
char resetReason[32];

char tTemp[64], tSetpoint[64], tSetpointCmd[64], tHeating[64], tAction[64],
     tMode[64], tModeCmd[64], tSeason[64], tSeasonCmd[64], tAvail[64],
     tSensor[64], tInfo[64], tCmd[64], tRelay[64];
const char* T_CTRL_AVAIL = "riscaldamento/centralina/availability";

// Stato letto dalla centralina: -1 = non noto (ancora nessun messaggio)
int8_t relayState = -1;   // riscaldamento/<Zona>/state: 1 = relè acceso
int8_t ctrlOnline = -1;   // centralina: 1 = online, 0 = offline (LWT)
uint32_t lastRelayMsg = 0;   // ultimo riscaldamento/<Zona>/state ricevuto
uint32_t mqttSince    = 0;   // ultima connessione MQTT riuscita
bool     ctrlSilent   = false;
uint32_t relayWaitSince = 0;   // da quando si chiede calore con il relè spento (0 = no)
bool     ctrlStuck    = false; // la centralina risponde ma il relè non si accende

// ===================== SENSORE =====================
OneWire oneWire(PIN_ONEWIRE);
DallasTemperature sensors(&oneWire);
float   tempC = NAN;
float   rawC  = NAN;           // ultima lettura grezza del sensore (senza correzione)
uint8_t sensorBad = 0;
bool    sensorError = false;
bool    callForHeat = false;

// ===================== ENCODER (interrupt) =====================
static const int8_t ENC_TAB[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};
volatile int16_t encSteps = 0;
volatile uint8_t encState = 0;
volatile int8_t  encAccum = 0;

void IRAM_ATTR encISR() {
  uint8_t s = (GPIP(PIN_ENC_CLK) << 1) | GPIP(PIN_ENC_DT);
  encState = ((encState << 2) | s) & 0x0F;
  int8_t step = ENC_TAB[encState];
  if (step) {
    encAccum += step;
    if (encAccum >= 4)       { encAccum = 0; encSteps++; }
    else if (encAccum <= -4) { encAccum = 0; encSteps--; }
  }
}

// ===================== UI =====================
Screen   screen = SCR_AMBIENT;
uint32_t screenSince = 0;
uint32_t lastActivity = 0;
uint32_t lastRender = 0;
uint8_t  contrastCur = 0;
bool     panelOn = true;     // false = display spento (oled_off)
char alert1[22] = "";
char alert2[22] = "";

// Icone disegnate pixel per pixel (1 = acceso, righe da 2 byte per quelle
// larghe 9-11 px). Generate da uno schema ASCII: vedi il commit della v2.2.0.
const uint8_t ICON_W = 11, ICON_H = 11;
const uint8_t ICON_FLAME[] PROGMEM = {   // 11x11
  0x08, 0x00, 0x0C, 0x00, 0x1E, 0x00, 0x1F, 0x00, 0x3F, 0x40, 0x3F, 0xC0, 0x7F, 0xC0, 0x7B, 0xC0, 0x71, 0xC0, 0x31, 0x80, 0x1F, 0x00
};
const uint8_t ICON_SNOW_SMALL[] PROGMEM = {   // 7x7, in nero dentro il dischetto
  0x10, 0x54, 0x38, 0xFE, 0x38, 0x54, 0x10
};
const uint8_t ICON_SNOW_EMPTY[] PROGMEM = {   // 11x11, estate a riposo
  0x15, 0x00, 0x0E, 0x00, 0x44, 0x40, 0x24, 0x80, 0x95, 0x20, 0x7F, 0xC0, 0x95, 0x20, 0x24, 0x80, 0x44, 0x40, 0x0E, 0x00, 0x15, 0x00
};
const uint8_t ICON_WARN[] PROGMEM = {   // 11x11
  0x04, 0x00, 0x0E, 0x00, 0x0A, 0x00, 0x1B, 0x00, 0x1B, 0x00, 0x3B, 0x80, 0x3F, 0x80, 0x7B, 0xC0, 0x7F, 0xC0, 0xFF, 0xE0, 0x00, 0x00
};
const uint8_t ICON_WIFI[] PROGMEM = {   // 11x8
  0x3F, 0x80, 0x40, 0x40, 0x9F, 0x20, 0x20, 0x80, 0x0E, 0x00, 0x00, 0x00, 0x0E, 0x00, 0x0E, 0x00
};
const uint8_t ICON_LINK[] PROGMEM = {   // 9x8
  0x20, 0x00, 0x72, 0x00, 0xAA, 0x00, 0x22, 0x00, 0x22, 0x00, 0x2A, 0x80, 0x27, 0x00, 0x02, 0x00
};
const uint8_t ICON_FLAME_EMPTY[] PROGMEM = {   // 11x11
  0x08, 0x00, 0x0C, 0x00, 0x12, 0x00, 0x11, 0x00, 0x21, 0x40, 0x20, 0xC0, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x20, 0x80, 0x1F, 0x00
};

// ============================================================
//                         UTILITÀ
// ============================================================
bool timeReached(uint32_t t) { return (int32_t)(millis() - t) >= 0; }

bool parseFloatStrict(const char* s, float& out) {
  char buf[16];
  strlcpy(buf, s, sizeof(buf));
  for (char* p = buf; *p; ++p) if (*p == ',') *p = '.';
  char* end = nullptr;
  float v = strtof(buf, &end);
  if (end == buf || !isfinite(v)) return false;
  while (*end == ' ') end++;
  if (*end) return false;
  out = v;
  return true;
}

void sanitizeZone(char* z) {
  for (char* p = z; *p; ++p) {
    char c = *p;
    if (!(isalnum((unsigned char)c) || c == '_' || c == '-')) *p = '_';
  }
}

void applyOffset() {
  float v;
  if (parseFloatStrict(cfg.offset, v) && fabsf(v) <= OFFSET_LIMIT) tempOffset = v;
  else tempOffset = 0.0f;
  // Riscrive il testo in forma normalizzata ("-2,5" -> "-2.50"): cfg.offset
  // finisce così com'è nel JSON di .../info e con la virgola non sarebbe valido.
  dtostrf(tempOffset, 0, 2, cfg.offset);
}

void applyHyst() {
  float v;
  if (parseFloatStrict(cfg.hyst, v)) hystC = constrain(v, HYST_MIN, HYST_MAX);
  else hystC = 0.3f;
  hystC = roundf(hystC * 10.0f) / 10.0f;
  dtostrf(hystC, 0, 1, cfg.hyst);
}

void applyOledOff() {
  long v = atol(cfg.oledOff);
  if (v < 0) v = 0;
  if (v > OLED_OFF_MAX_MIN) v = OLED_OFF_MAX_MIN;
  oledOffMin = (uint16_t)v;
  snprintf(cfg.oledOff, sizeof(cfg.oledOff), "%u", (unsigned)oledOffMin);
}

void buildNames() {
  snprintf(apName, sizeof(apName), "ESP_Config-%04X", (unsigned)(ESP.getChipId() & 0xFFFF));
  char z[24];
  size_t j = 0;
  for (size_t i = 0; cfg.zona[i] && j < sizeof(z) - 1; i++) {
    char c = cfg.zona[i];
    z[j++] = isalnum((unsigned char)c) ? (char)tolower((unsigned char)c) : '-';
  }
  z[j] = '\0';
  if (j) snprintf(hostName, sizeof(hostName), "termostato-%s", z);
  else   snprintf(hostName, sizeof(hostName), "termostato-%06x", ESP.getChipId());
}

static void mkTopic(char* buf, size_t n, const char* suffix) {
  snprintf(buf, n, "termostato/%s/%s", cfg.zona, suffix);
}

void buildTopics() {
  mkTopic(tTemp,        sizeof(tTemp),        "temperature");
  mkTopic(tSetpoint,    sizeof(tSetpoint),    "setpoint");
  mkTopic(tSetpointCmd, sizeof(tSetpointCmd), "setpoint_cmd");
  mkTopic(tHeating,     sizeof(tHeating),     "heating");
  mkTopic(tAction,      sizeof(tAction),      "action");
  mkTopic(tMode,        sizeof(tMode),        "mode");
  mkTopic(tModeCmd,     sizeof(tModeCmd),     "mode_cmd");
  mkTopic(tSeason,      sizeof(tSeason),      "season");
  mkTopic(tSeasonCmd,   sizeof(tSeasonCmd),   "season_cmd");
  mkTopic(tAvail,       sizeof(tAvail),       "availability");
  mkTopic(tSensor,      sizeof(tSensor),      "sensor");
  mkTopic(tInfo,        sizeof(tInfo),        "info");
  mkTopic(tCmd,         sizeof(tCmd),         "cmd");
  snprintf(tRelay, sizeof(tRelay), "riscaldamento/%s/state", cfg.zona);
}

// ============================================================
//                 FILESYSTEM (LittleFS, scrittura atomica)
// ============================================================
bool writeJsonAtomic(const char* path, JsonDocument& doc) {
  if (!fsOk) return false;
  char tmp[24];
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  File f = LittleFS.open(tmp, "w");
  if (!f) return false;
  size_t n = serializeJson(doc, f);
  f.close();
  if (n == 0) { LittleFS.remove(tmp); return false; }
  // rename su LittleFS sostituisce il file in modo atomico: un blackout a metà
  // lascia il vecchio file intatto, mai uno vuoto o troncato.
  if (LittleFS.rename(tmp, path)) return true;
  LittleFS.remove(path);
  return LittleFS.rename(tmp, path);
}

bool readJson(const char* path, JsonDocument& doc) {
  if (!fsOk) return false;
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  return err == DeserializationError::Ok;
}

bool saveNetConfig() {
  JSON_DOC(doc, 512);
  doc["server"]   = cfg.server;
  doc["port"]     = cfg.port;
  doc["user"]     = cfg.user;
  doc["pass"]     = cfg.pass;
  doc["zona"]     = cfg.zona;
  doc["offset"]   = cfg.offset;
  doc["ota_pass"] = cfg.otaPass;
  doc["oled_off"] = cfg.oledOff;
  doc["isteresi"] = cfg.hyst;
  return writeJsonAtomic(NET_FILE, doc);
}

void loadNetConfig() {
  JSON_DOC(doc, 512);
  if (!readJson(NET_FILE, doc)) return;
  strlcpy(cfg.server,  doc["server"]   | "",     sizeof(cfg.server));
  strlcpy(cfg.port,    doc["port"]     | "1883", sizeof(cfg.port));
  strlcpy(cfg.user,    doc["user"]     | "",     sizeof(cfg.user));
  strlcpy(cfg.pass,    doc["pass"]     | "",     sizeof(cfg.pass));
  strlcpy(cfg.zona,    doc["zona"]     | "",     sizeof(cfg.zona));
  strlcpy(cfg.offset,  doc["offset"]   | "0.0",  sizeof(cfg.offset));
  strlcpy(cfg.otaPass, doc["ota_pass"] | "",     sizeof(cfg.otaPass));
  strlcpy(cfg.oledOff, doc["oled_off"] | "0",    sizeof(cfg.oledOff));
  strlcpy(cfg.hyst,    doc["isteresi"] | "0.3",  sizeof(cfg.hyst));
}

bool saveState() {
  JSON_DOC(doc, 128);
  doc["setpoint"] = st.setpoint;
  doc["season"]   = st.winter ? "winter" : "summer";
  doc["enabled"]  = st.enabled;
  bool ok = writeJsonAtomic(STATE_FILE, doc);
  if (ok) stSaved = st;
  return ok;
}

void loadState() {
  JSON_DOC(doc, 128);
  if (!readJson(STATE_FILE, doc)) return;
  float sp = doc["setpoint"] | 21.0f;
  if (isfinite(sp)) st.setpoint = constrain(sp, SP_MIN, SP_MAX);
  st.winter  = strcmp(doc["season"] | "winter", "summer") != 0;
  st.enabled = doc["enabled"] | true;
}

// Primo avvio dopo il firmware v1 (SPIFFS): recupera credenziali MQTT e stato,
// poi formatta la partizione in LittleFS. Succede una sola volta.
void fsBegin() {
  LittleFSConfig lcfg;
  lcfg.setAutoFormat(false);
  LittleFS.setConfig(lcfg);
  if (LittleFS.begin() || LittleFS.begin()) { fsOk = true; return; }

  JSON_DOC(old, 512);
  bool haveOld = false;
  SPIFFSConfig scfg;
  scfg.setAutoFormat(false);
  SPIFFS.setConfig(scfg);
  if (SPIFFS.begin()) {
    File f = SPIFFS.open("/config.json", "r");
    if (f) {
      haveOld = (deserializeJson(old, f) == DeserializationError::Ok);
      f.close();
    }
    SPIFFS.end();
  }

  if (!LittleFS.format()) return;
  fsOk = LittleFS.begin();
  if (!fsOk || !haveOld) return;

  strlcpy(cfg.server, old["mqtt_server"] | "",     sizeof(cfg.server));
  strlcpy(cfg.port,   old["mqtt_port"]   | "1883", sizeof(cfg.port));
  strlcpy(cfg.user,   old["mqtt_user"]   | "",     sizeof(cfg.user));
  strlcpy(cfg.pass,   old["mqtt_pass"]   | "",     sizeof(cfg.pass));
  saveNetConfig();   // la zona manca: il portale si aprirà per chiederla

  if (!old["setpoint"].isNull()) {
    float sp = old["setpoint"] | 21.0f;
    if (isfinite(sp)) st.setpoint = constrain(sp, SP_MIN, SP_MAX);
    st.winter  = strcmp(old["season"] | "winter", "summer") != 0;
    st.enabled = old["enabled"] | true;
    saveState();
  }
}

// ============================================================
//                         DISPLAY
// ============================================================
void setContrast(uint8_t c) {
  if (c == contrastCur) return;
  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(c);
  contrastCur = c;
}

void showMsgNow(const char* l1, const char* l2) {
  setContrast(CONTRAST_ON);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 8);
  display.print(l1);
  display.setCursor(0, 20);
  display.print(l2);
  display.display();
}

void drawOta(uint8_t pct) {
  setContrast(CONTRAST_ON);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("Aggiornamento "));
  display.print(pct);
  display.print('%');
  display.drawRect(0, 14, 128, 10, SSD1306_WHITE);
  display.fillRect(2, 16, (uint16_t)124 * pct / 100, 6, SSD1306_WHITE);
  display.setCursor(0, 25);
  display.print(F("Non spegnere"));
  display.display();
}

void showScreen(Screen s) { screen = s; screenSince = millis(); }
void userActivity()       { lastActivity = millis(); }

void showAlert(const char* a, const char* b) {
  strlcpy(alert1, a, sizeof(alert1));
  strlcpy(alert2, b, sizeof(alert2));
  showScreen(SCR_ALERT);
}

// Area del numero grande: a sinistra, la colonna di destra (x >= 98) è per
// icone e setpoint.
const int BIG_AREA_W   = 96;
const int BIG_BASELINE = 27;     // cifre alte 25 px: occupano le righe 3..27

bool heatingRequest();

bool blinkPhase() { return (millis() / BLINK_MS) % 2 == 0; }

// Numero grande con il simbolo dei gradi, centrato nell'area di sinistra.
void drawBigTemp(const char* txt, int dx, int dy) {
  display.setFont(&FreeSansBold18pt7b);
  int16_t x1, y1; uint16_t w, h;
  display.getTextBounds(txt, 0, 0, &x1, &y1, &w, &h);
  int total = (int)w + 8;                      // + spazio e cerchietto dei gradi
  int x = (BIG_AREA_W - total) / 2 - x1 + dx;
  if (x < -x1) x = -x1;
  display.setCursor(x, BIG_BASELINE + dy);
  display.print(txt);
  display.setFont(nullptr);
  display.drawCircle(x + x1 + (int)w + 5, BIG_BASELINE - 21 + dy, 2, SSD1306_WHITE);
}

// Etichetta in negativo in alto a destra (SET, WEB).
void drawTag(const char* t) {
  int w = (int)strlen(t) * 6 + 3;
  display.fillRect(SCREEN_WIDTH - w, 0, w, 9, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(SCREEN_WIDTH - w + 2, 1);
  display.print(t);
  display.setTextColor(SSD1306_WHITE);
}

// Centralina ferma: lo dice il suo LWT (availability=offline, arriva dal broker
// dopo ~45 s) oppure il silenzio: niente stato della zona da CTRL_SILENT_MS
// mentre il termostato è connesso. Il silenzio si valuta solo se uno stato è
// già arrivato almeno una volta (zona con lo stesso nome nella centralina).
bool ctrlDown() { return ctrlOnline == 0 || ctrlSilent || ctrlStuck; }

void checkCtrlSilence() {
  bool silent = mqtt.connected() && relayState >= 0 &&
                millis() - mqttSince >= CTRL_SILENT_MS &&
                millis() - lastRelayMsg >= CTRL_SILENT_MS;
  if (silent != ctrlSilent) {
    ctrlSilent = silent;
    if (silent) logEvent("Centralina non risponde: nessuno stato da %lu s", (unsigned long)(CTRL_SILENT_MS / 1000));
    else        logEvent("Centralina di nuovo raggiungibile");
  }
  // Timeout della richiesta: si chiede calore, la centralina risponde, ma il
  // relè resta spento oltre l'attesa massima normale (es. centralina in
  // estate, pulsante "tutto spento" premuto di continuo, relè guasto).
  bool waiting = heatingRequest() && relayState == 0 && !ctrlSilent && ctrlOnline != 0;
  if (!waiting) relayWaitSince = 0;
  else if (!relayWaitSince) relayWaitSince = millis() ? millis() : 1;
  bool stuck = relayWaitSince && millis() - relayWaitSince >= RELAY_WAIT_MS;
  if (stuck != ctrlStuck) {
    ctrlStuck = stuck;
    if (stuck) logEvent("Centralina non accende il rele: richiesta inviata da %lu min", (unsigned long)(RELAY_WAIT_MS / 60000));
    else       logEvent("Richiesta di nuovo allineata con la centralina");
  }
}

// Icona in alto a destra: sempre visibile, piena o vuota.
//   inverno: fiamma piena = relè acceso, vuota = spento; se la richiesta del
//            termostato e il relè non coincidono ancora (tempi minimi della
//            centralina) lampeggia tra piena e vuota. Stato del relè non noto
//            (niente centralina): segue la richiesta.
//   centralina offline o muta da 30 s mentre si chiede calore: triangolo
//            che lampeggia.
//   estate:  fiocco in un dischetto pieno = raffrescamento richiesto,
//            fiocco a righe sottili = a riposo.
void drawHeatIcon() {
  const int x = SCREEN_WIDTH - ICON_W, y = 0;
  if (!st.enabled) {
    display.setCursor(110, 0);
    display.print(F("OFF"));
    return;
  }
  const uint8_t* icon;
  if (!st.winter) {
    if (callForHeat) {
      // raffrescamento richiesto: fiocco "pieno" = dischetto bianco con il fiocco in nero
      display.fillCircle(x + ICON_W / 2, y + ICON_H / 2, ICON_W / 2, SSD1306_WHITE);
      display.drawBitmap(x + 2, y + 2, ICON_SNOW_SMALL, 7, 7, SSD1306_BLACK);
      return;
    }
    icon = ICON_SNOW_EMPTY;
  } else {
    bool req = heatingRequest();
    if (req && ctrlDown()) {
      icon = blinkPhase() ? ICON_WARN : ICON_FLAME_EMPTY;
    } else {
      bool relayOn = relayState < 0 ? req : relayState == 1;
      bool waiting = relayState >= 0 && relayOn != req;
      bool full = waiting ? blinkPhase() : relayOn;
      icon = full ? ICON_FLAME : ICON_FLAME_EMPTY;
    }
  }
  display.drawBitmap(x, y, icon, ICON_W, ICON_H, SSD1306_WHITE);
}

// Icona barrata: una linea nera e una bianca accostate, leggibile anche sopra
// i pixel accesi.
void strikeIcon(int x, int y, int w, int h) {
  display.drawLine(x + 1, y + h, x + w, y + 1, SSD1306_BLACK);
  display.drawLine(x, y + h - 1, x + w - 1, y, SSD1306_WHITE);
}

// In basso a destra: simbolo WiFi e frecce della comunicazione MQTT,
// barrati quando la connessione manca.
void drawLinks() {
  const int y = SCREEN_HEIGHT - 8;
  const int xw = SCREEN_WIDTH - 9 - 3 - 11, xm = SCREEN_WIDTH - 9;
  display.drawBitmap(xw, y, ICON_WIFI, 11, 8, SSD1306_WHITE);
  if (WiFi.status() != WL_CONNECTED) strikeIcon(xw, y, 11, 8);
  display.drawBitmap(xm, y, ICON_LINK, 9, 8, SSD1306_WHITE);
  if (!mqtt.connected()) strikeIcon(xm, y, 9, 8);
}

// Setpoint piccolo a destra, allineato al bordo: "►21.5".
void drawSmallSetpoint() {
  char b[10];
  b[0] = 0x10;                                   // triangolino del font di sistema
  dtostrf(st.setpoint, 0, 1, b + 1);
  display.setCursor(SCREEN_WIDTH - (int)strlen(b) * 6 + 1, 12);
  display.print(b);
}

void drawAmbient() {
  if (sensorError) {
    display.setCursor(0, 8);
    display.print(F("Sensore"));
    display.setCursor(0, 20);
    display.print(F("non rilevato"));
  } else {
    // micro-spostamento anti burn-in del numero grande
    static const int8_t SX[5] = { 0, 2, -2, 1, -1 };
    static const int8_t SY[5] = { 0, 1,  2, 1,  0 };
    uint8_t k = (millis() / SHIFT_PERIOD_MS) % 5;
    char buf[12];
    if (isnan(tempC)) strcpy(buf, "--.-");
    else              dtostrf(tempC, 0, 1, buf);
    drawBigTemp(buf, SX[k], SY[k]);
  }
  drawSmallSetpoint();
  drawHeatIcon();
  drawLinks();
}

// Riga di testo piccolo tagliata alla larghezza del display (21 caratteri).
void infoLine(uint8_t row, const char* txt) {
  char b[22];
  strlcpy(b, txt, sizeof(b));
  display.setCursor(0, row * 8);
  display.print(b);
}

void drawInfo() {
  char b[48];
  bool w = WiFi.status() == WL_CONNECTED;
  if (w) snprintf(b, sizeof(b), "IP %s", WiFi.localIP().toString().c_str());
  else   strlcpy(b, "WiFi non connesso", sizeof(b));
  infoLine(0, b);
  snprintf(b, sizeof(b), "%s.local", hostName);
  infoLine(1, b);
  if (w) snprintf(b, sizeof(b), "WiFi %ddBm MQTT %s", WiFi.RSSI(), mqtt.connected() ? "ok" : "no");
  else   snprintf(b, sizeof(b), "MQTT %s", mqtt.connected() ? "ok" : "no");
  infoLine(2, b);
  snprintf(b, sizeof(b), "%s  v%s", cfg.zona, FW_VERSION);
  infoLine(3, b);
}

void drawPortalHelp() {
  display.setCursor(0, 0);
  display.print(F("CONFIGURA DA WEB"));
  display.setCursor(0, 8);
  display.print(F("WiFi: "));
  display.print(apName);
  display.setCursor(0, 16);
  display.print(F("Pass: "));
  display.print(AP_PASS);
  display.setCursor(0, 24);
  if (!cfg.zona[0]) display.print(F("Manca la zona!"));
  else              display.print(F("Apri 192.168.4.1"));
}

void render() {
  display.clearDisplay();
  display.setTextWrap(false);
  display.setFont(nullptr);
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  char buf[12];

  if (portalActive) {
    // istruzioni per 5 s, poi 3 s di temperatura con l'etichetta CONFIG
    // (modalità configurazione), se c'è una lettura valida
    bool temp = cfg.zona[0] && !sensorError && !isnan(tempC) && (millis() / 1000) % 8 >= 5;
    if (temp) {
      drawAmbient();
      drawTag("CONFIG");
    } else {
      drawPortalHelp();
    }
  } else {
    switch (screen) {
      case SCR_ALERT:
        display.setFont(&FreeSansBold9pt7b);
        display.setCursor(0, 13);
        display.print(alert1);
        display.setFont(nullptr);
        display.setCursor(0, 22);
        display.print(alert2);
        drawLinks();
        break;

      case SCR_INFO:
        drawInfo();
        break;

      case SCR_SEASON: {
        const char* t = st.winter ? "INVERNO" : "ESTATE";
        display.setFont(&FreeSansBold12pt7b);
        int16_t x1, y1; uint16_t w, h;
        display.getTextBounds(t, 0, 0, &x1, &y1, &w, &h);
        display.setCursor((SCREEN_WIDTH - ICON_W - 2 - (int)w) / 2 - x1, 24);
        display.print(t);
        display.setFont(nullptr);
        display.drawBitmap(SCREEN_WIDTH - ICON_W, 10, st.winter ? ICON_FLAME : ICON_SNOW_EMPTY, ICON_W, ICON_H, SSD1306_WHITE);
        break;
      }

      case SCR_SETPOINT:
        if (st.enabled) {
          dtostrf(st.setpoint, 0, 1, buf);
          drawBigTemp(buf, 0, 0);
        } else {
          int16_t x1, y1; uint16_t w, h;
          display.setFont(&FreeSansBold18pt7b);
          display.getTextBounds("OFF", 0, 0, &x1, &y1, &w, &h);
          display.setCursor((BIG_AREA_W - (int)w) / 2 - x1, BIG_BASELINE);
          display.print("OFF");
          display.setFont(nullptr);
        }
        drawTag("SET");
        drawLinks();
        break;

      case SCR_AMBIENT:
      default:
        drawAmbient();
        break;
    }
  }
  display.display();
}

// Accende/spegne il pannello. Prima di riaccenderlo ridisegna, così non
// compare per un istante il frame vecchio.
void setPanel(bool on) {
  if (on == panelOn) return;
  if (on) render();
  display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
  panelOn = on;
}

void updateContrast() {
  uint32_t idle = millis() - lastActivity;
  bool bright = portalActive || screen != SCR_AMBIENT || sensorError || idle < DIM_AFTER_MS;
  // Spento solo a riposo: mai con portale, sensore guasto o una schermata
  // aperta dall'utente (gli avvisi di connessione non lo riaccendono).
  bool busy = portalActive || sensorError || (screen != SCR_AMBIENT && screen != SCR_ALERT);
  setPanel(!(oledOffMin && !busy && idle >= (uint32_t)oledOffMin * 60000UL));
  setContrast(bright ? CONTRAST_ON : CONTRAST_DIM);
}

// ============================================================
//                     LOGICA TERMOSTATO
// ============================================================
void updateHeating() {
  static bool lastWinter = st.winter;
  bool prev = callForHeat;
  // Cambio di stagione: la richiesta dell'altra stagione non vale più (con la
  // temperatura dentro la banda di isteresi resterebbe accesa: es. estate ->
  // inverno a 21.1 con setpoint 21 chiederebbe calore).
  if (st.winter != lastWinter) {
    if (callForHeat) logEvent("Richiesta %s OFF (cambio stagione)", lastWinter ? "calore" : "raffrescamento");
    lastWinter = st.winter;
    callForHeat = prev = false;
  }
  if (!st.enabled || isnan(tempC)) {
    callForHeat = false;
  } else if (st.winter) {
    if (tempC < st.setpoint - hystC)      callForHeat = true;
    else if (tempC > st.setpoint + hystC) callForHeat = false;
  } else {
    if (tempC > st.setpoint + hystC)      callForHeat = true;
    else if (tempC < st.setpoint - hystC) callForHeat = false;
  }
  if (callForHeat != prev) {
    char t[10], sp[10];
    if (isnan(tempC)) strcpy(t, "--"); else dtostrf(tempC, 0, 1, t);
    dtostrf(st.setpoint, 0, 1, sp);
    logEvent("Richiesta %s %s (T %s, SP %s)", st.winter ? "calore" : "raffrescamento",
         callForHeat ? "ON" : "OFF", t, sp);
  }
}

const char* modeStr()   { return st.enabled ? (st.winter ? "heat" : "cool") : "off"; }
const char* actionStr() {
  if (!st.enabled) return "off";
  if (callForHeat) return st.winter ? "heating" : "cooling";
  return "idle";
}

// heating comanda la centralina del RISCALDAMENTO: in estate la richiesta è di
// raffrescamento (visibile in action=cooling) e heating resta sempre OFF.
bool heatingRequest() { return st.enabled && st.winter && callForHeat; }

void publishHeating() {
  updateHeating();
  if (!mqtt.connected()) return;
  mqtt.publish(tHeating, heatingRequest() ? "ON" : "OFF", true);
  mqtt.publish(tAction, actionStr(), true);
}

void publishAll() {
  if (!mqtt.connected()) return;
  char b[16];
  if (!isnan(tempC)) { dtostrf(tempC, 0, 2, b); mqtt.publish(tTemp, b, true); }
  dtostrf(st.setpoint, 0, 1, b);
  mqtt.publish(tSetpoint, b, true);
  mqtt.publish(tMode, modeStr(), true);
  mqtt.publish(tSeason, st.winter ? "winter" : "summer", true);
  mqtt.publish(tSensor, sensorError ? "error" : "ok", true);
  publishHeating();
}

void publishInfo() {
  if (!mqtt.connected()) return;
  char b[256];
  snprintf(b, sizeof(b),
    "{\"fw\":\"%s\",\"host\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"reset\":\"%s\","
    "\"heap\":%u,\"uptime_s\":%lu,\"offset\":%s}",
    FW_VERSION, hostName, WiFi.localIP().toString().c_str(), WiFi.RSSI(),
    resetReason, ESP.getFreeHeap(), (unsigned long)(millis() / 1000UL), cfg.offset);
  mqtt.publish(tInfo, b, true);
}

// Ogni modifica di setpoint/modo/stagione passa da qui: pubblica subito e
// programma il salvataggio in flash (differito, solo se cambiato davvero).
void stateChanged() {
  stateDirty = true;
  stateChangedAt = millis();
  publishAll();
}

void setSetpoint(float v) {
  if (!isfinite(v)) return;
  v = constrain(v, SP_MIN, SP_MAX);
  st.setpoint = roundf(v * 10.0f) / 10.0f;
  stateChanged();
}

void saveStateIfNeeded() {
  if (!stateDirty || millis() - stateChangedAt < STATE_SAVE_DELAY_MS) return;
  stateDirty = false;
  if (fabsf(st.setpoint - stSaved.setpoint) > 0.01f ||
      st.winter != stSaved.winter || st.enabled != stSaved.enabled) {
    char sp[10];
    dtostrf(st.setpoint, 0, 1, sp);
    bool ok = saveState();
    logEvent("%s: SP %s, %s, %s", ok ? "Stato salvato" : "ERRORE salvataggio stato",
         sp, st.winter ? "inverno" : "estate", st.enabled ? "acceso" : "spento");
  }
}

void handleSensor() {
  static bool waiting = false;
  static uint32_t tStart = 0, tLast = 0;
  uint32_t now = millis();

  if (!waiting && now - tLast >= SENSOR_PERIOD_MS) {
    tLast = now;
    sensors.requestTemperatures();   // non bloccante (setWaitForConversion(false))
    tStart = now;
    waiting = true;
  } else if (waiting && now - tStart >= CONV_MS) {
    waiting = false;
    float raw = sensors.getTempCByIndex(0);
    rawC = raw;
    // -127 = sensore assente, 85.0 = valore di reset all'accensione del DS18B20
    bool valid = raw != DEVICE_DISCONNECTED_C && raw != 85.0f && raw > -30.0f && raw < 70.0f;
    char r[10];
    dtostrf(raw, 0, 1, r);
    if (valid) {
      tempC = raw + tempOffset;
      sensorBad = 0;
      if (sensorError) { sensorError = false; logEvent("Sensore ripristinato (%s C)", r); publishAll(); }
    } else if (sensorBad < 255 && ++sensorBad >= SENSOR_BAD_LIMIT && !sensorError) {
      // una lettura sbagliata isolata non fa nulla; 3 di fila = guasto
      sensorError = true;
      tempC = NAN;
      logEvent("Sensore GUASTO: %u letture errate (ultima %s)", (unsigned)sensorBad, r);
      publishAll();   // pubblica sensor=error e heating=OFF
    } else if (!sensorError) {
      logEvent("Lettura sensore scartata (%s)", r);
    }
    bool prev = callForHeat;
    updateHeating();
    if (prev != callForHeat) publishHeating();
  }
}

// ============================================================
//                        PULSANTI / ENCODER
// ============================================================
void startPortal(const char* why);
void factoryReset();

void handleEncoder() {
  noInterrupts();
  int16_t d = encSteps;
  encSteps = 0;
  interrupts();
  if (!d) return;

  if (!panelOn) { userActivity(); return; }   // display spento: lo scatto lo riaccende soltanto
  userActivity();
  if (screen != SCR_SETPOINT) {
    // primo scatto: mostra il setpoint senza cambiarlo
    showScreen(SCR_SETPOINT);
    return;
  }
  if (!st.enabled) {
    // spento: in su si riaccende al minimo, in giù resta spento
    if (d > 0) {
      st.enabled = true;
      logEvent("Acceso da manopola");
      setSetpoint(SP_MIN);
    }
    return;
  }
  if (d < 0 && st.setpoint <= SP_MIN + 0.01f) {
    // già al minimo: uno scatto in più spegne
    st.enabled = false;
    logEvent("Spento da manopola");
    stateChanged();
    return;
  }
  setSetpoint(st.setpoint + d * 0.5f);   // un giro veloce si ferma al minimo
}

void handleButton() {
  static bool stable = HIGH, lastRaw = HIGH, portalFired = false, wakePress = false;
  static uint32_t tRaw = 0, tPress = 0;
  uint32_t now = millis();
  bool raw = digitalRead(PIN_ENC_SW);

  if (raw != lastRaw) { lastRaw = raw; tRaw = now; }
  if (now - tRaw >= BTN_DEBOUNCE_MS && raw != stable) {
    stable = raw;
    if (stable == LOW) {
      tPress = now;
      portalFired = false;
      wakePress = !panelOn;      // display spento: questa pressione lo riaccende soltanto
    } else if (!portalFired && !wakePress) {
      if (now - tPress >= SEASON_PRESS_MS) {
        st.winter  = !st.winter;
        st.enabled = true;
        logEvent("Stagione %s da pulsante", st.winter ? "inverno" : "estate");
        stateChanged();
        showScreen(SCR_SEASON);
      } else {
        showScreen(screen == SCR_INFO ? SCR_AMBIENT : SCR_INFO);   // pressione breve
      }
    }
    userActivity();
  }
  if (stable == LOW && !portalFired && now - tPress >= PORTAL_PRESS_MS) {
    portalFired = true;
    startPortal("encoder");
  }
}

void handleFlashButton() {
  static bool down = false;
  static uint32_t t0 = 0;
  if (digitalRead(PIN_FLASH) == LOW) {
    if (!down) { down = true; t0 = millis(); }
    else if (millis() - t0 >= FACTORY_PRESS_MS) { logEvent("Reset di fabbrica (tasto FLASH)"); factoryReset(); }
  } else {
    down = false;
  }
}

// ============================================================
//                       MQTT
// ============================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[32];
  if (length >= sizeof(msg)) length = sizeof(msg) - 1;
  memcpy(msg, payload, length);
  msg[length] = '\0';
  // trim + minuscolo
  char* m = msg;
  while (*m == ' ') m++;
  for (char* p = m + strlen(m); p > m && (p[-1] == ' ' || p[-1] == '\r' || p[-1] == '\n'); ) *--p = '\0';
  for (char* p = m; *p; ++p) *p = (char)tolower((unsigned char)*p);

  const char* suffix = strrchr(topic, '/');
  suffix = suffix ? suffix + 1 : topic;

  if (strcmp(topic, tRelay) == 0) {
    lastRelayMsg = millis();
    int8_t v = strcmp(m, "on") == 0 ? 1 : (strcmp(m, "off") == 0 ? 0 : relayState);
    if (v != relayState && v >= 0) logEvent("Rele in centralina %s", v ? "ON" : "OFF");
    relayState = v;
    return;
  }
  if (strcmp(topic, T_CTRL_AVAIL) == 0) {
    int8_t v = strcmp(m, "online") == 0 ? 1 : (strcmp(m, "offline") == 0 ? 0 : ctrlOnline);
    if (v != ctrlOnline && v >= 0) logEvent("Centralina %s", v ? "online" : "OFFLINE");
    ctrlOnline = v;
    return;
  }
  if (strcmp(topic, tSetpointCmd) == 0) {
    float v;
    if (parseFloatStrict(m, v)) {
      char sp[10];   // prima il comando, poi (in setSetpoint) l'eventuale cambio di richiesta
      dtostrf(roundf(constrain(v, SP_MIN, SP_MAX) * 10.0f) / 10.0f, 0, 1, sp);
      logEvent("Setpoint %s da MQTT", sp);
      setSetpoint(v);
      showScreen(SCR_SETPOINT);
      userActivity();
    } else {
      logEvent("Comando ignorato %s: '%s'", suffix, m);
    }
  } else if (strcmp(topic, tModeCmd) == 0) {
    if      (strcmp(m, "off")  == 0) { st.enabled = false; }
    else if (strcmp(m, "heat") == 0) { st.enabled = true; st.winter = true;  }
    else if (strcmp(m, "cool") == 0) { st.enabled = true; st.winter = false; }
    else { logEvent("Comando ignorato %s: '%s'", suffix, m); return; }
    logEvent("Modo %s da MQTT", m);
    stateChanged();
  } else if (strcmp(topic, tSeasonCmd) == 0) {
    if      (strcmp(m, "winter") == 0) st.winter = true;
    else if (strcmp(m, "summer") == 0) st.winter = false;
    else { logEvent("Comando ignorato %s: '%s'", suffix, m); return; }
    st.enabled = true;
    logEvent("Stagione %s da MQTT", m);
    stateChanged();
    showScreen(SCR_SEASON);
    userActivity();
  } else if (strcmp(topic, tCmd) == 0) {
    if (strcmp(m, "restart") == 0) {
      logEvent("Riavvio richiesto via MQTT");
      restartPending = true;
      restartAt = millis() + RESTART_DELAY_MS;
    } else {
      logEvent("Comando ignorato %s: '%s'", suffix, m);
    }
  }
}

void ensureMqtt() {
  static bool tried = false;
  static uint32_t lastAttempt = 0;
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED || otaRunning) return;
  if (tried && millis() - lastAttempt < MQTT_RETRY_MS) return;
  tried = true;
  lastAttempt = millis();

  char cid[24];
  snprintf(cid, sizeof(cid), "thermo-%06x", ESP.getChipId());
  bool auth = cfg.user[0] != '\0';
  static uint16_t fails = 0;
  bool ok = mqtt.connect(cid, auth ? cfg.user : nullptr, auth ? cfg.pass : nullptr,
                         tAvail, 1, true, "offline");
  if (!ok) {
    // il primo errore e poi uno al minuto circa (un tentativo ogni 5 s)
    if (fails++ % 12 == 0)
      logEvent("MQTT: connessione a %s:%s fallita (stato %d, tentativo %u)",
           cfg.server, cfg.port, mqtt.state(), (unsigned)fails);
    return;
  }
  fails = 0;

  mqtt.subscribe(tSetpointCmd);
  mqtt.subscribe(tModeCmd);
  mqtt.subscribe(tSeasonCmd);
  mqtt.subscribe(tCmd);
  mqttSince = millis();
  mqtt.subscribe(tRelay);          // stato vero del relè, per l'icona sul display
  mqtt.subscribe(T_CTRL_AVAIL);
  mqtt.publish(tAvail, "online", true);
  publishInfo();
  publishAll();
}

// ============================================================
//                    WIFI / PORTALE / OTA
// ============================================================
void onPortalSave() {
  strlcpy(cfg.server,  pServer->getValue(), sizeof(cfg.server));
  strlcpy(cfg.port,    pPort->getValue(),   sizeof(cfg.port));
  strlcpy(cfg.user,    pUser->getValue(),   sizeof(cfg.user));
  strlcpy(cfg.pass,    pPass->getValue(),   sizeof(cfg.pass));
  strlcpy(cfg.zona,    pZona->getValue(),   sizeof(cfg.zona));
  strlcpy(cfg.offset,  pOffset->getValue(), sizeof(cfg.offset));
  strlcpy(cfg.otaPass, pOta->getValue(),    sizeof(cfg.otaPass));
  strlcpy(cfg.oledOff, pOled->getValue(),   sizeof(cfg.oledOff));
  strlcpy(cfg.hyst,    pHyst->getValue(),   sizeof(cfg.hyst));
  applyOledOff();
  applyHyst();
  if (!cfg.port[0]) strlcpy(cfg.port, "1883", sizeof(cfg.port));
  sanitizeZone(cfg.zona);
  applyOffset();
  bool ok = saveNetConfig();
  logEvent("%s dal portale (zona %s): riavvio", ok ? "Configurazione salvata" : "ERRORE salvataggio configurazione", cfg.zona);
  restartPending = true;
  restartAt = millis() + RESTART_DELAY_MS;
}

void onWifiSaved() {
  // chiamata solo se la connessione alla nuova rete è riuscita
  logEvent("Nuova rete WiFi salvata: riavvio");
  restartPending = true;
  restartAt = millis() + RESTART_DELAY_MS;
}

void onPortalOta() {
  logEvent("Aggiornamento firmware dal portale avviato");
  otaRunning = true;
  portalOta  = true;
  otaSince   = millis();
  drawOta(0);
}

// ============================================================
//            PAGINA DI STATO, JSON E LOG (portale web)
// ============================================================
// Le pagine stanno sul server web del portale WiFiManager, che resta sempre
// attivo sull'IP di casa (startWebPortal). Le aggiungiamo con il callback
// setWebServerCallback, così esistono sia in modalità "rete di casa" sia
// quando è aperta la rete ESP_Config.
static const char STATUS_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="it"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Termostato</title><style>
body{background:#060606;color:#eee;font-family:verdana,sans-serif;margin:0;padding:12px}
.w{max-width:520px;margin:auto}h1{font-size:1.4em;margin:.3em 0}
.big{font-size:3em;font-weight:bold}.sub{color:#9aa}
.card{background:#1a1a1a;border-radius:8px;padding:10px 12px;margin:10px 0}
table{width:100%;border-collapse:collapse}td{padding:3px 0;vertical-align:top}td:first-child{color:#9aa;width:45%}
.ok{color:#5c5}.ko{color:#e55}.on{color:#fa3}
pre{white-space:pre-wrap;font-size:.8em;margin:0;max-height:60vh;overflow:auto}
a.b{display:block;text-align:center;background:#1fa3ec;color:#fff;border-radius:6px;padding:9px;text-decoration:none;margin-top:8px}
</style></head><body><div class="w">
<h1 id="z">Termostato</h1><div class="sub" id="u">caricamento...</div>
<div class="card"><span class="big" id="t">--</span> <span id="ic"></span>
<div>Setpoint <b id="sp">--</b> &middot; <span id="md"></span></div></div>
<div class="card"><table id="tb"></table></div>
<div class="card"><b>Log eventi</b> <span class="sub">(dal pi&ugrave; vecchio al pi&ugrave; recente)</span><pre id="lg"></pre></div>
<a class="b" href="/">Configurazione e aggiornamento</a>
</div><script>
function e(i){return document.getElementById(i)}
function row(k,v,c){var r=document.createElement('tr'),a=document.createElement('td'),b=document.createElement('td');a.textContent=k;b.textContent=v;if(c)b.className=c;r.appendChild(a);r.appendChild(b);return r}
function up(s){var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return(d?d+'g ':'')+h+'h '+m+'m'}
var MD={heat:'Riscaldamento',cool:'Raffrescamento',off:'Spento'};
function st(){fetch('/stato.json',{cache:'no-store'}).then(function(r){return r.json()}).then(function(s){
e('z').textContent='Termostato '+s.zona;
e('t').textContent=s.temp==null?'--':s.temp.toFixed(1)+' °C';
e('sp').textContent=s.setpoint.toFixed(1)+' °C';
e('md').textContent=MD[s.mode]||s.mode;
e('ic').textContent=s.action=='heating'?'🔥':(s.action=='cooling'?'❄️':'');
var t=e('tb');t.textContent='';
t.appendChild(row('Richiesta',s.action=='heating'?'calore ON':(s.action=='cooling'?'raffrescamento ON':(s.action=='off'?'spento':'nessuna')),s.action=='idle'||s.action=='off'?'':'on'));
t.appendChild(row('Comando alla centralina',s.heating));
var cd=s.centralina=='offline'||s.centralina=='non risponde';
t.appendChild(row('Rel\u00e8 in centralina',cd?'centralina '+s.centralina.toUpperCase():(s.rele==null?'non noto':s.rele),cd?'ko':(s.rele=='ON'?'on':'')));
t.appendChild(row('Stagione',s.season=='winter'?'inverno':'estate'));
t.appendChild(row('Isteresi','\u00b1'+s.isteresi+' °C'));
t.appendChild(row('Sensore',s.sensor=='ok'?'OK':'GUASTO',s.sensor=='ok'?'ok':'ko'));
t.appendChild(row('Lettura grezza',s.raw==null?'--':s.raw.toFixed(2)+' °C (correzione '+s.offset+')'));
t.appendChild(row('WiFi',s.wifi?(s.ssid+' · '+s.rssi+' dBm'):'non connesso',s.wifi?'ok':'ko'));
t.appendChild(row('MQTT',(s.mqtt?'connesso':'non connesso')+' · '+s.mqtt_server,s.mqtt?'ok':'ko'));
t.appendChild(row('IP / nome',s.ip+' · '+s.host+'.local'));
t.appendChild(row('Acceso da',up(s.uptime_s)));
t.appendChild(row('Ultimo riavvio',s.reset));
t.appendChild(row('Firmware',s.fw+(s.ota?' · OTA attivo':' · OTA da IDE disattivato')));
t.appendChild(row('Memoria libera',s.heap+' byte'));
if(s.portal)t.appendChild(row('Portale ESP_Config','aperto','on'));
e('u').textContent='Aggiornato '+(s.ora||new Date().toLocaleTimeString());
}).catch(function(){e('u').textContent='Termostato non raggiungibile'})}
function lg(){fetch('/log',{cache:'no-store'}).then(function(r){return r.text()}).then(function(t){var p=e('lg'),b=p.scrollTop+p.clientHeight>=p.scrollHeight-5;p.textContent=t;if(b)p.scrollTop=p.scrollHeight})}
st();lg();setInterval(st,3000);setInterval(lg,5000);
</script></body></html>)HTML";

void currentTimeStr(char* b, size_t n) {
  time_t t = pzNow();
  if (!t) { b[0] = '\0'; return; }
  struct tm tmv;
  localtime_r(&t, &tmv);
  strftime(b, n, "%d/%m/%Y %H:%M:%S", &tmv);
}

void buildStatusJson(char* buf, size_t n) {
  JsonW j(buf, n);
  char ora[24];
  currentTimeStr(ora, sizeof(ora));
  bool w = WiFi.status() == WL_CONNECTED;
  j.obj();
  j.key("fw").str(FW_VERSION);
  j.key("zona").str(cfg.zona);
  j.key("host").str(hostName);
  j.key("ip").str(WiFi.localIP().toString().c_str());
  j.key("wifi").boolean(w);
  j.key("ssid").str(w ? WiFi.SSID().c_str() : "");
  j.key("rssi").integer(w ? WiFi.RSSI() : 0);
  j.key("mqtt").boolean(mqtt.connected());
  j.key("mqtt_server").str(cfg.server);
  j.key("uptime_s").integer((long)(millis() / 1000UL));
  if (ora[0]) j.key("ora").str(ora); else j.key("ora").null();
  j.key("reset").str(resetReason);
  j.key("heap").integer((long)ESP.getFreeHeap());
  j.key("temp").num(tempC, 2);
  j.key("raw").num(rawC, 2);
  j.key("offset").str(cfg.offset);
  j.key("setpoint").num(st.setpoint, 1);
  j.key("mode").str(modeStr());
  j.key("season").str(st.winter ? "winter" : "summer");
  j.key("action").str(actionStr());
  j.key("heating").str(heatingRequest() ? "ON" : "OFF");
  j.key("sensor").str(sensorError ? "error" : "ok");
  if (relayState < 0) j.key("rele").null(); else j.key("rele").str(relayState ? "ON" : "OFF");
  if (ctrlDown())          j.key("centralina").str(ctrlOnline == 0 ? "offline" : (ctrlSilent ? "non risponde" : "non accende il rel\u00e8"));
  else if (ctrlOnline < 0) j.key("centralina").null();
  else                     j.key("centralina").str("online");
  j.key("display_off_min").integer((long)oledOffMin);
  j.key("isteresi").str(cfg.hyst);
  j.key("portal").boolean(portalActive);
  j.key("ota").boolean(otaStarted);
  j.key("log_totale").integer((long)pzLogTotal);
  j.endObj();
}

void sendStatusJson() {
  char buf[900];
  buildStatusJson(buf, sizeof(buf));
  wm.server->sendHeader("Cache-Control", "no-store");
  wm.server->send(200, "application/json", buf);
}

void sendLog() {
  char* buf = (char*)malloc(PZ_LOG_DUMP_SIZE);
  if (!buf) { wm.server->send(503, "text/plain", "memoria piena"); return; }
  logDump(buf, PZ_LOG_DUMP_SIZE);
  wm.server->sendHeader("Cache-Control", "no-store");
  wm.server->send(200, "text/plain; charset=utf-8", buf);
  free(buf);
}

void addWebRoutes() {
  wm.server->on("/stato",      []() { wm.server->send_P(200, "text/html; charset=utf-8", STATUS_PAGE); });
  wm.server->on("/stato.json", sendStatusJson);
  wm.server->on("/log",        sendLog);
}

// Riquadro in cima alla home del portale (WiFiManager lo rilegge a ogni
// apertura della pagina): solo numeri e nomi già ripuliti, niente HTML esterno.
void updateMenuHtml() {
  char t[10], sp[10];
  if (isnan(tempC)) strcpy(t, "--"); else dtostrf(tempC, 0, 1, t);
  dtostrf(st.setpoint, 0, 1, sp);
  const char* md = !st.enabled ? "Spento" : (st.winter ? "Riscaldamento" : "Raffrescamento");
  const char* rq = (st.enabled && callForHeat) ? (st.winter ? " &middot; richiesta calore" : " &middot; richiesta fresco") : "";
  snprintf(menuHtml, sizeof(menuHtml),
    "<div class='msg'><strong>%s &nbsp;%s &deg;C</strong><br/>Setpoint %s &deg;C &middot; %s%s<br/>"
    "<small>Sensore %s &middot; MQTT %s</small></div>"
    "<form action='/stato' method='get'><button>Stato e log</button></form><br/>\n",
    cfg.zona[0] ? cfg.zona : "Termostato", t, sp, md, rq,
    sensorError ? "GUASTO" : "ok", mqtt.connected() ? "connesso" : "non connesso");
}

void setupPortal() {
  static WiFiManagerParameter hMqtt("<h3>MQTT</h3>");
  static WiFiManagerParameter hDev("<h3>Termostato</h3>");
  static WiFiManagerParameter hOta("<h3>Aggiornamento OTA</h3>");
  pServer = new WiFiManagerParameter("server", "Server (IP o nome)", cfg.server, sizeof(cfg.server) - 1);
  pPort   = new WiFiManagerParameter("port",   "Porta",             cfg.port,   sizeof(cfg.port) - 1);
  pUser   = new WiFiManagerParameter("user",   "Utente",            cfg.user,   sizeof(cfg.user) - 1);
  pPass   = new WiFiManagerParameter("pass",   "Password",          cfg.pass,   sizeof(cfg.pass) - 1, "type='password'");
  pZona   = new WiFiManagerParameter("zona",   "Zona (es. Sala, Bagno, CameraGrande)", cfg.zona, sizeof(cfg.zona) - 1);
  pOffset = new WiFiManagerParameter("offset", "Correzione sensore &deg;C (es. -2.5)", cfg.offset, sizeof(cfg.offset) - 1);
  pOta    = new WiFiManagerParameter("ota",    "Password OTA (vuota = OTA da IDE disattivato)", cfg.otaPass, sizeof(cfg.otaPass) - 1, "type='password'");
  pHyst   = new WiFiManagerParameter("isteresi", "Isteresi &deg;C (0.1-1.0): si accende sotto setpoint meno isteresi, si spegne sopra setpoint pi&ugrave; isteresi", cfg.hyst, sizeof(cfg.hyst) - 1, "type='number' min='0.1' max='1' step='0.1'");
  pOled   = new WiFiManagerParameter("oled_off", "Spegni il display dopo minuti senza toccarlo (0 = mai)", cfg.oledOff, sizeof(cfg.oledOff) - 1, "type='number' min='0' max='240'");

  wm.addParameter(&hMqtt);
  wm.addParameter(pServer);
  wm.addParameter(pPort);
  wm.addParameter(pUser);
  wm.addParameter(pPass);
  wm.addParameter(&hDev);
  wm.addParameter(pZona);
  wm.addParameter(pOffset);
  wm.addParameter(pHyst);
  wm.addParameter(pOled);
  wm.addParameter(&hOta);
  wm.addParameter(pOta);

  // Menu ridotto all'essenziale: riquadro di stato, WiFi, Impostazioni
  // (MQTT/zona/OTA), aggiornamento firmware da browser, riavvio, chiudi.
  static const char* menu[] = { "custom", "wifi", "param", "update", "restart", "exit" };
  updateMenuHtml();
  wm.setCustomMenuHTML(menuHtml);
  wm.setWebServerCallback(addWebRoutes);
  wm.setAPClientCheck(true);         // ESP_Config non scade mentre qualcuno è collegato
  wm.setMenu(menu, sizeof(menu) / sizeof(menu[0]));
  wm.setTitle("PiZaff Termostato");
  wm.setClass("invert");
  wm.setDebugOutput(false);
  wm.setConfigPortalBlocking(false);
  wm.setBreakAfterConfig(false);     // WiFi sbagliato: resta nel portale e ripeti
  wm.setConnectTimeout(20);
  wm.setSaveParamsCallback(onPortalSave);
  wm.setSaveConfigCallback(onWifiSaved);
  wm.setPreOtaUpdateCallback(onPortalOta);
}

// Apre la rete ESP_Config (serve quando il WiFi di casa non c'è). Il portale
// sull'IP di casa, se attivo, viene fermato: i due usano lo stesso server web.
void startPortal(const char* why) {
  if (portalActive) return;
  if (wm.getWebPortalActive()) wm.stopWebPortal();
  WiFi.persistent(true);   // la nuova rete inserita nel portale va salvata in flash
  wm.setConfigPortalTimeout(configured ? PORTAL_TIMEOUT_S : 0);
  wm.startConfigPortal(apName, AP_PASS);
  portalActive = true;
  logEvent("Rete %s aperta (%s)", apName, why);
}

// Portale sull'IP di casa: sempre attivo quando la rete ESP_Config è chiusa.
void keepWebPortal() {
  if (!configured || portalActive || wm.getWebPortalActive()) return;
  wm.startWebPortal();
}

void startWifi() {
  // persistent(false): da qui in poi nessuna chiamata WiFi scrive in flash.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.hostname(hostName);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);   // il modem-sleep causa cadute MQTT su molti AP
  WiFi.setAutoReconnect(true);
  WiFi.begin();                         // usa le credenziali salvate dal portale
}

// MAI WiFi.disconnect() qui: su ESP8266 cancella le credenziali salvate.
// WiFi.reconnect() invece riprova la connessione senza toccare la flash.
void wifiWatchdog() {
  static uint32_t downSince = 0, lastKick = 0;
  uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED || portalActive || otaRunning) { downSince = 0; return; }
  if (!downSince) { downSince = now; lastKick = now; return; }
  if (now - lastKick >= WIFI_KICK_MS) {
    lastKick = now;
    logEvent("WiFi assente da %lu s: ritento", (unsigned long)((now - downSince) / 1000UL));
    WiFi.reconnect();
  }
  if (now - downSince >= WIFI_REBOOT_MS) { logEvent("WiFi assente da 10 min: riavvio"); ESP.restart(); }
}

void startOta() {
  if (otaStarted || !cfg.otaPass[0] || WiFi.status() != WL_CONNECTED) return;
  ArduinoOTA.setHostname(hostName);
  ArduinoOTA.setPassword(cfg.otaPass);
  ArduinoOTA.onStart([]() {
    logEvent("Aggiornamento OTA da IDE avviato");
    otaRunning = true;
    if (mqtt.connected()) { mqtt.publish(tAvail, "offline", true); mqtt.disconnect(); }
    drawOta(0);
  });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    static uint8_t last = 255;
    uint8_t pct = t ? (uint8_t)((uint32_t)p * 100UL / t) : 0;
    if (pct != last && pct % 5 == 0) { last = pct; drawOta(pct); }
  });
  ArduinoOTA.onEnd([]() { showMsgNow("Aggiornato", "Riavvio..."); });
  ArduinoOTA.onError([](ota_error_t e) {
    otaRunning = false;
    logEvent("Aggiornamento OTA fallito (errore %d)", (int)e);
    showAlert("OTA fallito", "");
  });
  // mDNS lo gestiamo noi (trackNet): qui solo l'annuncio per la porta di rete dell'IDE
  ArduinoOTA.begin(false);
  MDNS.enableArduino(8266, true);
  otaStarted = true;
}

void connectionAlerts() {
  static bool ever = false, wasW = false, wasM = false;
  bool w = WiFi.status() == WL_CONNECTED;
  bool m = mqtt.connected();
  if (!ever) {
    if (w && m) { ever = true; wasW = w; wasM = m; }
    return;   // nessun avviso finché non ci si è connessi almeno una volta
  }
  if (w == wasW && m == wasM) return;
  wasW = w; wasM = m;
  if (w && m) showAlert("Riconnesso", "");
  else        showAlert("Disconnesso", (!w && !m) ? "WiFi e MQTT" : (!w ? "WiFi" : "MQTT"));
}

// Registra nel log i cambi di stato di WiFi e MQTT; alla prima connessione
// avvia mDNS (http://<host>.local) e l'orologio NTP.
void trackNet() {
  static bool wasW = false, wasM = false;
  bool w = WiFi.status() == WL_CONNECTED;
  bool m = mqtt.connected();
  if (w != wasW) {
    wasW = w;
    if (w) {
      logEvent("WiFi connesso a %s, IP %s, segnale %d dBm", WiFi.SSID().c_str(),
           WiFi.localIP().toString().c_str(), WiFi.RSSI());
      if (!mdnsStarted) {
        mdnsStarted = MDNS.begin(hostName);
        if (mdnsStarted) MDNS.addService("http", "tcp", 80);
        configTime(TZ_ITALIA, NTP_SERVER);
      }
    } else {
      logEvent("WiFi perso");
    }
  }
  if (m != wasM) {
    wasM = m;
    if (m) logEvent("MQTT connesso a %s:%s", cfg.server, cfg.port);
    else   logEvent("MQTT disconnesso (stato %d)", mqtt.state());
  }
}

void factoryReset() {
  showMsgNow("Reset fabbrica", "Riavvio...");
  if (mqtt.connected()) { mqtt.publish(tAvail, "offline", true); mqtt.disconnect(); }
  wm.resetSettings();   // cancella le credenziali WiFi (voluto, solo qui)
  if (fsOk) { LittleFS.remove(NET_FILE); LittleFS.remove(STATE_FILE); }
  delay(1000);
  ESP.restart();
}

// ============================================================
//                        SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println();
  strlcpy(resetReason, ESP.getResetReason().c_str(), sizeof(resetReason));
  logEvent("Avvio firmware %s, ultimo riavvio: %s", FW_VERSION, resetReason);

  pinMode(PIN_FLASH,   INPUT_PULLUP);
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT,  INPUT_PULLUP);
  pinMode(PIN_ENC_SW,  INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false)) {
    Serial.println(F("SSD1306 non trovato"));
  }
  showMsgNow("Avvio...", "FW " FW_VERSION);

  fsBegin();
  if (fsOk) { loadNetConfig(); loadState(); }
  else      { showMsgNow("Errore memoria", "flash"); logEvent("ERRORE: memoria flash non utilizzabile"); }
  stSaved = st;
  sanitizeZone(cfg.zona);
  applyOffset();
  applyOledOff();
  applyHyst();
  buildNames();
  buildTopics();

  sensors.begin();
  sensors.setWaitForConversion(false);

  encState = (GPIP(PIN_ENC_CLK) << 1) | GPIP(PIN_ENC_DT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_DT),  encISR, CHANGE);

  net.setTimeout(3000);
  mqtt.setServer(cfg.server, atoi(cfg.port));
  mqtt.setCallback(mqttCallback);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(3);
  mqtt.setBufferSize(512);

  setupPortal();
  configured = wm.getWiFiIsSaved() && cfg.server[0] && cfg.zona[0];
  if (configured) { startWifi(); keepWebPortal(); }
  else            startPortal(cfg.zona[0] ? "WiFi o MQTT da configurare" : "manca la zona");

  lastActivity = millis();
  logEvent("Zona '%s', host %s", cfg.zona, hostName);
}

void loop() {
  static uint32_t tMenu = 0;
  if (millis() - tMenu >= 1000) { tMenu = millis(); updateMenuHtml(); }

  if (portalActive) {
    wm.process();
    if (!wm.getConfigPortalActive()) {
      portalActive = false;
      WiFi.persistent(false);
      logEvent("Rete %s chiusa", apName);
    }
  } else if (configured) {
    keepWebPortal();
    wm.process();          // serve le pagine sull'IP di casa (e aggiorna mDNS)
  }
  // Upload dal portale fallito o interrotto: il portale non riavvia, quindi
  // dopo 2 minuti si torna al funzionamento normale.
  if (portalOta && millis() - otaSince > 120000UL) { portalOta = false; otaRunning = false; }

  if (restartPending && timeReached(restartAt)) {
    showMsgNow("Salvato", "Riavvio...");
    delay(300);
    ESP.restart();
  }

  handleFlashButton();
  handleButton();
  handleEncoder();

  if (configured) {
    wifiWatchdog();
    trackNet();            // prima di startOta(): avvia mDNS
    startOta();
    if (otaStarted) ArduinoOTA.handle();
    ensureMqtt();
    mqtt.loop();
    trackNet();
    connectionAlerts();
    checkCtrlSilence();
  }

  handleSensor();
  saveStateIfNeeded();

  static uint32_t tPub = 0, tInfo = 0;
  if (millis() - tPub >= PUBLISH_PERIOD_MS) { tPub = millis(); publishAll(); }
  if (millis() - tInfo >= INFO_PERIOD_MS)   { tInfo = millis(); publishInfo(); }

  // timeout schermate
  uint32_t now = millis();
  if (screen == SCR_SETPOINT && now - lastActivity >= UI_TIMEOUT_MS)  showScreen(SCR_AMBIENT);
  if (screen == SCR_SEASON   && now - screenSince  >= SEASON_SHOW_MS) showScreen(SCR_AMBIENT);
  if (screen == SCR_ALERT    && now - screenSince  >= ALERT_MS)       showScreen(SCR_AMBIENT);
  if (screen == SCR_INFO     && now - screenSince  >= INFO_SHOW_MS)   showScreen(SCR_AMBIENT);

  if (!otaRunning) {
    updateContrast();
    if (panelOn && now - lastRender >= RENDER_PERIOD_MS) { lastRender = now; render(); }
  }

  delay(2);
}
