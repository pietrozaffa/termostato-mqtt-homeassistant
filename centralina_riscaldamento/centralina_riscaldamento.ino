/*
 * PiZaff Centralina 4 Relè per termostati MQTT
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
  ESP8266 NodeMCU - Centralina 4 relè, v2.2.0

  Novità 2.2.0
  - Antibloccaggio valvole: una zona ferma (valvola chiusa) da N giorni viene
    aperta per 5 minuti, verso mezzogiorno (12-14, se l'ora è nota), una zona
    alla volta. Serve soprattutto d'estate, quando le testine non si muovono
    mai. Giorni dal portale (Impostazioni), 7 di serie, 0 = disattivato.
    Una richiesta vera durante la prova la interrompe e prende il controllo.

  Novità 2.1.0
  - Portale web sempre raggiungibile dall'IP di casa (http://<IP> o
    http://centralina-risc.local): configurazione, aggiornamento .bin, stato
    delle 4 zone e log degli eventi (pagina /stato, /stato.json, /log).
  - Portale di riserva: se il WiFi manca da 5 minuti si apre la rete
    ESP_Config-XXXX per 5 minuti (poi la centralina riprova la rete di casa
    per altri 5 minuti e si riavvia). Serve perché senza pulsanti non c'è
    altro modo di cambiare rete WiFi.
  - Log di ogni accensione/spegnimento relè con il motivo, comandi, WiFi, MQTT.
  - Comando MQTT riscaldamento/centralina/cmd = restart.
  - I pulsanti sono facoltativi: senza, gli ingressi restano a riposo.

  - Legge termostato/<Zona>/(season|heating|availability)
      * season=summer  -> relè sempre OFF (spegnimento immediato)
      * season=winter  -> segue heating (ON/OFF) con tempi minimi ON/OFF
      * availability=offline -> la zona si spegne (dopo il tempo minimo ON)
  - Pubblica lo stato reale dei relè (retained) a ogni cambio e ogni 5 s:
      riscaldamento/<Zona>/state
  - Override manuale da HA: riscaldamento/<Zona>/set = ON/OFF (solo in winter)
  - Disponibilità (LWT): riscaldamento/centralina/availability
  - Diagnostica: riscaldamento/centralina/info (JSON retained)
  - Pulsanti: breve = toggle zona; lungo >=2 s = TUTTO OFF;
              Bagno+CameraGrande 3 s = apre il portale; 15 s = reset di fabbrica
  - Nomi delle 4 zone, MQTT e password OTA si impostano dal portale web.
  - OTA da Arduino IDE (porta di rete) o caricando il .bin dal portale web.
    All'inizio di ogni aggiornamento tutti i relè vengono spenti.

  Relè: D0/D1/D2/D5  | Pulsanti: D6/D7/D3/D4
*/

#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ESP8266WebServer.h>
#include <ArduinoOTA.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <FS.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include "PiZaffLog.h"

#define FW_VERSION "2.2.0"

#if ARDUINOJSON_VERSION_MAJOR >= 7
  #define JSON_DOC(name, size) JsonDocument name
#else
  #define JSON_DOC(name, size) DynamicJsonDocument name(size)
#endif

// ---------------- PINOUT (etichette NodeMCU) ----------------
// Relè (active-LOW) -> IN1..IN4
const uint8_t RELAY_PINS[4]  = { D0, D1, D2, D5 };
// Pulsanti verso GND, pull-up interno. D3 = GPIO0: non tenerlo premuto
// all'accensione (l'ESP entrerebbe in modalità programmazione).
const uint8_t BUTTON_PINS[4] = { D6, D7, D3, D4 };
const char* const DEFAULT_ZONES[4] = { "Bagno", "CameraPiccola", "Sala", "CameraGrande" };

// ---------------- CONTROLLO ----------------
const uint32_t MIN_ON_MS        = 180000;   // 3 min
const uint32_t MIN_OFF_MS       = 120000;   // 2 min
const uint32_t SAFETY_MS        = 900000;   // 15 min senza comandi -> zona OFF
const uint32_t STAGGER_MS       = 800;      // sfasamento accensioni
const uint32_t STATE_PUB_MS     = 5000;
const uint32_t INFO_PERIOD_MS   = 300000;
const uint32_t MQTT_RETRY_MS    = 5000;
const uint32_t WIFI_KICK_MS     = 60000;
const uint32_t WIFI_FALLBACK_MS = 300000;   // WiFi giù da 5 min: apre il portale di riserva
const uint32_t WIFI_REBOOT_MS   = 900000;   // WiFi giù da 15 min: riavvio
const uint32_t RESTART_DELAY_MS = 3000;
const uint32_t DEBOUNCE_MS      = 35;
const uint32_t LONG_MS          = 2000;
const uint32_t COMBO_PORTAL_MS  = 3000;
const uint32_t COMBO_RESET_MS   = 15000;
const uint16_t PORTAL_TIMEOUT_S = 300;
const uint32_t EXERCISE_MS      = 300000;   // antibloccaggio: valvola aperta 5 min
const uint32_t DAY_MS           = 86400000UL;
const uint8_t  EXERCISE_MAX_DAYS = 30;
const int8_t   EXERCISE_HOUR_FROM = 12, EXERCISE_HOUR_TO = 14;   // [12, 14)

const char* AP_PASS = "pizaff123";
const char* TOPIC_BASE  = "riscaldamento";
const char* THERMO_BASE = "termostato";
const char* T_AVAIL = "riscaldamento/centralina/availability";
const char* T_INFO  = "riscaldamento/centralina/info";
const char* T_CMD   = "riscaldamento/centralina/cmd";
const char* TZ_ITALIA  = "CET-1CEST,M3.5.0,M10.5.0/3";
const char* NTP_SERVER = "pool.ntp.org";

// ---------------- CONFIGURAZIONE ----------------
struct NetConfig {
  char server[64];
  char port[6];
  char user[64];
  char pass[64];
  char otaPass[33];
  char zone[4][24];
  char antiblocco[3];   // giorni di fermo prima dell'antibloccaggio, "0" = mai
};
NetConfig cfg = { "", "1883", "", "", "",
                  { "Bagno", "CameraPiccola", "Sala", "CameraGrande" }, "7" };
uint8_t exerciseDays = 7;

bool fsOk = false;
const char* NET_FILE = "/net.json";

WiFiClient   net;
PubSubClient mqtt(net);
WiFiManager  wm;
WiFiManagerParameter *pServer, *pPort, *pUser, *pPass, *pOta, *pZone[4], *pAnti;

bool configured     = false;
bool portalActive   = false;   // rete ESP_Config (AP) aperta
bool fallbackPortal = false;   // ...aperta in automatico perché manca il WiFi
bool mdnsStarted    = false;
char menuHtml[520]  = "";      // riquadro di stato nella home del portale
bool otaStarted     = false;
bool otaRunning     = false;
bool portalOta      = false;
uint32_t otaSince   = 0;
bool restartPending = false;
uint32_t restartAt  = 0;

char hostName[32];
char apName[24];
char resetReason[32];

// ---------------- STATO ZONE ----------------
struct ZoneState {
  bool commanded = false;
  bool relayOn   = false;
  bool allowFromThermo = true;    // true = winter, segue heating
  uint8_t thermo = 0;             // termostato: 0 = sconosciuto, 1 = online, 2 = offline
  const char* offReason = "avvio";
  uint32_t lastChange = 0;
  uint32_t lastCmd    = 0;
  bool btnLast = true;            // pull-up: true = riposo
  uint32_t btnLastChange = 0;
};
ZoneState Z[4];

char topicSeason[4][64], topicHeating[4][64], topicThAvail[4][64],
     topicSet[4][64], topicState[4][64];

uint32_t lastOnAt = 0;            // ultimo relè acceso (sfasamento)
int8_t   exercising = -1;         // zona in antibloccaggio (-1 = nessuna)
uint32_t exerciseStart = 0;
bool suppressRelease[4] = { false, false, false, false };

// ---------------- UTILITÀ ----------------
bool timeReached(uint32_t t) { return (int32_t)(millis() - t) >= 0; }

void sanitizeZone(char* z, uint8_t idx) {
  for (char* p = z; *p; ++p) {
    char c = *p;
    if (!(isalnum((unsigned char)c) || c == '_' || c == '-')) *p = '_';
  }
  if (!z[0]) strlcpy(z, DEFAULT_ZONES[idx], sizeof(cfg.zone[0]));
}

void buildNames() {
  snprintf(apName, sizeof(apName), "ESP_Config-%04X", (unsigned)(ESP.getChipId() & 0xFFFF));
  snprintf(hostName, sizeof(hostName), "centralina-risc");
}

void buildTopics() {
  for (uint8_t i = 0; i < 4; i++) {
    snprintf(topicSeason[i],  64, "%s/%s/season",       THERMO_BASE, cfg.zone[i]);
    snprintf(topicHeating[i], 64, "%s/%s/heating",      THERMO_BASE, cfg.zone[i]);
    snprintf(topicThAvail[i], 64, "%s/%s/availability", THERMO_BASE, cfg.zone[i]);
    snprintf(topicSet[i],     64, "%s/%s/set",          TOPIC_BASE,  cfg.zone[i]);
    snprintf(topicState[i],   64, "%s/%s/state",        TOPIC_BASE,  cfg.zone[i]);
  }
}

void applyAntiblocco() {
  long v = atol(cfg.antiblocco);
  if (v < 0) v = 0;
  if (v > EXERCISE_MAX_DAYS) v = EXERCISE_MAX_DAYS;
  exerciseDays = (uint8_t)v;
  snprintf(cfg.antiblocco, sizeof(cfg.antiblocco), "%u", (unsigned)exerciseDays);
}

// Ora locale 0-23, -1 se l'orologio non è ancora sincronizzato.
#ifndef PZ_LOCAL_HOUR
int localHour() {
  time_t t = pzNow();
  if (!t) return -1;
  struct tm tmv;
  localtime_r(&t, &tmv);
  return tmv.tm_hour;
}
#define PZ_LOCAL_HOUR() localHour()
#endif

// ---------------- FILESYSTEM ----------------
bool writeJsonAtomic(const char* path, JsonDocument& doc) {
  if (!fsOk) return false;
  char tmp[24];
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  File f = LittleFS.open(tmp, "w");
  if (!f) return false;
  size_t n = serializeJson(doc, f);
  f.close();
  if (n == 0) { LittleFS.remove(tmp); return false; }
  if (LittleFS.rename(tmp, path)) return true;
  LittleFS.remove(path);
  return LittleFS.rename(tmp, path);
}

bool saveNetConfig() {
  JSON_DOC(doc, 768);
  doc["server"]   = cfg.server;
  doc["port"]     = cfg.port;
  doc["user"]     = cfg.user;
  doc["pass"]     = cfg.pass;
  doc["ota_pass"] = cfg.otaPass;
  doc["antiblocco"] = cfg.antiblocco;
  for (uint8_t i = 0; i < 4; i++) {
    char key[4] = { 'z', (char)('1' + i), '\0', '\0' };
    doc[key] = cfg.zone[i];
  }
  return writeJsonAtomic(NET_FILE, doc);
}

void loadNetConfig() {
  if (!fsOk) return;
  File f = LittleFS.open(NET_FILE, "r");
  if (!f) return;
  JSON_DOC(doc, 768);
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) return;
  strlcpy(cfg.server,  doc["server"]   | "",     sizeof(cfg.server));
  strlcpy(cfg.port,    doc["port"]     | "1883", sizeof(cfg.port));
  strlcpy(cfg.user,    doc["user"]     | "",     sizeof(cfg.user));
  strlcpy(cfg.pass,    doc["pass"]     | "",     sizeof(cfg.pass));
  strlcpy(cfg.otaPass, doc["ota_pass"] | "",     sizeof(cfg.otaPass));
  strlcpy(cfg.antiblocco, doc["antiblocco"] | "7", sizeof(cfg.antiblocco));
  for (uint8_t i = 0; i < 4; i++) {
    char key[4] = { 'z', (char)('1' + i), '\0', '\0' };
    strlcpy(cfg.zone[i], doc[key] | DEFAULT_ZONES[i], sizeof(cfg.zone[i]));
  }
}

// Primo avvio dopo il firmware v1 (SPIFFS): recupera le credenziali MQTT,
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
  saveNetConfig();
}

// ---------------- RELÈ ----------------
inline void relayWrite(uint8_t pin, bool on) { digitalWrite(pin, on ? LOW : HIGH); }

void publishState(uint8_t i) {
  if (mqtt.connected()) mqtt.publish(topicState[i], Z[i].relayOn ? "ON" : "OFF", true);
}

void publishAllStates() {
  for (uint8_t i = 0; i < 4; i++) publishState(i);
}

void setRelay(uint8_t i, bool on, const char* why) {
  logEvent("%s: rele %s (%s)", cfg.zone[i], on ? "ON" : "OFF", why);
  relayWrite(RELAY_PINS[i], on);
  Z[i].relayOn = on;
  Z[i].lastChange = millis();
  if (on) lastOnAt = millis();
  publishState(i);
}

void allOff(const char* why) {
  for (uint8_t i = 0; i < 4; i++) {
    Z[i].commanded = false;
    Z[i].offReason = why;
    Z[i].lastCmd = millis();
    if (Z[i].relayOn) setRelay(i, false, why);
    else relayWrite(RELAY_PINS[i], false);
  }
}

bool canTurnOn (uint8_t i) { return !Z[i].relayOn && millis() - Z[i].lastChange > MIN_OFF_MS; }
bool canTurnOff(uint8_t i) { return  Z[i].relayOn && millis() - Z[i].lastChange > MIN_ON_MS;  }

// Nessun delay(): applyLogic() viene chiamata anche dal callback MQTT.
void applyLogic() {
  if (otaRunning) return;
  for (uint8_t i = 0; i < 4; i++) {
    if (Z[i].commanded && millis() - Z[i].lastCmd > SAFETY_MS) {
      Z[i].commanded = false;
      Z[i].offReason = "nessun comando da 15 min";
      logEvent("%s: nessun comando da 15 min, spengo", cfg.zone[i]);
    }
  }
  for (uint8_t i = 0; i < 4; i++) {
    if (Z[i].commanded && canTurnOn(i) && millis() - lastOnAt >= STAGGER_MS) {
      setRelay(i, true, "richiesta");
    }
    if (!Z[i].commanded && canTurnOff(i) && i != exercising) {
      setRelay(i, false, Z[i].offReason);
    }
  }
}

// Antibloccaggio: apre per 5 min una valvola rimasta chiusa da exerciseDays
// giorni (contati dall'ultimo movimento o dall'avvio). Una zona alla volta,
// tra le 12 e le 14 se l'ora è nota (altrimenti appena scade il tempo).
void handleExercise() {
  if (otaRunning) return;
  if (exercising >= 0) {
    uint8_t i = (uint8_t)exercising;
    if (!Z[i].relayOn) {                       // spenta da altro (estate, tutto OFF...)
      exercising = -1;
    } else if (Z[i].commanded) {               // richiesta vera: comanda lei
      logEvent("%s: antibloccaggio interrotto da una richiesta", cfg.zone[i]);
      exercising = -1;
    } else if (millis() - exerciseStart >= EXERCISE_MS) {
      exercising = -1;
      setRelay(i, false, "fine antibloccaggio");
    }
    return;
  }
  if (!exerciseDays) return;
  int h = PZ_LOCAL_HOUR();
  if (h >= 0 && (h < EXERCISE_HOUR_FROM || h >= EXERCISE_HOUR_TO)) return;
  if (millis() - lastOnAt < STAGGER_MS) return;
  uint32_t idle = (uint32_t)exerciseDays * DAY_MS;
  for (uint8_t i = 0; i < 4; i++) {
    if (Z[i].commanded || Z[i].relayOn || millis() - Z[i].lastChange < idle) continue;
    exercising = (int8_t)i;
    exerciseStart = millis();
    setRelay(i, true, "antibloccaggio");
    return;
  }
}

// ---------------- PULSANTI ----------------
void startPortal(bool fallback, const char* why);
void factoryReset();

void handleButtons() {
  static uint32_t pressedAt[4] = { 0, 0, 0, 0 };
  uint32_t now = millis();

  for (uint8_t i = 0; i < 4; i++) {
    bool raw = digitalRead(BUTTON_PINS[i]);   // true = riposo, false = premuto
    if (raw != Z[i].btnLast && now - Z[i].btnLastChange > DEBOUNCE_MS) {
      Z[i].btnLast = raw;
      Z[i].btnLastChange = now;

      if (!raw) {
        pressedAt[i] = now;
      } else if (suppressRelease[i]) {
        suppressRelease[i] = false;         // rilascio della combo: ignorato
      } else if (now - pressedAt[i] >= LONG_MS) {
        logEvent("Pulsante %s lungo: tutto spento", cfg.zone[i]);
        allOff("pulsante: tutto spento");   // lunga: TUTTO OFF immediato
      } else {
        Z[i].commanded = !Z[i].relayOn;     // breve: toggle manuale
        Z[i].offReason = "pulsante";
        Z[i].lastCmd   = now;
        logEvent("Pulsante %s: %s", cfg.zone[i], Z[i].commanded ? "accendi" : "spegni");
      }
    }
  }

  // combo Bagno + CameraGrande: 3 s = portale (relè continuano a funzionare),
  // 15 s = reset di fabbrica
  static bool comboDown = false, comboPortal = false;
  static uint32_t comboT0 = 0;
  bool both = digitalRead(BUTTON_PINS[0]) == LOW && digitalRead(BUTTON_PINS[3]) == LOW;
  if (both) {
    if (!comboDown) { comboDown = true; comboPortal = false; comboT0 = now; }
    if (!comboPortal && now - comboT0 >= COMBO_PORTAL_MS) {
      comboPortal = true;
      suppressRelease[0] = true;
      suppressRelease[3] = true;
      startPortal(false, "pulsanti");
    }
    if (now - comboT0 >= COMBO_RESET_MS) { logEvent("Reset di fabbrica (pulsanti)"); factoryReset(); }
  } else {
    comboDown = false;
  }
}

// ---------------- MQTT ----------------
void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char msg[16];
  if (len >= sizeof(msg)) len = sizeof(msg) - 1;
  memcpy(msg, payload, len);
  msg[len] = '\0';
  char* m = msg;
  while (*m == ' ') m++;
  for (char* p = m + strlen(m); p > m && (p[-1] == ' ' || p[-1] == '\r' || p[-1] == '\n'); ) *--p = '\0';
  for (char* p = m; *p; ++p) *p = (char)toupper((unsigned char)*p);
  bool on = strcmp(m, "ON") == 0 || strcmp(m, "1") == 0 || strcmp(m, "TRUE") == 0;

  if (strcmp(topic, T_CMD) == 0) {
    if (strcmp(m, "RESTART") == 0) {
      logEvent("Riavvio richiesto via MQTT");
      restartPending = true;
      restartAt = millis() + RESTART_DELAY_MS;
    } else {
      logEvent("Comando ignorato cmd: '%s'", m);
    }
    return;
  }

  for (uint8_t i = 0; i < 4; i++) {
    if (strcmp(topic, topicSeason[i]) == 0) {
      if (strcmp(m, "WINTER") == 0) {
        if (!Z[i].allowFromThermo) logEvent("%s: stagione inverno", cfg.zone[i]);
        Z[i].allowFromThermo = true;
      } else if (strcmp(m, "SUMMER") == 0) {
        if (Z[i].allowFromThermo) logEvent("%s: stagione estate", cfg.zone[i]);
        Z[i].allowFromThermo = false;
        Z[i].commanded = false;
        Z[i].offReason = "estate";
        if (Z[i].relayOn && i != exercising) setRelay(i, false, "estate");   // estate: spegni subito
      }
      return;
    }
    bool fromHA = strcmp(topic, topicSet[i]) == 0;
    if (strcmp(topic, topicHeating[i]) == 0 || fromHA) {
      if (Z[i].allowFromThermo) {
        if (on != Z[i].commanded || fromHA)
          logEvent("%s: %s chiede %s", cfg.zone[i], fromHA ? "Home Assistant" : "termostato", on ? "ON" : "OFF");
        Z[i].commanded = on;
        if (!on) Z[i].offReason = fromHA ? "comando Home Assistant" : "fine richiesta";
        Z[i].lastCmd   = millis();
        applyLogic();
      } else {
        publishState(i);
      }
      return;
    }
    if (strcmp(topic, topicThAvail[i]) == 0) {
      uint8_t th = strcmp(m, "OFFLINE") == 0 ? 2 : (strcmp(m, "ONLINE") == 0 ? 1 : Z[i].thermo);
      if (th != Z[i].thermo) logEvent("%s: termostato %s", cfg.zone[i], th == 2 ? "offline" : "online");
      Z[i].thermo = th;
      // termostato offline (LWT): non fidarsi dell'ultimo "heating"
      if (th == 2) {
        Z[i].commanded = false;
        Z[i].offReason = "termostato offline";
        Z[i].lastCmd   = millis();
        applyLogic();
      }
      return;
    }
  }
}

void publishInfo() {
  if (!mqtt.connected()) return;
  char b[320];
  snprintf(b, sizeof(b),
    "{\"fw\":\"%s\",\"host\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"reset\":\"%s\","
    "\"heap\":%u,\"uptime_s\":%lu,\"zones\":[\"%s\",\"%s\",\"%s\",\"%s\"]}",
    FW_VERSION, hostName, WiFi.localIP().toString().c_str(), WiFi.RSSI(),
    resetReason, ESP.getFreeHeap(), (unsigned long)(millis() / 1000UL),
    cfg.zone[0], cfg.zone[1], cfg.zone[2], cfg.zone[3]);
  mqtt.publish(T_INFO, b, true);
}

void ensureMqtt() {
  static bool tried = false;
  static uint32_t lastAttempt = 0;
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED || otaRunning) return;
  if (tried && millis() - lastAttempt < MQTT_RETRY_MS) return;
  tried = true;
  lastAttempt = millis();

  char cid[32];
  snprintf(cid, sizeof(cid), "ESP8266_VALVOLE_%06x", ESP.getChipId());
  bool auth = cfg.user[0] != '\0';
  static uint16_t fails = 0;
  bool ok = mqtt.connect(cid, auth ? cfg.user : nullptr, auth ? cfg.pass : nullptr,
                         T_AVAIL, 1, true, "offline");
  if (!ok) {
    if (fails++ % 12 == 0)
      logEvent("MQTT: connessione a %s:%s fallita (stato %d, tentativo %u)",
           cfg.server, cfg.port, mqtt.state(), (unsigned)fails);
    return;
  }
  fails = 0;

  mqtt.subscribe(T_CMD, 1);
  for (uint8_t i = 0; i < 4; i++) {
    mqtt.subscribe(topicSeason[i], 1);
    mqtt.subscribe(topicHeating[i], 1);
    mqtt.subscribe(topicThAvail[i], 1);
    mqtt.subscribe(topicSet[i], 1);
  }
  mqtt.publish(T_AVAIL, "online", true);
  publishInfo();
  publishAllStates();
}

// ---------------- WIFI / PORTALE / OTA ----------------
void onPortalSave() {
  strlcpy(cfg.server,  pServer->getValue(), sizeof(cfg.server));
  strlcpy(cfg.port,    pPort->getValue(),   sizeof(cfg.port));
  strlcpy(cfg.user,    pUser->getValue(),   sizeof(cfg.user));
  strlcpy(cfg.pass,    pPass->getValue(),   sizeof(cfg.pass));
  strlcpy(cfg.otaPass, pOta->getValue(),    sizeof(cfg.otaPass));
  if (!cfg.port[0]) strlcpy(cfg.port, "1883", sizeof(cfg.port));
  for (uint8_t i = 0; i < 4; i++) {
    strlcpy(cfg.zone[i], pZone[i]->getValue(), sizeof(cfg.zone[i]));
    sanitizeZone(cfg.zone[i], i);
  }
  strlcpy(cfg.antiblocco, pAnti->getValue(), sizeof(cfg.antiblocco));
  applyAntiblocco();
  bool ok = saveNetConfig();
  logEvent("%s dal portale: riavvio", ok ? "Configurazione salvata" : "ERRORE salvataggio configurazione");
  restartPending = true;
  restartAt = millis() + RESTART_DELAY_MS;
}

void onWifiSaved() {
  logEvent("Nuova rete WiFi salvata: riavvio");
  restartPending = true;
  restartAt = millis() + RESTART_DELAY_MS;
}

void onPortalOta() {
  logEvent("Aggiornamento firmware dal portale avviato");
  allOff("aggiornamento firmware");
  otaRunning = true;
  portalOta  = true;
  otaSince   = millis();
}

// ---------------- PAGINA DI STATO, JSON E LOG ----------------
// Stanno sul server web del portale WiFiManager, sempre attivo sull'IP di
// casa (startWebPortal) e anche sulla rete ESP_Config quando è aperta.
static const char STATUS_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="it"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Centralina</title><style>
body{background:#060606;color:#eee;font-family:verdana,sans-serif;margin:0;padding:12px}
.w{max-width:560px;margin:auto}h1{font-size:1.4em;margin:.3em 0}.sub{color:#9aa}
.card{background:#1a1a1a;border-radius:8px;padding:10px 12px;margin:10px 0}
table{width:100%;border-collapse:collapse}td,th{padding:4px 2px;vertical-align:top;text-align:left}
#tb td:first-child{color:#9aa;width:45%}th{color:#9aa;font-weight:normal;font-size:.85em}
.ok{color:#5c5}.ko{color:#e55}.on{color:#fa3;font-weight:bold}
pre{white-space:pre-wrap;font-size:.8em;margin:0;max-height:60vh;overflow:auto}
a.b{display:block;text-align:center;background:#1fa3ec;color:#fff;border-radius:6px;padding:9px;text-decoration:none;margin-top:8px}
</style></head><body><div class="w">
<h1>Centralina riscaldamento</h1><div class="sub" id="u">caricamento...</div>
<div class="card"><table id="zn"></table></div>
<div class="card"><table id="tb"></table></div>
<div class="card"><b>Log eventi</b> <span class="sub">(dal pi&ugrave; vecchio al pi&ugrave; recente)</span><pre id="lg"></pre></div>
<a class="b" href="/">Configurazione e aggiornamento</a>
</div><script>
function e(i){return document.getElementById(i)}
function td(r,v,c,h){var x=document.createElement(h?'th':'td');x.textContent=v;if(c)x.className=c;r.appendChild(x)}
function row(k,v,c){var r=document.createElement('tr');td(r,k);td(r,v,c);return r}
function up(s){var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return(d?d+'g ':'')+h+'h '+m+'m'}
function ag(s){return s<90?s+' s fa':Math.round(s/60)+' min fa'}
function st(){fetch('/stato.json',{cache:'no-store'}).then(function(r){return r.json()}).then(function(s){
var z=e('zn');z.textContent='';var h=document.createElement('tr');['Zona','Relè','Richiesta','Termostato'].forEach(function(t){td(h,t,'',1)});z.appendChild(h);
s.zone.forEach(function(q){var r=document.createElement('tr');td(r,q.nome);var n=document.createElement('div');n.className='sub';n.style.fontSize='.75em';n.textContent='comando '+ag(q.ultimo_cmd_s);r.lastChild.appendChild(n);
td(r,q.rele?'ON':'OFF',q.rele?'on':'');
td(r,q.antibloccaggio?'antibloccaggio':q.stagione=='summer'?'estate':(q.richiesto?'ON':'OFF')+(q.attesa_s?' (tra '+q.attesa_s+' s)':''));
td(r,q.termostato=='online'?'online':(q.termostato=='offline'?'OFFLINE':'?'),q.termostato=='online'?'ok':(q.termostato=='offline'?'ko':''));
z.appendChild(r)});
var t=e('tb');t.textContent='';
t.appendChild(row('WiFi',s.wifi?(s.ssid+' · '+s.rssi+' dBm'):'non connesso',s.wifi?'ok':'ko'));
t.appendChild(row('MQTT',(s.mqtt?'connesso':'non connesso')+' · '+s.mqtt_server,s.mqtt?'ok':'ko'));
t.appendChild(row('IP / nome',s.ip+' · '+s.host+'.local'));
t.appendChild(row('Acceso da',up(s.uptime_s)));
t.appendChild(row('Ultimo riavvio',s.reset));
t.appendChild(row('Firmware',s.fw+(s.ota?' · OTA attivo':' · OTA da IDE disattivato')));
t.appendChild(row('Memoria libera',s.heap+' byte'));
t.appendChild(row('Antibloccaggio valvole',s.antiblocco_giorni?'dopo '+s.antiblocco_giorni+' giorni ferme, 5 min':'disattivato'));
if(s.portale!='no')t.appendChild(row('Rete ESP_Config',s.portale=='riserva'?'aperta (manca il WiFi)':'aperta','on'));
e('u').textContent='Aggiornato '+(s.ora||new Date().toLocaleTimeString());
}).catch(function(){e('u').textContent='Centralina non raggiungibile'})}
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

// secondi che mancano perché il tempo minimo ON/OFF permetta il cambio richiesto
uint32_t waitSeconds(uint8_t i) {
  uint32_t el = millis() - Z[i].lastChange;
  if (Z[i].commanded && !Z[i].relayOn && el <= MIN_OFF_MS) return (MIN_OFF_MS - el) / 1000UL + 1;
  if (!Z[i].commanded && Z[i].relayOn && el <= MIN_ON_MS)  return (MIN_ON_MS - el) / 1000UL + 1;
  return 0;
}

void buildStatusJson(char* buf, size_t n) {
  JsonW j(buf, n);
  char ora[24];
  currentTimeStr(ora, sizeof(ora));
  bool w = WiFi.status() == WL_CONNECTED;
  j.obj();
  j.key("fw").str(FW_VERSION);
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
  j.key("portale").str(!portalActive ? "no" : (fallbackPortal ? "riserva" : "aperto"));
  j.key("ota").boolean(otaStarted);
  j.key("log_totale").integer((long)pzLogTotal);
  j.key("antiblocco_giorni").integer((long)exerciseDays);
  j.key("zone").arr();
  for (uint8_t i = 0; i < 4; i++) {
    j.obj();
    j.key("nome").str(cfg.zone[i]);
    j.key("rele").boolean(Z[i].relayOn);
    j.key("richiesto").boolean(Z[i].commanded);
    j.key("stagione").str(Z[i].allowFromThermo ? "winter" : "summer");
    j.key("termostato").str(Z[i].thermo == 1 ? "online" : (Z[i].thermo == 2 ? "offline" : "?"));
    j.key("ultimo_cmd_s").integer((long)((millis() - Z[i].lastCmd) / 1000UL));
    j.key("attesa_s").integer((long)waitSeconds(i));
    j.key("antibloccaggio").boolean(i == exercising);
    j.endObj();
  }
  j.endArr();
  j.endObj();
}

void sendStatusJson() {
  char buf[1400];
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

// Riquadro in cima alla home del portale: solo nomi zona già ripuliti e stati.
void updateMenuHtml() {
  int n = snprintf(menuHtml, sizeof(menuHtml), "<div class='msg'><strong>Zone</strong><br/>");
  for (uint8_t i = 0; i < 4 && n > 0 && (size_t)n < sizeof(menuHtml); i++) {
    n += snprintf(menuHtml + n, sizeof(menuHtml) - n, "%s: <strong>%s</strong>%s<br/>", cfg.zone[i],
                  Z[i].relayOn ? "ON" : "OFF", Z[i].allowFromThermo ? "" : " (estate)");
  }
  if (n > 0 && (size_t)n < sizeof(menuHtml))
    snprintf(menuHtml + n, sizeof(menuHtml) - n,
      "<small>MQTT %s</small></div><form action='/stato' method='get'><button>Stato e log</button></form><br/>\n",
      mqtt.connected() ? "connesso" : "non connesso");
}

void setupPortal() {
  static WiFiManagerParameter hMqtt("<h3>MQTT</h3>");
  static WiFiManagerParameter hZone("<h3>Nomi zone (uguali ai termostati)</h3>");
  static WiFiManagerParameter hOta("<h3>Aggiornamento OTA</h3>");
  static WiFiManagerParameter hAnti("<h3>Antibloccaggio valvole</h3>");
  static char zid[4][4];
  static char zlabel[4][32];
  pServer = new WiFiManagerParameter("server", "Server (IP o nome)", cfg.server, sizeof(cfg.server) - 1);
  pPort   = new WiFiManagerParameter("port",   "Porta",             cfg.port,   sizeof(cfg.port) - 1);
  pUser   = new WiFiManagerParameter("user",   "Utente",            cfg.user,   sizeof(cfg.user) - 1);
  pPass   = new WiFiManagerParameter("pass",   "Password",          cfg.pass,   sizeof(cfg.pass) - 1, "type='password'");
  pAnti   = new WiFiManagerParameter("antiblocco", "Apri 5 min le valvole ferme da giorni (0 = mai)", cfg.antiblocco, sizeof(cfg.antiblocco) - 1, "type='number' min='0' max='30'");
  pOta    = new WiFiManagerParameter("ota",    "Password OTA (vuota = OTA da IDE disattivato)", cfg.otaPass, sizeof(cfg.otaPass) - 1, "type='password'");
  for (uint8_t i = 0; i < 4; i++) {
    snprintf(zid[i], sizeof(zid[i]), "z%u", (unsigned)(i + 1));
    snprintf(zlabel[i], sizeof(zlabel[i]), "Zona %u (rel&egrave; %u)", (unsigned)(i + 1), (unsigned)(i + 1));
    pZone[i] = new WiFiManagerParameter(zid[i], zlabel[i], cfg.zone[i], sizeof(cfg.zone[i]) - 1);
  }

  wm.addParameter(&hMqtt);
  wm.addParameter(pServer);
  wm.addParameter(pPort);
  wm.addParameter(pUser);
  wm.addParameter(pPass);
  wm.addParameter(&hZone);
  for (uint8_t i = 0; i < 4; i++) wm.addParameter(pZone[i]);
  wm.addParameter(&hAnti);
  wm.addParameter(pAnti);
  wm.addParameter(&hOta);
  wm.addParameter(pOta);

  static const char* menu[] = { "custom", "wifi", "param", "update", "restart", "exit" };
  wm.setMenu(menu, sizeof(menu) / sizeof(menu[0]));
  updateMenuHtml();
  wm.setCustomMenuHTML(menuHtml);
  wm.setWebServerCallback(addWebRoutes);
  wm.setAPClientCheck(true);         // ESP_Config non scade mentre qualcuno è collegato
  wm.setTitle("PiZaff Centralina");
  wm.setClass("invert");
  wm.setDebugOutput(false);
  wm.setConfigPortalBlocking(false);
  wm.setBreakAfterConfig(false);
  wm.setConnectTimeout(20);
  wm.setSaveParamsCallback(onPortalSave);
  wm.setSaveConfigCallback(onWifiSaved);
  wm.setPreOtaUpdateCallback(onPortalOta);
}

// Apre la rete ESP_Config. Il portale sull'IP di casa, se attivo, viene
// fermato: i due usano lo stesso server web.
// Nota: se il WiFi di casa non è connesso, WiFiManager sospende i tentativi
// di connessione finché la rete ESP_Config è aperta (per stabilità dell'AP):
// per questo il portale di riserva ha una scadenza.
void startPortal(bool fallback, const char* why) {
  if (portalActive) return;
  if (wm.getWebPortalActive()) wm.stopWebPortal();
  WiFi.persistent(true);
  wm.setConfigPortalTimeout(configured ? PORTAL_TIMEOUT_S : 0);
  wm.startConfigPortal(apName, AP_PASS);
  portalActive = true;
  fallbackPortal = fallback;
  logEvent("Rete %s aperta (%s)", apName, why);
}

void keepWebPortal() {
  if (!configured || portalActive || wm.getWebPortalActive()) return;
  wm.startWebPortal();
}

void startWifi() {
  WiFi.persistent(false);              // da qui in poi nessuna scrittura WiFi in flash
  WiFi.mode(WIFI_STA);
  WiFi.hostname(hostName);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.begin();
}

// MAI WiFi.disconnect() qui: su ESP8266 cancella le credenziali salvate.
// WiFi assente: ritenta ogni minuto; dopo 5 min apre il portale di riserva
// (5 min, o finché qualcuno è collegato); chiuso quello riprova la rete di
// casa per altri 5 min e poi riavvia (circa 15 min in tutto).
uint32_t wifiDownSince = 0;
bool     fallbackDone  = false;

void wifiWatchdog() {
  static uint32_t lastKick = 0;
  uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) { wifiDownSince = 0; fallbackDone = false; return; }
  if (otaRunning || (portalActive && !fallbackPortal)) { wifiDownSince = 0; return; }
  if (!wifiDownSince) { wifiDownSince = now ? now : 1; lastKick = now; return; }
  if (portalActive) return;   // portale di riserva aperto: si aspetta che si chiuda
  if (now - lastKick >= WIFI_KICK_MS) {
    lastKick = now;
    logEvent("WiFi assente da %lu s: ritento", (unsigned long)((now - wifiDownSince) / 1000UL));
    WiFi.reconnect();
  }
  if (!fallbackDone && now - wifiDownSince >= WIFI_FALLBACK_MS) {
    fallbackDone = true;
    startPortal(true, "WiFi assente da 5 min");
    return;
  }
  if (now - wifiDownSince >= WIFI_REBOOT_MS) {
    logEvent("WiFi assente da 15 min: riavvio");
    allOff("riavvio");
    ESP.restart();
  }
}

// Chiuso il portale di riserva: altri 5 minuti di tentativi, poi riavvio.
void afterFallbackPortal() {
  if (WiFi.status() != WL_CONNECTED) wifiDownSince = millis() - (WIFI_REBOOT_MS - WIFI_FALLBACK_MS);
}

void startOta() {
  if (otaStarted || !cfg.otaPass[0] || WiFi.status() != WL_CONNECTED) return;
  ArduinoOTA.setHostname(hostName);
  ArduinoOTA.setPassword(cfg.otaPass);
  ArduinoOTA.onStart([]() {
    logEvent("Aggiornamento OTA da IDE avviato");
    allOff("aggiornamento firmware"); // sicurezza: niente relè accesi durante l'update
    otaRunning = true;
    if (mqtt.connected()) { mqtt.publish(T_AVAIL, "offline", true); mqtt.disconnect(); }
  });
  ArduinoOTA.onError([](ota_error_t e) { otaRunning = false; logEvent("Aggiornamento OTA fallito (errore %d)", (int)e); });
  ArduinoOTA.begin(false);           // mDNS lo gestiamo noi (trackNet)
  MDNS.enableArduino(8266, true);
  otaStarted = true;
}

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
  allOff("reset di fabbrica");
  if (mqtt.connected()) { mqtt.publish(T_AVAIL, "offline", true); mqtt.disconnect(); }
  wm.resetSettings();
  if (fsOk) LittleFS.remove(NET_FILE);
  Serial.println(F("Reset di fabbrica - riavvio"));
  delay(500);
  ESP.restart();
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  // Relè fail-safe: livello impostato PRIMA di pinMode(OUTPUT).
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(RELAY_PINS[i], HIGH);
    pinMode(RELAY_PINS[i], OUTPUT);
  }

  Serial.begin(115200);
  Serial.println();
  strlcpy(resetReason, ESP.getResetReason().c_str(), sizeof(resetReason));
  logEvent("Avvio firmware %s, ultimo riavvio: %s", FW_VERSION, resetReason);

  uint32_t now = millis();
  for (uint8_t i = 0; i < 4; i++) {
    Z[i].lastChange = now;
    Z[i].lastCmd    = now;
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    Z[i].btnLast = digitalRead(BUTTON_PINS[i]);
    Z[i].btnLastChange = now;
  }

  fsBegin();
  loadNetConfig();
  for (uint8_t i = 0; i < 4; i++) sanitizeZone(cfg.zone[i], i);
  applyAntiblocco();
  buildNames();
  buildTopics();

  net.setTimeout(3000);
  mqtt.setServer(cfg.server, atoi(cfg.port));
  mqtt.setCallback(mqttCallback);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(3);
  mqtt.setBufferSize(512);

  setupPortal();
  configured = wm.getWiFiIsSaved() && cfg.server[0];
  if (configured) { startWifi(); keepWebPortal(); }
  else            startPortal(false, "da configurare");   // primo avvio; i pulsanti funzionano comunque

  logEvent("Zone: %s, %s, %s, %s", cfg.zone[0], cfg.zone[1], cfg.zone[2], cfg.zone[3]);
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
      if (fallbackPortal) { fallbackPortal = false; afterFallbackPortal(); }
    }
  } else if (configured) {
    keepWebPortal();
    wm.process();          // serve le pagine sull'IP di casa (e aggiorna mDNS)
  }
  if (portalOta && millis() - otaSince > 120000UL) { portalOta = false; otaRunning = false; }
  if (restartPending && timeReached(restartAt)) {
    allOff("riavvio");
    delay(200);
    ESP.restart();
  }

  handleButtons();
  applyLogic();
  handleExercise();

  if (configured) {
    wifiWatchdog();
    trackNet();            // prima di startOta(): avvia mDNS
    startOta();
    if (otaStarted) ArduinoOTA.handle();
    ensureMqtt();
    mqtt.loop();
    trackNet();
  }

  static uint32_t tState = 0, tInfo = 0;
  if (millis() - tState >= STATE_PUB_MS)   { tState = millis(); publishAllStates(); }
  if (millis() - tInfo  >= INFO_PERIOD_MS) { tInfo  = millis(); publishInfo(); }

  delay(5);
}
