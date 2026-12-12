// Test della logica del termostato da stanza, compilando il firmware vero
// (.ino) contro i mock dell'hardware.
#include "Arduino.h"
#include "harness.h"
#include "../../sketch_termiostati_mqtt_per_homeassistant_V1/sketch_termiostati_mqtt_per_homeassistant_V1.ino"

static std::string netJson(const char* zona = "Sala", const char* offset = "0") {
  return std::string("{\"server\":\"broker\",\"port\":\"1883\",\"user\":\"u\",\"pass\":\"p\",\"zona\":\"") +
         zona + "\",\"offset\":\"" + offset + "\",\"ota_pass\":\"ota\"}";
}

static void boot(const char* zona = "Sala", const char* offset = "0") {
  g_millis = 1000;
  LittleFS.files["/net.json"] = netJson(zona, offset);
  setup();
  loop();
}

// Fa fare al termostato esattamente UNA lettura del sensore con valore t:
// aspetta la prossima richiesta di conversione, poi la fine della conversione.
static void setTemp(float t) {
  int r = sensors.requests;
  while (sensors.requests == r) loop();
  g_sensorRaw = t;
  RUN_FOR(CONV_MS + 10);
}

static std::string topic(const char* s) { return std::string("termostato/Sala/") + s; }
static std::string last(const char* s)  { return mqtt.last(topic(s)); }

// ---------------------------------------------------------------------------

TEST(avvio_pubblica_stato_e_lwt) {
  boot();
  CHECK(mqtt.connected());
  CHECK_EQ_STR(mqtt.willTopic, "termostato/Sala/availability");
  CHECK_EQ_STR(mqtt.willMsg, "offline");
  CHECK(mqtt.willRetain);
  CHECK_EQ_STR(mqtt.retained[topic("availability")], "online");
  CHECK_EQ_STR(mqtt.retained[topic("setpoint")], "21.0");
  CHECK_EQ_STR(mqtt.retained[topic("mode")], "heat");
  CHECK_EQ_STR(mqtt.retained[topic("season")], "winter");
  CHECK(mqtt.subs.size() == 3);
  CHECK_EQ_STR(hostName, "termostato-sala");
}

TEST(isteresi_inverno) {
  boot();
  setTemp(20.8f);                       // dentro la banda: resta OFF
  CHECK_EQ_STR(last("heating"), "OFF");
  setTemp(20.6f);                       // < 21 - 0.3
  CHECK_EQ_STR(last("heating"), "ON");
  CHECK_EQ_STR(last("action"), "heating");
  setTemp(21.2f);                       // dentro la banda: resta ON
  CHECK_EQ_STR(last("heating"), "ON");
  setTemp(21.4f);                       // > 21 + 0.3
  CHECK_EQ_STR(last("heating"), "OFF");
  CHECK_EQ_STR(last("action"), "idle");
  setTemp(20.8f);
  CHECK_EQ_STR(last("heating"), "OFF");
}

TEST(correzione_sensore_applicata) {
  boot("Sala", "-2.5");
  setTemp(23.0f);                       // 23.0 - 2.5 = 20.5 < 20.7
  RUN_FOR(PUBLISH_PERIOD_MS);           // la temperatura esce ogni 10 s
  CHECK_EQ_STR(last("temperature"), "20.50");
  CHECK_EQ_STR(last("heating"), "ON");
}

TEST(estate_raffresca_ma_non_chiede_riscaldamento) {
  boot();
  mqtt.inject(topic("mode_cmd").c_str(), "cool");
  setTemp(25.0f);
  CHECK_EQ_STR(last("action"), "cooling");
  CHECK_EQ_STR(last("season"), "summer");
  // heating è il comando per la centralina del RISCALDAMENTO: in estate deve
  // restare OFF anche quando c'è richiesta di raffrescamento.
  CHECK_EQ_STR(last("heating"), "OFF");
}

TEST(guasto_sensore_dopo_3_letture_errate) {
  boot();
  setTemp(20.0f);
  CHECK_EQ_STR(last("heating"), "ON");
  setTemp(DEVICE_DISCONNECTED_C);
  setTemp(DEVICE_DISCONNECTED_C);
  CHECK(!sensorError);                  // 2 letture errate: ancora tollerate
  CHECK_EQ_STR(last("heating"), "ON");
  setTemp(DEVICE_DISCONNECTED_C);
  CHECK(sensorError);
  CHECK_EQ_STR(last("sensor"), "error");
  CHECK_EQ_STR(last("heating"), "OFF");
  RUN_FOR(RENDER_PERIOD_MS * 2);
  CHECK(display.frame.find("Sensore") != std::string::npos);
  setTemp(20.0f);                       // il sensore torna
  CHECK(!sensorError);
  CHECK_EQ_STR(last("sensor"), "ok");
  CHECK_EQ_STR(last("heating"), "ON");
}

TEST(valore_85_di_accensione_ignorato) {
  boot();
  setTemp(22.0f);
  setTemp(85.0f);
  CHECK(fabsf(tempC - 22.0f) < 0.01f);
}

TEST(setpoint_cmd_valido_virgola_e_limiti) {
  boot();
  mqtt.inject(topic("setpoint_cmd").c_str(), "22,5");
  CHECK_EQ_STR(last("setpoint"), "22.5");
  mqtt.inject(topic("setpoint_cmd").c_str(), "40");
  CHECK_EQ_STR(last("setpoint"), "30.0");
  mqtt.inject(topic("setpoint_cmd").c_str(), "1");
  CHECK_EQ_STR(last("setpoint"), "5.0");
  int n = mqtt.count(topic("setpoint"));
  mqtt.inject(topic("setpoint_cmd").c_str(), "abc");
  mqtt.inject(topic("setpoint_cmd").c_str(), "nan");
  mqtt.inject(topic("setpoint_cmd").c_str(), "inf");
  mqtt.inject(topic("setpoint_cmd").c_str(), "21x");
  CHECK(mqtt.count(topic("setpoint")) == n);   // nessun cambiamento
  CHECK(fabsf(st.setpoint - 5.0f) < 0.01f);
}

TEST(mode_off_spegne_la_richiesta) {
  boot();
  setTemp(18.0f);
  CHECK_EQ_STR(last("heating"), "ON");
  mqtt.inject(topic("mode_cmd").c_str(), "OFF");
  CHECK_EQ_STR(last("heating"), "OFF");
  CHECK_EQ_STR(last("mode"), "off");
  CHECK_EQ_STR(last("action"), "off");
  setTemp(17.0f);
  CHECK_EQ_STR(last("heating"), "OFF");
  mqtt.inject(topic("mode_cmd").c_str(), "boh");   // ignorato
  CHECK(!st.enabled);
}

TEST(stato_salvato_in_flash_solo_dopo_10s) {
  boot();
  CHECK(!LittleFS.exists("/state.json"));
  mqtt.inject(topic("setpoint_cmd").c_str(), "23");
  RUN_FOR(STATE_SAVE_DELAY_MS - 1000);
  CHECK(!LittleFS.exists("/state.json"));
  RUN_FOR(2000);
  CHECK(LittleFS.exists("/state.json"));
  CHECK(!LittleFS.exists("/state.json.tmp"));
  JsonDocument doc;
  CHECK(deserializeJson(doc, LittleFS.files["/state.json"]) == DeserializationError::Ok);
  CHECK(fabsf(doc["setpoint"].as<float>() - 23.0f) < 0.01f);
}

TEST(nessuna_scrittura_se_lo_stato_torna_uguale) {
  boot();
  mqtt.inject(topic("setpoint_cmd").c_str(), "23");
  mqtt.inject(topic("setpoint_cmd").c_str(), "21");   // torna al valore salvato
  RUN_FOR(STATE_SAVE_DELAY_MS + 2000);
  CHECK(!LittleFS.exists("/state.json"));
}

TEST(stato_ricaricato_al_riavvio) {
  g_millis = 1000;
  LittleFS.files["/net.json"] = netJson();
  LittleFS.files["/state.json"] = "{\"setpoint\":19.5,\"season\":\"summer\",\"enabled\":false}";
  setup();
  loop();
  CHECK(fabsf(st.setpoint - 19.5f) < 0.01f);
  CHECK(!st.winter);
  CHECK(!st.enabled);
  CHECK_EQ_STR(mqtt.retained[topic("mode")], "off");
}

TEST(state_json_corrotto_usa_default) {
  g_millis = 1000;
  LittleFS.files["/net.json"] = netJson();
  LittleFS.files["/state.json"] = "{\"setpoint\":";
  setup();
  CHECK(fabsf(st.setpoint - 21.0f) < 0.01f);
  CHECK(st.winter && st.enabled);
}

TEST(info_json_valido) {
  boot();
  JsonDocument doc;
  CHECK(deserializeJson(doc, mqtt.retained[topic("info")]) == DeserializationError::Ok);
  CHECK_EQ_STR(doc["fw"].as<const char*>(), FW_VERSION);
}

TEST(info_json_valido_con_correzione_scritta_con_la_virgola) {
  boot("Sala", "-2,5");                 // accettato dal portale (virgola italiana)
  CHECK(fabsf(tempOffset + 2.5f) < 0.01f);
  JsonDocument doc;
  CHECK(deserializeJson(doc, mqtt.retained[topic("info")]) == DeserializationError::Ok);
  CHECK(fabsf(doc["offset"].as<float>() + 2.5f) < 0.01f);
}

TEST(correzione_fuori_limite_azzerata) {
  boot("Sala", "15");
  CHECK(tempOffset == 0.0f);
}

TEST(zona_ripulita_dal_portale) {
  boot();
  wm.param("zona")->setValueForTest("Sala Grande/#");
  wm.param("offset")->setValueForTest("-1.5");
  wm.saveParamsCb();
  CHECK_EQ_STR(cfg.zona, "Sala_Grande__");
  CHECK(restartPending);
  JsonDocument doc;
  CHECK(deserializeJson(doc, LittleFS.files["/net.json"]) == DeserializationError::Ok);
  CHECK_EQ_STR(doc["zona"].as<const char*>(), "Sala_Grande__");
  RUN_FOR(RESTART_DELAY_MS + 100);
  CHECK(ESP.restarts >= 1);
}

TEST(senza_zona_apre_il_portale) {
  g_millis = 1000;
  LittleFS.files["/net.json"] = netJson("");
  setup();
  loop();
  CHECK(!configured);
  CHECK(wm.portalStarts == 1);
  CHECK(mqtt.connectAttempts == 0);
  RUN_FOR(RENDER_PERIOD_MS * 2);
  CHECK(display.frame.find("Manca la zona") != std::string::npos);
}

TEST(encoder_primo_scatto_mostra_poi_cambia) {
  boot();
  encSteps = 1;
  loop();
  CHECK(screen == SCR_SETPOINT);
  CHECK(fabsf(st.setpoint - 21.0f) < 0.01f);
  encSteps = 3;
  loop();
  CHECK(fabsf(st.setpoint - 22.5f) < 0.01f);
  CHECK_EQ_STR(last("setpoint"), "22.5");
  RUN_FOR(UI_TIMEOUT_MS + 100);
  CHECK(screen == SCR_AMBIENT);
}

TEST(encoder_isr_quadratura) {
  boot();
  // un "dente" completo in avanti: 00 -> 01 -> 11 -> 10 -> 00 (CLK,DT)
  const int seq[][2] = { { 0, 1 }, { 1, 1 }, { 1, 0 }, { 0, 0 } };
  g_pinIn[PIN_ENC_CLK] = 0; g_pinIn[PIN_ENC_DT] = 0;
  encState = 0; encAccum = 0; encSteps = 0;
  for (auto& s : seq) { g_pinIn[PIN_ENC_CLK] = s[0]; g_pinIn[PIN_ENC_DT] = s[1]; encISR(); }
  CHECK(encSteps == 1 || encSteps == -1);
  // un dente all'indietro: 00 -> 10 -> 11 -> 01 -> 00, deve tornare a zero
  const int rev[][2] = { { 1, 0 }, { 1, 1 }, { 0, 1 }, { 0, 0 } };
  for (auto& s : rev) { g_pinIn[PIN_ENC_CLK] = s[0]; g_pinIn[PIN_ENC_DT] = s[1]; encISR(); }
  CHECK(encSteps == 0);
  // rimbalzo (avanti-indietro sullo stesso fronte) non conta scatti
  for (int i = 0; i < 10; i++) {
    g_pinIn[PIN_ENC_DT] = 1; encISR();
    g_pinIn[PIN_ENC_DT] = 0; encISR();
  }
  CHECK(encSteps == 0);
}

TEST(pressione_2s_cambia_stagione) {
  boot();
  g_pinIn[PIN_ENC_SW] = LOW;
  RUN_FOR(SEASON_PRESS_MS + 500);
  g_pinIn[PIN_ENC_SW] = HIGH;
  RUN_FOR(200);
  CHECK(!st.winter);
  CHECK_EQ_STR(last("season"), "summer");
  CHECK(wm.portalStarts == 0);
}

TEST(pressione_breve_non_fa_nulla) {
  boot();
  g_pinIn[PIN_ENC_SW] = LOW;
  RUN_FOR(500);
  g_pinIn[PIN_ENC_SW] = HIGH;
  RUN_FOR(200);
  CHECK(st.winter);
}

TEST(pressione_8s_apre_portale_senza_cambiare_stagione) {
  boot();
  g_pinIn[PIN_ENC_SW] = LOW;
  RUN_FOR(PORTAL_PRESS_MS + 500);
  CHECK(wm.portalStarts == 1);
  CHECK(wm.portalTimeout == PORTAL_TIMEOUT_S);
  g_pinIn[PIN_ENC_SW] = HIGH;
  RUN_FOR(200);
  CHECK(st.winter);
  CHECK(mqtt.connected());              // il termostato continua a lavorare
}

TEST(flash_5s_reset_di_fabbrica) {
  boot();
  g_pinIn[PIN_FLASH] = LOW;
  RUN_FOR(FACTORY_PRESS_MS + 200);
  CHECK(wm.resets >= 1);
  CHECK(!LittleFS.exists("/net.json"));
  CHECK(ESP.restarts >= 1);
}

TEST(wifi_giu_riavvio_dopo_10_minuti_senza_cancellare_credenziali) {
  boot();
  WiFi.st = WL_DISCONNECTED;
  RUN_FOR(WIFI_REBOOT_MS - 60000);
  CHECK(ESP.restarts == 0);
  CHECK(WiFi.reconnects >= 8);
  RUN_FOR(120000);
  CHECK(ESP.restarts >= 1);
  CHECK(wm.resets == 0);
}

TEST(mqtt_giu_ritenta_ogni_5s) {
  boot();
  mqtt.disconnect();
  mqtt.connectOk = false;
  int a = mqtt.connectAttempts;
  RUN_FOR(MQTT_RETRY_MS * 4 + 100);
  CHECK(mqtt.connectAttempts - a >= 4 && mqtt.connectAttempts - a <= 5);
  mqtt.connectOk = true;
  RUN_FOR(MQTT_RETRY_MS + 100);
  CHECK(mqtt.connected());
}

TEST(heating_ripubblicato_ogni_10s) {
  boot();
  int n = mqtt.count(topic("heating"));
  RUN_FOR(PUBLISH_PERIOD_MS * 6 + 100);
  CHECK(mqtt.count(topic("heating")) - n >= 6);   // la centralina ha 15 min di timeout
}

TEST(ota_ide_pubblica_offline) {
  boot();
  CHECK(ArduinoOTA.begun);
  CHECK_EQ_STR(ArduinoOTA.host, "termostato-sala");
  ArduinoOTA.startCb();
  CHECK_EQ_STR(mqtt.retained[topic("availability")], "offline");
  CHECK(!mqtt.connected());
}

TEST(ota_disattivato_senza_password) {
  g_millis = 1000;
  LittleFS.files["/net.json"] =
    "{\"server\":\"broker\",\"zona\":\"Sala\",\"offset\":\"0\",\"ota_pass\":\"\"}";
  setup();
  RUN_FOR(1000);
  CHECK(!ArduinoOTA.begun);
}

TEST(migrazione_da_v1_spiffs) {
  g_millis = 1000;
  LittleFS.mountOk = false;
  SPIFFS.files["/config.json"] =
    "{\"mqtt_server\":\"10.0.0.2\",\"mqtt_port\":\"1883\",\"mqtt_user\":\"ha\",\"mqtt_pass\":\"x\","
    "\"setpoint\":22.5,\"season\":\"winter\",\"enabled\":true}";
  setup();
  CHECK(LittleFS.formats == 1);
  CHECK_EQ_STR(cfg.server, "10.0.0.2");
  CHECK(fabsf(st.setpoint - 22.5f) < 0.01f);
  CHECK(LittleFS.exists("/net.json"));
  CHECK(LittleFS.exists("/state.json"));
  CHECK(!configured);                   // in v1 la zona non c'era: si apre il portale
  CHECK(wm.portalStarts == 1);
}

int main() { return runAll("termostato"); }
