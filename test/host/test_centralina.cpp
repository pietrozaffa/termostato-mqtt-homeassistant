// Test della logica della centralina 4 relè, compilando il firmware vero
// (.ino) contro i mock dell'hardware.
#include "Arduino.h"
#include "harness.h"
#include "../../centralina_termostati_4rele/centralina_termostati_4rele.ino"

// Relè active-LOW: acceso = pin a LOW.
static bool relayIsOn(int zone) { return g_pinOut[RELAY_PINS[zone]] == LOW; }

static const char* NET_JSON =
  "{\"server\":\"broker\",\"port\":\"1883\",\"user\":\"u\",\"pass\":\"p\",\"ota_pass\":\"ota\","
  "\"z1\":\"Bagno\",\"z2\":\"CameraPiccola\",\"z3\":\"Sala\",\"z4\":\"CameraGrande\"}";

// Avvio "configurato" con WiFi e broker raggiungibili.
static void boot(uint32_t startMillis = 1000) {
  g_millis = startMillis;
  LittleFS.files["/net.json"] = NET_JSON;
  setup();
  loop();   // connette l'MQTT
}

// Porta il sistema oltre il tempo minimo di OFF iniziale (2 min dall'avvio).
static void pastBootLockout() { RUN_FOR(MIN_OFF_MS + 1000); }

// ---------------------------------------------------------------------------

TEST(avvio_rele_spenti_e_mqtt_connesso) {
  boot();
  for (int i = 0; i < 4; i++) {
    CHECK(g_pinOut[RELAY_PINS[i]] == HIGH);
    CHECK(g_pinMode[RELAY_PINS[i]] == OUTPUT);
  }
  CHECK(mqtt.connected());
  CHECK_EQ_STR(mqtt.willTopic, "riscaldamento/centralina/availability");
  CHECK_EQ_STR(mqtt.willMsg, "offline");
  CHECK(mqtt.willRetain);
  CHECK_EQ_STR(mqtt.retained["riscaldamento/centralina/availability"], "online");
  CHECK(mqtt.subs.size() == 16);
  CHECK_EQ_STR(mqtt.retained["riscaldamento/Sala/state"], "OFF");
}

TEST(heating_on_accende_dopo_off_minimo_iniziale) {
  boot();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(!relayIsOn(2));                 // appena acceso: rispetta i 2 min di OFF minimo
  pastBootLockout();
  CHECK(relayIsOn(2));
  CHECK_EQ_STR(mqtt.retained["riscaldamento/Sala/state"], "ON");
  CHECK(!relayIsOn(0) && !relayIsOn(1) && !relayIsOn(3));
}

TEST(on_minimo_3_minuti) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  loop();
  CHECK(relayIsOn(0));
  RUN_FOR(30000);
  mqtt.inject("termostato/Bagno/heating", "OFF");
  loop();
  CHECK(relayIsOn(0));                  // solo 30 s: deve restare acceso
  RUN_FOR(MIN_ON_MS);
  CHECK(!relayIsOn(0));
}

TEST(off_minimo_2_minuti_tra_un_ciclo_e_l_altro) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Bagno/heating", "OFF");
  loop();
  CHECK(!relayIsOn(0));
  mqtt.inject("termostato/Bagno/heating", "ON");
  RUN_FOR(60000);
  CHECK(!relayIsOn(0));                 // solo 1 min di pausa
  RUN_FOR(MIN_OFF_MS);
  CHECK(relayIsOn(0));
}

TEST(estate_spegne_subito_e_ignora_heating) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(relayIsOn(2));
  mqtt.inject("termostato/Sala/season", "summer");
  CHECK(!relayIsOn(2));                 // subito, anche dentro l'ON minimo
  mqtt.inject("termostato/Sala/heating", "ON");
  RUN_FOR(MIN_OFF_MS + 5000);
  CHECK(!relayIsOn(2));
  mqtt.inject("riscaldamento/Sala/set", "ON");   // override HA ignorato in estate
  RUN_FOR(5000);
  CHECK(!relayIsOn(2));
  mqtt.inject("termostato/Sala/season", "winter");
  mqtt.inject("termostato/Sala/heating", "ON");
  RUN_FOR(1000);
  CHECK(relayIsOn(2));
}

TEST(termostato_offline_spegne_la_zona) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/CameraGrande/heating", "ON");
  RUN_FOR(MIN_ON_MS + 1000);
  CHECK(relayIsOn(3));
  mqtt.inject("termostato/CameraGrande/availability", "offline");
  CHECK(!relayIsOn(3));
}

TEST(timeout_sicurezza_15_minuti_senza_comandi) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  RUN_FOR(SAFETY_MS - 60000);
  CHECK(relayIsOn(2));
  RUN_FOR(120000);
  CHECK(!relayIsOn(2));
}

TEST(comandi_ripetuti_tengono_la_zona_accesa) {
  boot();
  pastBootLockout();
  for (int i = 0; i < 20 * 6; i++) {    // 20 minuti, un ON ogni 10 s
    mqtt.inject("termostato/Sala/heating", "ON");
    RUN_FOR(10000);
  }
  CHECK(relayIsOn(2));
}

TEST(accensioni_sfasate_di_800ms) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  mqtt.inject("termostato/Sala/heating", "ON");
  CHECK(relayIsOn(0));
  CHECK(!relayIsOn(2));
  RUN_FOR(STAGGER_MS + 10);
  CHECK(relayIsOn(2));
}

TEST(payload_tollerante_maiuscole_e_spazi) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", " on\r\n");
  loop();
  CHECK(relayIsOn(0));
  mqtt.inject("termostato/Bagno/season", "SUMMER");
  CHECK(!relayIsOn(0));
}

TEST(override_ha_set_in_inverno) {
  boot();
  pastBootLockout();
  mqtt.inject("riscaldamento/CameraPiccola/set", "ON");
  loop();
  CHECK(relayIsOn(1));
}

TEST(pressione_lunga_spegne_tutto_subito) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  RUN_FOR(1000);
  mqtt.inject("termostato/Sala/heating", "ON");
  RUN_FOR(1000);
  CHECK(relayIsOn(0) && relayIsOn(2));
  g_pinIn[BUTTON_PINS[1]] = LOW;        // pulsante CameraPiccola
  RUN_FOR(LONG_MS + 200);
  g_pinIn[BUTTON_PINS[1]] = HIGH;
  RUN_FOR(100);
  CHECK(!relayIsOn(0) && !relayIsOn(2));   // anche dentro l'ON minimo
}

TEST(pressione_breve_accende_la_zona) {
  boot();
  pastBootLockout();
  g_pinIn[BUTTON_PINS[0]] = LOW;
  RUN_FOR(200);
  g_pinIn[BUTTON_PINS[0]] = HIGH;
  RUN_FOR(200);
  CHECK(relayIsOn(0));
}

TEST(combo_apre_portale_senza_spegnere_tutto) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(relayIsOn(2));
  g_pinIn[BUTTON_PINS[0]] = LOW;
  g_pinIn[BUTTON_PINS[3]] = LOW;
  RUN_FOR(COMBO_PORTAL_MS + 200);
  CHECK(wm.portalStarts == 1);
  CHECK_EQ_STR(wm.apPass, "pizaff123");
  g_pinIn[BUTTON_PINS[0]] = HIGH;
  g_pinIn[BUTTON_PINS[3]] = HIGH;
  RUN_FOR(200);
  CHECK(relayIsOn(2));                  // il rilascio della combo non è un "tutto OFF"
  CHECK(wm.resets == 0);
}

TEST(combo_15s_reset_di_fabbrica) {
  boot();
  g_pinIn[BUTTON_PINS[0]] = LOW;
  g_pinIn[BUTTON_PINS[3]] = LOW;
  RUN_FOR(COMBO_RESET_MS + 200);
  CHECK(wm.resets >= 1);
  CHECK(!LittleFS.exists("/net.json"));
  CHECK(ESP.restarts >= 1);
}

TEST(ota_spegne_tutti_i_rele) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  loop();
  CHECK(relayIsOn(0));
  CHECK(ArduinoOTA.begun);
  ArduinoOTA.startCb();
  for (int i = 0; i < 4; i++) CHECK(!relayIsOn(i));
  CHECK_EQ_STR(mqtt.retained["riscaldamento/centralina/availability"], "offline");
  mqtt.inject("termostato/Bagno/heating", "ON");   // durante l'OTA nessuna accensione
  RUN_FOR(MIN_OFF_MS + 1000);
  CHECK(!relayIsOn(0));
}

TEST(ota_dal_portale_spegne_i_rele) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  loop();
  wm.preOtaCb();
  CHECK(!relayIsOn(0));
}

TEST(rollover_di_millis_a_49_giorni) {
  boot(0xFFFFFFFFu - 60000);            // il contatore si azzera 1 min dopo l'avvio
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(relayIsOn(2));
  mqtt.inject("termostato/Sala/heating", "OFF");
  RUN_FOR(60000);
  CHECK(relayIsOn(2));                  // l'ON minimo vale anche a cavallo dello zero
  RUN_FOR(MIN_ON_MS);
  CHECK(!relayIsOn(2));
}

TEST(wifi_giu_riavvio_dopo_15_minuti_senza_cancellare_credenziali) {
  boot();
  WiFi.st = WL_DISCONNECTED;
  RUN_FOR(WIFI_REBOOT_MS - 60000);
  CHECK(ESP.restarts == 0);
  CHECK(WiFi.reconnects >= 10);
  RUN_FOR(120000);
  CHECK(ESP.restarts >= 1);
  CHECK(wm.resets == 0);
}

TEST(info_json_valido) {
  boot();
  JsonDocument doc;
  CHECK(deserializeJson(doc, mqtt.retained["riscaldamento/centralina/info"]) == DeserializationError::Ok);
  CHECK_EQ_STR(doc["zones"][2].as<const char*>(), "Sala");
}

TEST(nomi_zona_ripuliti_dal_portale) {
  boot();
  wm.param("z3")->setValueForTest("Sala Grande/#");
  wm.param("z4")->setValueForTest("");
  wm.saveParamsCb();
  CHECK_EQ_STR(cfg.zone[2], "Sala_Grande__");
  CHECK_EQ_STR(cfg.zone[3], "CameraGrande");   // vuoto = nome di default
  CHECK(restartPending);
  JsonDocument doc;
  CHECK(deserializeJson(doc, LittleFS.files["/net.json"]) == DeserializationError::Ok);
  CHECK_EQ_STR(doc["z3"].as<const char*>(), "Sala_Grande__");
}

TEST(primo_avvio_senza_configurazione_apre_portale) {
  g_millis = 1000;
  wm.wifiSaved = false;
  setup();
  loop();
  CHECK(wm.portalStarts == 1);
  CHECK(wm.portalTimeout == 0);         // primo avvio: portale senza scadenza
  CHECK(mqtt.connectAttempts == 0);
}

TEST(migrazione_da_v1_spiffs) {
  g_millis = 1000;
  LittleFS.mountOk = false;
  SPIFFS.files["/config.json"] =
    "{\"mqtt_server\":\"10.0.0.2\",\"mqtt_port\":\"1884\",\"mqtt_user\":\"ha\",\"mqtt_pass\":\"x\"}";
  setup();
  CHECK(LittleFS.formats == 1);
  CHECK_EQ_STR(cfg.server, "10.0.0.2");
  CHECK_EQ_STR(cfg.port, "1884");
  CHECK(LittleFS.exists("/net.json"));
}

int main() { return runAll("centralina"); }
