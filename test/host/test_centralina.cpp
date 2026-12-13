// Test della logica della centralina 4 relè, compilando il firmware vero
// (.ino) contro i mock dell'hardware.
#include "Arduino.h"
#include "harness.h"
// Ora locale finta per l'antibloccaggio (-1 = orologio non sincronizzato).
static int g_hour = 12;
#define PZ_LOCAL_HOUR() g_hour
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
  CHECK(mqtt.subs.size() == 17);           // 4 zone x 4 topic + cmd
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

static std::string logText() {
  static char buf[PZ_LOG_DUMP_SIZE];
  logDump(buf, sizeof(buf));
  return buf;
}
static bool logHas(const char* t) { return logText().find(t) != std::string::npos; }

TEST(wifi_giu_portale_di_riserva_poi_riavvio) {
  boot();
  WiFi.st = WL_DISCONNECTED;
  RUN_FOR(WIFI_FALLBACK_MS - 30000);
  CHECK(!portalActive);
  CHECK(WiFi.reconnects >= 3);
  RUN_FOR(60000);
  CHECK(portalActive && fallbackPortal);           // dopo 5 min: rete ESP_Config
  CHECK(wm.portalTimeout == PORTAL_TIMEOUT_S);
  CHECK(!wm.getWebPortalActive());
  CHECK(logHas("aperta (WiFi assente da 5 min)"));
  RUN_FOR(PORTAL_TIMEOUT_S * 1000UL + 1000);
  CHECK(!portalActive);                            // si chiude da sola: riprova la rete di casa
  CHECK(ESP.restarts == 0);
  RUN_FOR(WIFI_FALLBACK_MS - 60000);               // altri 5 min di tentativi
  CHECK(ESP.restarts == 0);
  RUN_FOR(120000);
  CHECK(ESP.restarts >= 1);                        // circa 15 min in tutto
  CHECK(wm.resets == 0);                           // credenziali mai cancellate
}

TEST(wifi_torna_prima_del_portale_di_riserva) {
  boot();
  WiFi.st = WL_DISCONNECTED;
  RUN_FOR(120000);
  WiFi.st = WL_CONNECTED;
  RUN_FOR(WIFI_REBOOT_MS);
  CHECK(!portalActive);
  CHECK(ESP.restarts == 0);
  CHECK(logHas("WiFi perso"));
}

TEST(portale_web_sempre_attivo_su_ip_di_casa) {
  boot();
  CHECK(wm.getWebPortalActive());
  CHECK(wm.menu.size() && wm.menu[0] == "custom");
  auto r = wm.server->get("/stato");
  CHECK(r.code == 200 && r.body.find("Centralina riscaldamento") != std::string::npos);
  CHECK(wm.server->get("/log").code == 200);
  CHECK(MDNS.begun && MDNS.host == "centralina-risc");
  CHECK(!ArduinoOTA.mdns && MDNS.arduinoPort == 8266);
  CHECK(std::string(wm.customMenu).find("Stato e log") != std::string::npos);
}

TEST(stato_json_con_zone_attese_e_termostati) {
  boot();
  mqtt.inject("termostato/Sala/availability", "online");
  mqtt.inject("termostato/Bagno/availability", "offline");
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK_EQ_STR(d["fw"].as<const char*>(), FW_VERSION);
  CHECK(d["mqtt"].as<bool>());
  CHECK_EQ_STR(d["zone"][2]["nome"].as<const char*>(), "Sala");
  CHECK(d["zone"][2]["richiesto"].as<bool>());
  CHECK(!d["zone"][2]["rele"].as<bool>());
  CHECK(d["zone"][2]["attesa_s"].as<int>() > 60);  // OFF minimo dopo l'avvio
  CHECK_EQ_STR(d["zone"][2]["termostato"].as<const char*>(), "online");
  CHECK_EQ_STR(d["zone"][0]["termostato"].as<const char*>(), "offline");
  CHECK_EQ_STR(d["zone"][3]["termostato"].as<const char*>(), "?");
  pastBootLockout();
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK(d["zone"][2]["rele"].as<bool>());
  CHECK(d["zone"][2]["attesa_s"].as<int>() == 0);
}

TEST(log_relè_con_motivo) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(logHas("Sala: termostato chiede ON"));
  CHECK(logHas("Sala: rele ON (richiesta)"));
  mqtt.inject("termostato/Sala/season", "summer");
  CHECK(logHas("Sala: stagione estate"));
  CHECK(logHas("Sala: rele OFF (estate)"));
  mqtt.inject("termostato/Bagno/heating", "ON");
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Bagno/availability", "offline");
  CHECK(logHas("Bagno: rele OFF (termostato offline)"));
  mqtt.inject("termostato/CameraGrande/heating", "ON");
  RUN_FOR(SAFETY_MS + 60000);
  CHECK(logHas("CameraGrande: nessun comando da 15 min"));
  CHECK(logHas("CameraGrande: rele OFF (nessun comando da 15 min)"));
  CHECK(logHas("Avvio firmware " FW_VERSION));
  CHECK(logHas("MQTT connesso a broker:1883"));
}

TEST(heating_ripetuto_non_riempie_il_log) {
  boot();
  pastBootLockout();
  uint32_t n0 = pzLogTotal;
  for (int i = 0; i < 30; i++) { mqtt.inject("termostato/Sala/heating", "ON"); RUN_FOR(10000); }
  CHECK(pzLogTotal - n0 <= 3);                     // "chiede ON" + "rele ON"
}

TEST(comando_mqtt_restart) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/heating", "ON");
  loop();
  CHECK(relayIsOn(2));
  mqtt.inject("riscaldamento/centralina/cmd", "restart");
  RUN_FOR(RESTART_DELAY_MS + 200);
  CHECK(ESP.restarts >= 1);
  CHECK(!relayIsOn(2));                            // spento prima di riavviare
}

TEST(pagina_e_json_anche_con_rete_esp_config) {
  boot();
  g_pinIn[BUTTON_PINS[0]] = LOW;
  g_pinIn[BUTTON_PINS[3]] = LOW;
  RUN_FOR(COMBO_PORTAL_MS + 200);
  CHECK(portalActive && !fallbackPortal);
  CHECK(!wm.getWebPortalActive());
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK_EQ_STR(d["portale"].as<const char*>(), "aperto");
  g_pinIn[BUTTON_PINS[0]] = HIGH;
  g_pinIn[BUTTON_PINS[3]] = HIGH;
  RUN_FOR(PORTAL_TIMEOUT_S * 1000UL + 1000);
  CHECK(!portalActive);
  CHECK(wm.getWebPortalActive());                  // torna il portale sull'IP di casa
  CHECK(wm.server->get("/stato").code == 200);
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

TEST(stato_json_valido_nel_caso_peggiore) {
  WiFi.ssid = std::string(32, '\x01');
  boot();
  strlcpy(cfg.server, std::string(63, '"').c_str(), sizeof(cfg.server));
  for (uint8_t i = 0; i < 4; i++) strlcpy(cfg.zone[i], std::string(23, 'A' + i).c_str(), sizeof(cfg.zone[i]));
  strlcpy(resetReason, "Hardware Watchdog Reset 1234567", sizeof(resetReason));
  g_millis = 4000000000UL;
  JsonDocument d;
  std::string body = wm.server->get("/stato.json").body;
  CHECK(deserializeJson(d, body) == DeserializationError::Ok);
  CHECK(d["zone"].size() == 4);
  printf("    (stato.json nel caso peggiore: %zu byte)\n", body.size());
}

// Salta avanti nel tempo senza far girare il loop per giorni.
static void skipDays(uint32_t days) { g_millis += days * DAY_MS; loop(); }

TEST(antibloccaggio_apre_5_minuti_una_zona_alla_volta) {
  boot();
  for (uint8_t i = 0; i < 4; i++) mqtt.inject(topicSeason[i], "summer");
  skipDays(7);
  CHECK(relayIsOn(0));                           // prima zona ferma: aperta
  CHECK(!relayIsOn(1) && !relayIsOn(2) && !relayIsOn(3));
  CHECK(logHas("Bagno: rele ON (antibloccaggio)"));
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK(d["zone"][0]["antibloccaggio"].as<bool>());
  CHECK(d["antiblocco_giorni"].as<int>() == 7);
  mqtt.inject("termostato/Bagno/season", "summer");   // ripubblicata: non la interrompe
  RUN_FOR(60000);
  CHECK(relayIsOn(0));
  RUN_FOR(EXERCISE_MS);
  CHECK(!relayIsOn(0));
  CHECK(logHas("Bagno: rele OFF (fine antibloccaggio)"));
  RUN_FOR(EXERCISE_MS + 5000);                   // poi tocca alla seconda
  CHECK(logHas("CameraPiccola: rele ON (antibloccaggio)"));
  RUN_FOR(3 * (EXERCISE_MS + 5000));
  CHECK(logHas("CameraGrande: rele OFF (fine antibloccaggio)"));
  RUN_FOR(EXERCISE_MS);                          // tutte mosse: niente altro per 7 giorni
  CHECK(!relayIsOn(0) && !relayIsOn(1) && !relayIsOn(2) && !relayIsOn(3));
}

TEST(antibloccaggio_solo_a_mezzogiorno_se_l_ora_e_nota) {
  boot();
  g_hour = 3;
  skipDays(8);
  RUN_FOR(10000);
  CHECK(!relayIsOn(0));
  g_hour = 12;
  RUN_FOR(1000);
  CHECK(relayIsOn(0));
}

TEST(antibloccaggio_senza_ora_parte_comunque) {
  boot();
  g_hour = -1;
  skipDays(7);
  CHECK(relayIsOn(0));
}

TEST(antibloccaggio_non_tocca_le_zone_che_si_muovono) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Bagno/heating", "ON");
  loop();
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Bagno/heating", "OFF");
  loop();
  CHECK(!relayIsOn(0));
  g_millis = 7 * DAY_MS + 60000;                 // le altre ferme dall'avvio: 7 giorni passati;
  loop();                                        // Bagno mossa 5 min dopo: non ancora
  CHECK(!relayIsOn(0));
  CHECK(relayIsOn(1));                           // CameraPiccola ferma dall'avvio
}

TEST(antibloccaggio_interrotto_da_richiesta_vera) {
  boot();
  skipDays(7);
  CHECK(relayIsOn(0));
  mqtt.inject("termostato/Bagno/heating", "ON");
  RUN_FOR(EXERCISE_MS + 60000);
  CHECK(relayIsOn(0));                           // resta acceso: ora comanda il termostato
  CHECK(logHas("Bagno: antibloccaggio interrotto da una richiesta"));
  mqtt.inject("termostato/Bagno/heating", "OFF");
  loop();
  CHECK(!relayIsOn(0));
}

TEST(antibloccaggio_disattivato_e_limiti_dal_portale) {
  boot();
  wm.param("antiblocco")->setValueForTest("0");
  wm.saveParamsCb();
  CHECK(exerciseDays == 0);
  skipDays(20);
  CHECK(!relayIsOn(0) && !relayIsOn(1));
  wm.param("antiblocco")->setValueForTest("99");
  wm.saveParamsCb();
  CHECK(exerciseDays == EXERCISE_MAX_DAYS);
  JsonDocument doc;
  CHECK(deserializeJson(doc, LittleFS.files["/net.json"]) == DeserializationError::Ok);
  CHECK_EQ_STR(doc["antiblocco"].as<const char*>(), "30");
}

TEST(antibloccaggio_di_serie_7_giorni_anche_da_config_vecchia) {
  boot();                                        // net.json senza "antiblocco"
  CHECK(exerciseDays == 7);
}

int main() { return runAll("centralina"); }
