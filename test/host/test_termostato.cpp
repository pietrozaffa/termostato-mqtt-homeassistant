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
  CHECK(mqtt.subs.size() == 6);            // setpoint_cmd, mode_cmd, season_cmd, cmd + stato relè e centralina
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
  CHECK_EQ_STR(last("setpoint"), "12.0");
  int n = mqtt.count(topic("setpoint"));
  mqtt.inject(topic("setpoint_cmd").c_str(), "abc");
  mqtt.inject(topic("setpoint_cmd").c_str(), "nan");
  mqtt.inject(topic("setpoint_cmd").c_str(), "inf");
  mqtt.inject(topic("setpoint_cmd").c_str(), "21x");
  CHECK(mqtt.count(topic("setpoint")) == n);   // nessun cambiamento
  CHECK(fabsf(st.setpoint - 12.0f) < 0.01f);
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

static void shortPress() {
  g_pinIn[PIN_ENC_SW] = LOW;
  RUN_FOR(300);
  g_pinIn[PIN_ENC_SW] = HIGH;
  RUN_FOR(300);
}

TEST(pressione_breve_mostra_info_senza_cambiare_nulla) {
  boot();
  shortPress();
  CHECK(st.winter);
  CHECK(screen == SCR_INFO);
  CHECK(display.frame.find("IP 192.168.1.50") != std::string::npos);
  CHECK(display.frame.find("termostato-sala.local") != std::string::npos);
  CHECK(display.frame.find("MQTT ok") != std::string::npos);
  CHECK(display.frame.find("v" FW_VERSION) != std::string::npos);
  shortPress();                                   // seconda pressione: chiude
  CHECK(screen == SCR_AMBIENT);
  shortPress();
  RUN_FOR(INFO_SHOW_MS + 200);                    // oppure si chiude da sola
  CHECK(screen == SCR_AMBIENT);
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

static std::string logText() {
  static char buf[PZ_LOG_DUMP_SIZE];
  logDump(buf, sizeof(buf));
  return buf;
}
static bool logHas(const char* t) { return logText().find(t) != std::string::npos; }

TEST(log_buffer_circolare_tiene_gli_ultimi) {
  g_millis = 5000;
  for (int i = 0; i < PZ_LOG_LINES + 10; i++) logEvent("riga %d", i);
  std::string t = logText();
  CHECK(t.find("riga 9\n") == std::string::npos);  // uscite dal buffer
  CHECK(t.find("riga 10\n") != std::string::npos);
  CHECK(t.find("riga 10\n") < t.find("riga 49\n")); // dalla più vecchia alla più recente
  CHECK(pzLogTotal == PZ_LOG_LINES + 10);
  std::string lunga(300, 'x');
  logEvent("%s", lunga.c_str());                   // troncata, niente overflow (ASan)
  CHECK(logText().find(std::string(PZ_LOG_MSG - 1, 'x')) != std::string::npos);
}

TEST(json_writer_escape) {
  char b[200];
  JsonW j(b, sizeof(b));
  j.obj().key("a").str("vir\"go\\la\nx").key("n").num(NAN, 1).key("v").num(21.25f, 1)
   .key("l").arr().integer(1).boolean(false).endArr().endObj();
  JsonDocument d;
  CHECK(j.ok());
  CHECK(deserializeJson(d, b) == DeserializationError::Ok);
  CHECK_EQ_STR(d["a"].as<const char*>(), "vir\"go\\la\nx");
  CHECK(d["n"].isNull());
  char small[8];
  JsonW k(small, sizeof(small));
  k.obj().key("lungo").str("troppo").endObj();
  CHECK(!k.ok());                                  // buffer pieno segnalato, niente overflow
}

TEST(portale_web_sempre_attivo_su_ip_di_casa) {
  boot();
  CHECK(wm.getWebPortalActive());
  CHECK(wm.menu.size() && wm.menu[0] == "custom");
  auto r = wm.server->get("/stato");
  CHECK(r.code == 200 && r.body.find("Log eventi") != std::string::npos);
  CHECK(MDNS.begun && MDNS.host == "termostato-sala");
  CHECK(!ArduinoOTA.mdns && MDNS.arduinoPort == 8266);
}

TEST(stato_json_completo) {
  boot("Sala", "-2.5");
  setTemp(23.0f);
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK_EQ_STR(d["zona"].as<const char*>(), "Sala");
  CHECK(fabsf(d["temp"].as<float>() - 20.5f) < 0.01f);
  CHECK(fabsf(d["raw"].as<float>() - 23.0f) < 0.01f);
  CHECK_EQ_STR(d["offset"].as<const char*>(), "-2.50");
  CHECK_EQ_STR(d["action"].as<const char*>(), "heating");
  CHECK_EQ_STR(d["heating"].as<const char*>(), "ON");
  CHECK_EQ_STR(d["sensor"].as<const char*>(), "ok");
  CHECK_EQ_STR(d["ssid"].as<const char*>(), "WiFi-Casa");
  CHECK(d["mqtt"].as<bool>() && d["wifi"].as<bool>());
  CHECK(d["ota"].as<bool>());
}

TEST(stato_json_valido_con_ssid_strano) {
  WiFi.ssid = "Casa \"Pietro\" \\ 2.4";
  boot();
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK_EQ_STR(d["ssid"].as<const char*>(), "Casa \"Pietro\" \\ 2.4");
}

TEST(stato_json_senza_sensore) {
  boot();
  setTemp(DEVICE_DISCONNECTED_C); setTemp(DEVICE_DISCONNECTED_C); setTemp(DEVICE_DISCONNECTED_C);
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK(d["temp"].isNull());
  CHECK_EQ_STR(d["sensor"].as<const char*>(), "error");
}

TEST(log_eventi_principali) {
  boot();
  setTemp(20.0f);
  mqtt.inject(topic("setpoint_cmd").c_str(), "19");
  mqtt.inject(topic("mode_cmd").c_str(), "boh");
  setTemp(DEVICE_DISCONNECTED_C); setTemp(DEVICE_DISCONNECTED_C); setTemp(DEVICE_DISCONNECTED_C);
  RUN_FOR(STATE_SAVE_DELAY_MS + 1000);
  CHECK(logHas("Avvio firmware " FW_VERSION));
  CHECK(logHas("WiFi connesso a WiFi-Casa, IP 192.168.1.50"));
  CHECK(logHas("MQTT connesso a broker:1883"));
  CHECK(logHas("Richiesta calore ON (T 20.0, SP 21.0)"));
  CHECK(logHas("Setpoint 19.0 da MQTT"));
  CHECK(logHas("Richiesta calore OFF"));
  CHECK(logText().find("Setpoint 19.0 da MQTT") < logText().find("Richiesta calore OFF"));  // prima la causa
  mqtt.inject(topic("setpoint_cmd").c_str(), "99");
  CHECK(logHas("Setpoint 30.0 da MQTT"));         // nel log il valore davvero applicato
  CHECK(logHas("Comando ignorato mode_cmd: 'boh'"));
  CHECK(logHas("Lettura sensore scartata (-127.0)"));
  CHECK(logHas("Sensore GUASTO: 3 letture errate"));
  CHECK(logHas("Stato salvato: SP 19.0, inverno, acceso"));
  auto r = wm.server->get("/log");
  CHECK(r.code == 200 && r.body.find("Sensore GUASTO") != std::string::npos);
}

TEST(log_mqtt_giu_senza_inondare) {
  boot();
  mqtt.disconnect();
  mqtt.connectOk = false;
  uint32_t n0 = pzLogTotal;
  RUN_FOR(10UL * 60000UL);                         // 10 min, 120 tentativi
  CHECK(logHas("MQTT disconnesso"));
  CHECK(logHas("connessione a broker:1883 fallita"));
  CHECK(pzLogTotal - n0 <= 14);
}

TEST(riquadro_di_stato_nella_home_del_portale) {
  boot();
  setTemp(20.0f);
  RUN_FOR(1100);
  std::string m = wm.customMenu;
  CHECK(m.find("Sala &nbsp;20.0 &deg;C") != std::string::npos);
  CHECK(m.find("richiesta calore") != std::string::npos);
  CHECK(m.find("action='/stato'") != std::string::npos);
}

TEST(encoder_8s_apre_esp_config_poi_torna_il_portale_di_casa) {
  boot();
  g_pinIn[PIN_ENC_SW] = LOW;
  RUN_FOR(PORTAL_PRESS_MS + 500);
  g_pinIn[PIN_ENC_SW] = HIGH;
  CHECK(portalActive);
  CHECK(!wm.getWebPortalActive());
  CHECK(wm.server->get("/stato.json").code == 200); // stato visibile anche da ESP_Config
  CHECK(logHas("aperta (encoder)"));
  RUN_FOR(PORTAL_TIMEOUT_S * 1000UL + 1000);
  CHECK(!portalActive);
  CHECK(wm.getWebPortalActive());
  CHECK(logHas("chiusa"));
}

TEST(comando_mqtt_restart) {
  boot();
  mqtt.inject(topic("cmd").c_str(), "restart");
  CHECK(ESP.restarts == 0);
  RUN_FOR(RESTART_DELAY_MS + 500);
  CHECK(ESP.restarts >= 1);
  CHECK(logHas("Riavvio richiesto via MQTT"));
}

// ---------------- display ----------------
// Pixel accesi nel riquadro dell'icona di richiesta (alto a destra).
static int iconPixels() {
  int n = 0;
  for (int y = 0; y < ICON_H; y++) for (int x = SCREEN_WIDTH - ICON_W; x < SCREEN_WIDTH; x++) n += display.px(x, y);
  return n;
}
// Disegna il frame all'istante "fase" del lampeggio (0 = acceso, 1 = spento).
static int iconAtPhase(int phase) {
  while ((int)((g_millis / BLINK_MS) % 2) != phase) g_millis++;
  render();
  return iconPixels();
}
static void callHeat() { setTemp(19.0f); CHECK(heatingRequest()); }

TEST(display_numero_grande_e_setpoint_visibile) {
  boot();
  setTemp(20.4f);
  render();
  CHECK(display.frame.find("20.4") != std::string::npos);
  CHECK(display.frame.find("\x10" "21.0") != std::string::npos);   // setpoint piccolo
  int x0, y0, x1, y1;
  display.bounds(x0, y0, x1, y1);
  CHECK(y1 - y0 >= 24);                        // cifre alte (font grande)
  // il numero grande sta tutto a sinistra della colonna delle icone
  int right = -1;
  for (int y = 0; y < 32; y++) for (int x = 0; x < 98; x++) if (display.px(x, y) && x > right) right = x;
  CHECK(right < 98);
}

TEST(display_numeri_lunghi_non_escono_dall_area) {
  boot();
  for (float t : { -9.5f, 29.9f }) {
    tempC = t;
    for (uint32_t k = 0; k < 5; k++) {          // tutte le posizioni anti burn-in
      g_millis = k * SHIFT_PERIOD_MS + 1;
      render();
      int maxX = -1, minX = 999;
      for (int y = 0; y < 32; y++) for (int x = 0; x < 98; x++)
        if (display.px(x, y)) { if (x > maxX) maxX = x; if (x < minX) minX = x; }
      CHECK(minX >= 0);
      CHECK(maxX <= 97);                         // non tocca la colonna destra
    }
  }
}

TEST(icona_fiamma_sempre_visibile_piena_vuota_o_lampeggiante) {
  boot();
  setTemp(21.0f);                              // nessuna richiesta
  CHECK(!heatingRequest());
  int vuota = iconAtPhase(0);
  CHECK(vuota > 0);                            // fiamma vuota, non sparisce
  CHECK(iconAtPhase(1) == vuota);
  callHeat();                                  // relè non noto: segue la richiesta
  int piena = iconAtPhase(0);
  CHECK(piena > vuota);
  CHECK(iconAtPhase(1) == piena);
  mqtt.inject("riscaldamento/Sala/state", "OFF");   // richiesta, relè ancora spento
  CHECK(iconAtPhase(0) == piena);
  CHECK(iconAtPhase(1) == vuota);
  mqtt.inject("riscaldamento/Sala/state", "ON");
  CHECK(iconAtPhase(0) == piena);
  CHECK(iconAtPhase(1) == piena);
  setTemp(25.0f);                              // richiesta finita, relè ancora acceso
  CHECK(!heatingRequest());
  CHECK(iconAtPhase(0) == piena);
  CHECK(iconAtPhase(1) == vuota);
  mqtt.inject("riscaldamento/Sala/state", "OFF");
  CHECK(iconAtPhase(0) == vuota);
  CHECK(iconAtPhase(1) == vuota);
  CHECK(logHas("Rele in centralina ON"));
}

TEST(icona_estate_fiocco_pieno_o_sottile) {
  boot();
  mqtt.inject(topic("mode_cmd").c_str(), "cool");
  setTemp(20.0f);
  CHECK(!callForHeat);
  int riposo = iconAtPhase(0);
  CHECK(riposo > 0);
  setTemp(26.0f);
  CHECK(callForHeat);
  int attivo = iconAtPhase(0);
  CHECK(attivo > 0 && attivo != riposo);
  CHECK(iconAtPhase(1) == attivo);
}

TEST(icona_avviso_se_centralina_offline) {
  boot();
  callHeat();
  mqtt.inject("riscaldamento/Sala/state", "ON");
  int piena = iconAtPhase(0);
  mqtt.inject("riscaldamento/centralina/availability", "offline");
  int avviso = iconAtPhase(0);
  CHECK(avviso > 0 && avviso != piena);
  int vuota = iconAtPhase(1);
  CHECK(vuota > 0 && vuota < piena);           // alterna con la fiamma vuota
  CHECK(logHas("Centralina OFFLINE"));
  JSON_DOC(doc, 1024);
  CHECK(!deserializeJson(doc, wm.server->get("/stato.json").body));
  CHECK_EQ_STR(doc["centralina"].as<const char*>(), "offline");
  CHECK_EQ_STR(doc["rele"].as<const char*>(), "ON");
}

TEST(display_si_spegne_e_il_primo_tocco_lo_riaccende_soltanto) {
  g_millis = 1000;
  LittleFS.files["/net.json"] = "{\"server\":\"broker\",\"zona\":\"Sala\",\"oled_off\":\"5\"}";
  setup(); loop();
  CHECK(oledOffMin == 5);
  RUN_FOR(4 * 60000UL);
  CHECK(display.on);
  RUN_FOR(60000UL + 500);
  CHECK(!display.on);
  // scatto dell'encoder: si riaccende ma il setpoint non cambia
  encSteps = 2;
  RUN_FOR(300);
  CHECK(display.on);
  CHECK(fabsf(st.setpoint - 21.0f) < 0.01f);
  CHECK(screen == SCR_AMBIENT);
  // si rispegne; una pressione lo riaccende senza aprire la schermata info
  RUN_FOR(5 * 60000UL + 500);
  CHECK(!display.on);
  shortPress();
  CHECK(display.on);
  CHECK(screen == SCR_AMBIENT);
  // un avviso di connessione non lo riaccende
  RUN_FOR(5 * 60000UL + 500);
  mqtt.disconnect();
  RUN_FOR(1000);
  CHECK(!display.on);
}

TEST(display_mai_spento_di_default) {
  boot();
  RUN_FOR(30 * 60000UL);
  CHECK(display.on);
  CHECK(display.contrast == CONTRAST_DIM);
}

TEST(opzione_spegnimento_dal_portale) {
  boot();
  pOled->setValueForTest("999");
  onPortalSave();
  CHECK(oledOffMin == OLED_OFF_MAX_MIN);
  CHECK(LittleFS.files["/net.json"].find("\"oled_off\":\"240\"") != std::string::npos);
}

TEST(portale_esp_config_alterna_istruzioni_e_temperatura) {
  boot();
  setTemp(20.4f);
  startPortal("test");
  bool help = false, temp = false;
  for (int i = 0; i < 80; i++) {
    RUN_FOR(100);
    render();
    if (display.frame.find("CONFIGURA DA WEB") != std::string::npos) help = true;
    if (display.frame.find("20.4") != std::string::npos && display.frame.find("CONFIG") != std::string::npos) temp = true;
  }
  CHECK(help);
  CHECK(temp);
}

static int areaPixels(int x0, int y0, int x1, int y1) {
  int n = 0;
  for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) n += display.px(x, y);
  return n;
}

TEST(icone_wifi_e_mqtt_barrate_quando_manca_la_connessione) {
  boot();
  render();
  int wifiOk = areaPixels(105, 24, 115, 31), mqttOk = areaPixels(119, 24, 127, 31);
  CHECK(wifiOk > 0 && mqttOk > 0);
  CHECK(display.px(119, 31) == false);         // frecce senza barra
  mqtt.isConnected = false;
  render();
  CHECK(areaPixels(105, 24, 115, 31) == wifiOk);
  CHECK(display.px(119, 31));                  // la barra parte dall'angolo in basso a sinistra
  WiFi.st = WL_DISCONNECTED;
  render();
  CHECK(display.px(105, 31));
  CHECK(areaPixels(SCREEN_WIDTH - ICON_W, 12, SCREEN_WIDTH - 1, 19) > 0);   // setpoint intatto
}

// Centralina spenta di colpo, senza che il broker pubblichi il suo LWT:
// basta il silenzio dello stato della zona per mostrare il triangolo.
TEST(triangolo_se_la_centralina_tace_anche_senza_lwt) {
  boot();
  callHeat();
  // la centralina è viva: ripubblica lo stato ogni 5 s
  for (int i = 0; i < 12; i++) { mqtt.inject("riscaldamento/Sala/state", "OFF"); RUN_FOR(5000); }
  CHECK(!ctrlDown());
  CHECK(iconAtPhase(1) > 0 && iconAtPhase(1) < iconAtPhase(0));   // lampeggia (attesa relè)
  int fiamma = iconAtPhase(0);
  // spenta: nessun messaggio, nessun LWT
  RUN_FOR(CTRL_SILENT_MS - 6000);
  CHECK(!ctrlDown());
  RUN_FOR(7000);
  CHECK(ctrlDown());
  int avviso = iconAtPhase(0);
  CHECK(avviso > 0 && avviso != fiamma);          // triangolo
  CHECK(logHas("Centralina non risponde"));
  JSON_DOC(doc, 1024);
  CHECK(!deserializeJson(doc, wm.server->get("/stato.json").body));
  CHECK_EQ_STR(doc["centralina"].as<const char*>(), "non risponde");
  // torna
  mqtt.inject("riscaldamento/Sala/state", "ON");
  RUN_FOR(200);
  CHECK(!ctrlDown());
  CHECK(logHas("Centralina di nuovo raggiungibile"));
}

// La centralina risponde (stato ogni 5 s) ma non accende mai il relè.
TEST(triangolo_se_la_richiesta_non_viene_eseguita_entro_5_min) {
  boot();
  callHeat();
  auto heartbeat = [](uint32_t ms, const char* v) {
    for (uint32_t t = 0; t < ms; t += 5000) { mqtt.inject("riscaldamento/Sala/state", v); RUN_FOR(5000); }
  };
  heartbeat(RELAY_WAIT_MS - 30000, "OFF");        // attesa lunga ma ancora normale
  CHECK(!ctrlDown());
  heartbeat(40000, "OFF");
  CHECK(ctrlDown());
  CHECK(iconAtPhase(0) != iconAtPhase(1));
  CHECK(logHas("Centralina non accende il rele"));
  JSON_DOC(doc, 1024);
  CHECK(!deserializeJson(doc, wm.server->get("/stato.json").body));
  CHECK_EQ_STR(doc["centralina"].as<const char*>(), "non accende il rel\u00e8");
  heartbeat(10000, "ON");                         // finalmente acceso
  CHECK(!ctrlDown());
  CHECK(logHas("Richiesta di nuovo allineata"));
}

TEST(attesa_normale_della_centralina_non_da_allarme) {
  boot();
  setTemp(21.0f);
  for (int ciclo = 0; ciclo < 3; ciclo++) {       // richiesta, 2-4 min di attesa, acceso
    callHeat();
    for (uint32_t t = 0; t < 230000; t += 5000) { mqtt.inject("riscaldamento/Sala/state", "OFF"); RUN_FOR(5000); }
    CHECK(!ctrlDown());
    mqtt.inject("riscaldamento/Sala/state", "ON");
    setTemp(25.0f);
    mqtt.inject("riscaldamento/Sala/state", "OFF");
  }
  CHECK(!logHas("non accende"));
}

TEST(nessun_falso_allarme_senza_centralina_con_quel_nome) {
  boot();
  callHeat();
  RUN_FOR(5 * 60000UL);                           // nessuno stato mai ricevuto
  CHECK(!ctrlDown());
  CHECK(iconAtPhase(0) == iconAtPhase(1));        // fiamma fissa, come prima
}

// Cambio di stagione con la temperatura dentro la banda di isteresi: la
// richiesta della stagione vecchia non deve passare a quella nuova.
TEST(cambio_stagione_non_eredita_la_richiesta) {
  boot();                                        // setpoint 21.0, inverno
  mqtt.inject(topic("mode_cmd").c_str(), "cool");
  setTemp(21.5f);                                // estate, 21.5 > 21.3: raffresca
  CHECK(callForHeat);
  setTemp(21.1f);                                // dentro la banda: continua a raffrescare
  CHECK(callForHeat);
  mqtt.inject(topic("mode_cmd").c_str(), "heat");  // inverno con 21.1 > setpoint
  setTemp(21.1f);
  CHECK(!heatingRequest());                      // NON deve chiedere calore
  CHECK_EQ_STR(last("heating"), "OFF");
  setTemp(19.0f);                                // il riscaldamento funziona normalmente
  CHECK(heatingRequest());
  setTemp(20.9f);                                // ora in banda: continua a scaldare
  CHECK(heatingRequest());
  mqtt.inject(topic("season_cmd").c_str(), "summer");   // estate con 20.9 < setpoint
  setTemp(20.9f);
  CHECK(!callForHeat);                           // niente raffrescamento fantasma
  CHECK_EQ_STR(last("action"), "idle");
}

// Caso peggiore per il buffer di /stato.json: SSID di 32 caratteri di
// controllo (6 byte ciascuno dopo l'escape), server e zona al massimo.
TEST(stato_json_valido_nel_caso_peggiore) {
  WiFi.ssid = std::string(32, '\x01');
  g_millis = 1000;
  std::string srv(63, '"');
  LittleFS.files["/net.json"] = std::string("{\"server\":\"") + std::string(63, 'x') +
      "\",\"zona\":\"" + std::string(23, 'Z') + "\",\"offset\":\"-10\"}";
  setup(); loop();
  strlcpy(cfg.server, srv.c_str(), sizeof(cfg.server));   // 63 virgolette: 126 byte
  strlcpy(resetReason, "Hardware Watchdog Reset 1234567", sizeof(resetReason));
  mqtt.inject("riscaldamento/centralina/availability", "offline");
  mqtt.inject(("riscaldamento/" + std::string(23, 'Z') + "/state").c_str(), "ON");
  g_millis = 4000000000UL;
  JsonDocument d;
  std::string body = wm.server->get("/stato.json").body;
  CHECK(deserializeJson(d, body) == DeserializationError::Ok);
  CHECK(d["ssid"].as<std::string>().size() == 32);
  CHECK(!d["log_totale"].isNull());               // ultimo campo presente: non troncato
  printf("    (stato.json nel caso peggiore: %zu byte)\n", body.size());
}

// Sotto il minimo (12) la manopola spegne; in su riaccende a 12.
TEST(manopola_sotto_il_minimo_spegne_e_riaccende) {
  boot();
  callHeat();
  CHECK_EQ_STR(last("heating"), "ON");
  encSteps = -1; loop();                          // primo scatto: mostra il setpoint
  encSteps = -40; loop();                         // giro veloce: si ferma a 12, non spegne
  CHECK(fabsf(st.setpoint - 12.0f) < 0.01f);
  CHECK(st.enabled);
  encSteps = -1; loop();                          // uno scatto in più: OFF
  CHECK(!st.enabled);
  CHECK_EQ_STR(last("mode"), "off");
  CHECK_EQ_STR(last("heating"), "OFF");
  CHECK(logHas("Spento da manopola"));
  RUN_FOR(RENDER_PERIOD_MS * 2);
  CHECK(display.frame.find("OFF") != std::string::npos);
  encSteps = -3; loop();                          // in giù resta spento
  CHECK(!st.enabled);
  encSteps = 1; loop();                           // in su: acceso a 12
  CHECK(st.enabled);
  CHECK(fabsf(st.setpoint - 12.0f) < 0.01f);
  CHECK_EQ_STR(last("mode"), "heat");
  CHECK(logHas("Acceso da manopola"));
  encSteps = 2; loop();
  CHECK(fabsf(st.setpoint - 13.0f) < 0.01f);
}

TEST(spento_da_manopola_resta_spento_dopo_riavvio) {
  boot();
  encSteps = -1; loop();
  encSteps = -40; loop();
  encSteps = -1; loop();
  CHECK(!st.enabled);
  RUN_FOR(STATE_SAVE_DELAY_MS + 1000);
  CHECK(logHas("Stato salvato"));
  setup(); loop();                                // riavvio
  CHECK(!st.enabled);
  CHECK_EQ_STR(mqtt.retained[topic("mode")], "off");
}

TEST(isteresi_regolabile_dal_portale) {
  boot();
  pHyst->setValueForTest("0,5");
  onPortalSave();
  CHECK(fabsf(hystC - 0.5f) < 0.001f);
  CHECK(LittleFS.files["/net.json"].find("\"isteresi\":\"0.5\"") != std::string::npos);
  setTemp(20.6f); CHECK(!heatingRequest());       // setpoint 21: 20.6 è dentro ±0.5
  setTemp(20.4f); CHECK(heatingRequest());        // sotto 20.5: accende
  setTemp(21.4f); CHECK(heatingRequest());        // dentro la banda: resta acceso
  setTemp(21.6f); CHECK(!heatingRequest());       // sopra 21.5: spegne
  JSON_DOC(doc, 1024);
  CHECK(!deserializeJson(doc, wm.server->get("/stato.json").body));
  CHECK_EQ_STR(doc["isteresi"].as<const char*>(), "0.5");
}

TEST(isteresi_fuori_limite_o_non_valida) {
  boot();
  CHECK(fabsf(hystC - 0.3f) < 0.001f);            // di serie
  pHyst->setValueForTest("5");   onPortalSave(); CHECK(fabsf(hystC - 1.0f) < 0.001f);
  pHyst->setValueForTest("0");   onPortalSave(); CHECK(fabsf(hystC - 0.1f) < 0.001f);
  pHyst->setValueForTest("abc"); onPortalSave(); CHECK(fabsf(hystC - 0.3f) < 0.001f);
}

int main() { return runAll("termostato"); }
