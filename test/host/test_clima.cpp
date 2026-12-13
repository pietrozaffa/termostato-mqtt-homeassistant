// Test della centralina serrande clima (canalizzato), compilando il firmware
// vero (.ino) contro i mock dell'hardware.
#include "Arduino.h"
#include "harness.h"
static int g_hour = 12;
#define PZ_LOCAL_HOUR() g_hour
#include "../../centralina_serrande_clima/centralina_serrande_clima.ino"

static bool relayIsOn(int r) { return g_pinOut[RELAY_PINS[r]] == LOW; }
static bool machine() { return relayIsOn(3); }

static const char* NET_JSON =
  "{\"server\":\"broker\",\"port\":\"1883\",\"user\":\"u\",\"pass\":\"p\",\"ota_pass\":\"ota\","
  "\"z1\":\"Sala\",\"z2\":\"CameraGrande\",\"z3\":\"CameraPiccola\",\"z4\":\"Studio\"}";

static void boot(const char* net = NET_JSON) {
  g_millis = 1000;
  LittleFS.files["/net.json"] = net;
  setup();
  loop();
}
static void pastBootLockout() { RUN_FOR(MACHINE_MIN_OFF_MS + 1000); }

static std::string logText() {
  char* b = (char*)malloc(PZ_LOG_DUMP_SIZE);
  logDump(b, PZ_LOG_DUMP_SIZE);
  std::string s(b);
  free(b);
  return s;
}
static bool logHas(const char* t) { return logText().find(t) != std::string::npos; }

TEST(avvio_tutto_chiuso_macchina_ferma) {
  boot();
  for (int i = 0; i < 4; i++) CHECK(!relayIsOn(i));
  CHECK(machineMode());
  CHECK(mqtt.subs.size() == 10);                 // 3 zone x 3 topic + cmd
  CHECK_EQ_STR(mqtt.retained["clima/centralina/availability"], "online");
  CHECK_EQ_STR(mqtt.retained["clima/macchina/state"], "OFF");
  CHECK_EQ_STR(mqtt.retained["clima/Sala/state"], "OFF");
  CHECK(mqtt.retained.count("clima/Studio/state") == 0);
}

TEST(cooling_apre_la_serranda_poi_avvia_la_macchina) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  loop();
  CHECK(relayIsOn(0));
  CHECK(!machine());                             // aspetta la corsa della serranda
  RUN_FOR(DAMPER_TRAVEL_MS + 1000);
  CHECK(machine());
  CHECK_EQ_STR(mqtt.retained["clima/macchina/state"], "ON");
  CHECK_EQ_STR(mqtt.retained["clima/Sala/state"], "ON");
}

TEST(qualsiasi_zona_accende_la_macchina) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/CameraPiccola/action", "cooling");
  RUN_FOR(DAMPER_TRAVEL_MS + 1000);
  CHECK(relayIsOn(2) && machine());
  CHECK(!relayIsOn(0) && !relayIsOn(1));
}

TEST(idle_heating_off_chiudono) {
  boot();
  pastBootLockout();
  const char* vals[] = { "idle", "heating", "off" };
  for (auto v : vals) {
    mqtt.inject("termostato/Sala/action", v);
    loop();
    CHECK(!relayIsOn(0));
    CHECK(!machine());
  }
}

TEST(ultima_zona_finita_macchina_ferma_subito_serranda_dopo_post_ventilazione) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(MIN_ON_MS + 1000);
  CHECK(machine());
  mqtt.inject("termostato/Sala/action", "idle");
  loop();
  CHECK(!machine());                             // macchina ferma subito
  CHECK(relayIsOn(0));                           // serranda ancora aperta
  RUN_FOR(POST_VENT_MS + 1000);
  CHECK(!relayIsOn(0));
}

TEST(serranda_si_chiude_subito_se_un_altra_resta_aperta) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  mqtt.inject("termostato/CameraGrande/action", "cooling");
  RUN_FOR(MIN_ON_MS + 1000);
  CHECK(relayIsOn(0) && relayIsOn(1) && machine());
  mqtt.inject("termostato/Sala/action", "idle");
  loop();
  CHECK(!relayIsOn(0));
  CHECK(relayIsOn(1) && machine());
}

TEST(macchina_mai_accesa_con_tutte_le_serrande_chiuse) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Sala/action", "idle");
  mqtt.inject("termostato/CameraGrande/action", "cooling");   // la sua serranda: 2 min chiusa
  for (int k = 0; k < 4000; k++) {
    loop();
    if (machine()) CHECK(relayIsOn(0) || relayIsOn(1) || relayIsOn(2));
  }
}

TEST(macchina_pausa_minima_3_minuti) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Sala/action", "idle");
  loop();
  CHECK(!machine());
  mqtt.inject("termostato/CameraGrande/action", "cooling");
  RUN_FOR(DAMPER_TRAVEL_MS + 1000);
  CHECK(relayIsOn(1));                           // serranda aperta e pronta...
  CHECK(!machine());                             // ...ma la macchina è ferma da poco
  RUN_FOR(MACHINE_MIN_OFF_MS - DAMPER_TRAVEL_MS - 6000);
  CHECK(!machine());
  RUN_FOR(10000);
  CHECK(machine());
}

TEST(termostato_offline_chiude) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(MIN_ON_MS + 1000);
  mqtt.inject("termostato/Sala/availability", "offline");
  loop();
  CHECK(!machine());
  RUN_FOR(POST_VENT_MS + 1000);
  CHECK(!relayIsOn(0));
  CHECK(logHas("Sala: serranda CHIUSA (termostato offline)"));
}

TEST(override_da_home_assistant) {
  boot();
  pastBootLockout();
  mqtt.inject("clima/CameraGrande/set", "ON");
  RUN_FOR(DAMPER_TRAVEL_MS + 1000);
  CHECK(relayIsOn(1) && machine());
}

TEST(nessun_comando_da_15_min_chiude) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(SAFETY_MS + POST_VENT_MS + 5000);
  CHECK(!machine() && !relayIsOn(0));
}

TEST(aggiornamento_ferma_tutto) {
  boot();
  pastBootLockout();
  mqtt.inject("termostato/Sala/action", "cooling");
  RUN_FOR(DAMPER_TRAVEL_MS + 1000);
  CHECK(machine());
  wm.preOtaCb();
  CHECK(!machine() && !relayIsOn(0));
}

TEST(rele_4_come_quarta_serranda_dal_portale) {
  boot();
  wm.param("macchina")->setValueForTest("0");
  wm.saveParamsCb();
  JsonDocument d;
  CHECK(deserializeJson(d, LittleFS.files["/net.json"]) == DeserializationError::Ok);
  CHECK_EQ_STR(d["macchina"].as<const char*>(), "0");
}

TEST(rele_4_come_quarta_serranda) {
  std::string net = NET_JSON;
  net.insert(net.size() - 1, ",\"macchina\":\"0\"");
  boot(net.c_str());
  CHECK(!machineMode());
  CHECK(nz() == 4);
  pastBootLockout();
  mqtt.inject("termostato/Studio/action", "cooling");
  loop();
  CHECK(relayIsOn(3));
  CHECK_EQ_STR(mqtt.retained["clima/Studio/state"], "ON");
  CHECK(mqtt.retained.count("clima/macchina/state") == 0);
}

TEST(antibloccaggio_serrande_ferme_non_avvia_la_macchina) {
  boot();
  g_millis += 7 * DAY_MS;
  loop();
  CHECK(relayIsOn(0));
  CHECK(!machine());
  RUN_FOR(EXERCISE_MS + 1000);
  CHECK(!relayIsOn(0));
  RUN_FOR(4 * (EXERCISE_MS + 5000));
  CHECK(!relayIsOn(3));                          // il relè 4 (macchina) non va in antibloccaggio
  CHECK(logHas("CameraPiccola: serranda APERTA (antibloccaggio)"));
}

TEST(stato_json_valido) {
  boot();
  JsonDocument d;
  CHECK(deserializeJson(d, wm.server->get("/stato.json").body) == DeserializationError::Ok);
  CHECK(d["zone"].size() == 3);
  CHECK(d["macchina"].as<bool>() == false);
  JsonDocument i;
  CHECK(deserializeJson(i, mqtt.retained["clima/centralina/info"]) == DeserializationError::Ok);
  CHECK(i["zones"].size() == 3);
}

int main() { return runAll("clima"); }
