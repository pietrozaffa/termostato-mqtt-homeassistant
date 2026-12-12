// Mini framework di test: ogni TEST gira in un processo figlio (fork), così
// variabili globali e "static" dentro le funzioni del firmware ripartono da
// zero a ogni test, come dopo un riavvio vero.
#pragma once

#include "Arduino.h"
#include "ESP8266WiFi.h"
#include "LittleFS.h"
#include "ArduinoOTA.h"
#include "Wire.h"
#include "DallasTemperature.h"
#include "ESP8266mDNS.h"
#include <sys/wait.h>
#include <unistd.h>

// ---- definizioni dei globali dei mock ----
uint32_t g_millis = 0;
int g_pinIn[17]  = { 1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1 };
int g_pinOut[17] = { -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1 };
int g_pinMode[17] = { 0 };
float g_sensorRaw = 20.0f;
SerialMock Serial;
EspMock ESP;
WiFiMock WiFi;
FSMock LittleFS;
FSMock SPIFFS;
ArduinoOTAMock ArduinoOTA;
TwoWireMock Wire;
MDNSMock MDNS;

struct TestCase { const char* name; void (*fn)(); };
static std::vector<TestCase>& registry() { static std::vector<TestCase> r; return r; }
struct Registrar { Registrar(const char* n, void (*f)()) { registry().push_back({ n, f }); } };

#define TEST(name)                                       \
  static void name();                                    \
  static Registrar reg_##name(#name, name);              \
  static void name()

static int g_fails = 0;
#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "    FALLITO %s:%d: %s\n", __FILE__, __LINE__, #cond); g_fails++; } } while (0)
#define CHECK_EQ_STR(a, b) do { std::string _a = (a), _b = (b); if (_a != _b) { \
    fprintf(stderr, "    FALLITO %s:%d: %s == \"%s\", atteso \"%s\"\n", __FILE__, __LINE__, #a, _a.c_str(), _b.c_str()); \
    g_fails++; } } while (0)

// Fa girare loop() fino a far avanzare il tempo di "ms" (loop() fa già delay()).
#define RUN_FOR(ms) do { uint32_t _end = g_millis + (uint32_t)(ms); \
    while ((int32_t)(g_millis - _end) < 0) loop(); } while (0)

static int runAll(const char* suite) {
  int failed = 0, n = 0;
  printf("== %s\n", suite);
  for (auto& t : registry()) {
    n++;
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) { t.fn(); fflush(stderr); _exit(g_fails ? 1 : 0); }
    int status = 0;
    waitpid(pid, &status, 0);
    bool ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
    if (!ok) failed++;
    printf("  [%s] %s%s\n", ok ? " OK " : "FAIL", t.name,
           WIFSIGNALED(status) ? " (crash)" : "");
  }
  printf("%d test, %d falliti\n", n, failed);
  return failed ? 1 : 0;
}
