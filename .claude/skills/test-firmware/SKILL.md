---
name: test-firmware
description: Esegue e amplia i test "host" dei due firmware (termostato e centralina) che girano sul PC senza schede. Usala dopo ogni modifica a un .ino, per verificare isteresi, tempi minimi dei relè, MQTT, flash e pulsanti, o quando bisogna aggiungere un test per un bug.
---

# Test host dei firmware

I test compilano i `.ino` **veri** sul PC contro i mock in `test/host/mocks/`
(GPIO, WiFi, MQTT, LittleFS, OLED, DS18B20, OTA, WiFiManager). Il tempo è
finto: `millis()` legge `g_millis`, `delay()` lo fa avanzare.

## Eseguire

```bash
make -C test/host test
```

Serve solo un compilatore C++17. ArduinoJson (header-only) viene preso da
`~/Documents/Arduino/libraries` o scaricato in `test/host/build/`.
Sono compilati con AddressSanitizer/UBSan: un accesso fuori buffer fa fallire il test.

## Come sono fatti

- `test/host/harness.h` — `TEST(nome)`, `CHECK`, `CHECK_EQ_STR`, `RUN_FOR(ms)`.
  Ogni test gira in un processo figlio (fork): globali e `static` ripartono da
  zero, come dopo un riavvio.
- `test_centralina.cpp` / `test_termostato.cpp` — `#include` del `.ino`, quindi
  i test vedono tutte le variabili e funzioni del firmware.
- Helper utili: `boot()` (avvio configurato con MQTT connesso),
  `mqtt.inject(topic, payload)` (messaggio dal broker), `mqtt.last(topic)`,
  `mqtt.retained[topic]`, `g_pinIn[pin] = LOW` (pulsante premuto),
  `g_pinOut[pin]` (livello relè, active-LOW), `setTemp(t)` (una lettura DS18B20),
  `display.frame` (testo dell'ultimo frame OLED), `display.px(x,y)` e
  `display.bounds()` (pixel veri: la GFX Adafruit è compilata sul PC),
  `display.on` (pannello acceso), `ESP.restarts`, `wm.resets`,
  `wm.server->get("/stato.json")` (chiama una pagina del portale web),
  `logHas("testo")` (cerca nel log eventi), `WiFi.st = WL_DISCONNECTED`.
- `PiZaffLog.h` (log e scrittore JSON) è copiato identico nelle due cartelle
  degli sketch: `make test` fallisce se le copie sono diverse.

## Regole

1. Ogni bug corretto ha un test che fallisce **prima** della correzione.
2. Usa le costanti del firmware (`MIN_ON_MS`, `SAFETY_MS`...) non numeri copiati.
3. I mock non hanno `WiFi.disconnect()` di proposito: sull'ESP8266 cancella le
   credenziali. Se il firmware lo usa, la compilazione dei test fallisce: è voluto.
4. Se aggiungi un'API hardware al firmware, aggiungi il minimo indispensabile al
   mock corrispondente.
5. I test host non sostituiscono la compilazione vera: dopo, usa la skill
   `compila-firmware`.
