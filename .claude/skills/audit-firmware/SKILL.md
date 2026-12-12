---
name: audit-firmware
description: Checklist di revisione per modifiche ai firmware del termostato e della centralina relè: sicurezza dei relè, affidabilità WiFi/MQTT, flash, contratto dei topic MQTT e coerenza col README. Usala prima di un commit o di una PR che tocca i .ino o la configurazione Home Assistant.
---

# Audit dei firmware

Esegui prima `make -C test/host test` (skill `test-firmware`). Poi controlla
ogni punto: per ognuno cita file e riga, non un'impressione.

## Sicurezza riscaldamento (centralina)
- Relè **active-LOW**: in `setup()` `digitalWrite(HIGH)` **prima** di `pinMode(OUTPUT)`.
- Qualsiasi percorso d'errore porta i relè a OFF: OTA (IDE e portale), reset di
  fabbrica, riavvio programmato, `season=summer`, `availability=offline`,
  timeout `SAFETY_MS` senza comandi.
- Tempi minimi ON/OFF rispettati in `applyLogic()`; le eccezioni (estate,
  tutto-OFF, OTA) spengono soltanto, non accendono mai.
- Nessun `delay()` in codice chiamato dal callback MQTT.

## Termostato
- `heating` = richiesta di **riscaldamento**: `ON` solo con `enabled && winter`.
- Sensore guasto (−127, 85, fuori range per `SENSOR_BAD_LIMIT` letture) → `heating=OFF`.
- `heating` ripubblicato più spesso del timeout della centralina (10 s contro 15 min).

## Rete e flash
- Mai `WiFi.disconnect()` (cancella le credenziali sull'ESP8266); usare `WiFi.reconnect()`.
- `WiFi.persistent(true)` solo mentre il portale è aperto.
- Scritture su LittleFS solo con `writeJsonAtomic()` e mai a ogni loop.
- Tempi sempre come `millis() - t >= X` (corretto anche al rollover di 49 giorni).
- Ogni JSON costruito con `snprintf` deve restare valido con qualunque valore
  accettato dal portale (virgole, caratteri speciali nelle zone).
- Buffer: `strlcpy`/`snprintf` con `sizeof`, payload MQTT troncati in modo sicuro.

## Compilazione Arduino
- I test host includono il `.ino` come C++ normale e **non** vedono i prototipi
  che l'IDE Arduino genera da solo: dopo i test compila davvero (skill
  `compila-firmware`).
- Ogni `enum`/`struct` usato come parametro o ritorno di una funzione va
  definito **prima della prima funzione** dello sketch.

## Portale web, stato e log
- Le pagine stanno sul server di WiFiManager (`addWebRoutes`): un solo
  server web su porta 80, mai un secondo `ESP8266WebServer`.
- Nel log niente password né credenziali; testo da MQTT solo troncato.
- JSON di stato sempre con `JsonW` (escape automatico); pagine HTML che
  mostrano dati solo via `textContent`, mai `innerHTML`.
- Eventi che si ripetono (heating ogni 10 s, tentativi MQTT) non devono
  riempire il log: si registrano solo i cambi.

## Contratto MQTT
- Topic e payload coincidono con le tabelle *Protocollo MQTT* del README e con
  `homeassistant/*.yaml`. Se cambi un topic, aggiorna tutti e tre.
- Stati pubblicati `retained`, LWT `offline` retained.

## Esito
Riporta: cosa hai verificato, i problemi trovati (gravità, file:riga, scenario
concreto), cosa non hai potuto verificare (es. compilazione senza toolchain,
comportamento elettrico). Ogni problema corretto deve avere un test.
