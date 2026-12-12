---
name: compila-firmware
description: Compila i firmware ESP8266 del termostato e della centralina con arduino-cli (stesse impostazioni di Arduino IDE indicate nel README) ed esporta i .bin per l'OTA. Usala per verificare che i .ino compilino davvero, controllare RAM/flash usate o preparare un aggiornamento.
---

# Compilare i firmware

Scheda **NodeMCU 1.0**, flash **4MB (FS:2MB OTA:~1019KB)**, core ESP8266 **3.1.x**.
Non cambiare la dimensione del filesystem: si perderebbe la configurazione salvata.

## Preparazione (una volta)

```bash
arduino-cli config add board_manager.additional_urls https://arduino.esp8266.com/stable/package_esp8266com_index.json
arduino-cli core update-index
arduino-cli core install esp8266:esp8266@3.1.2
arduino-cli lib install "WiFiManager@2.0.17" "PubSubClient@2.8" "ArduinoJson@7.4.3" \
  "Adafruit SSD1306@2.5.18" "Adafruit GFX Library@2.0.1" "OneWire@2.3.8" "DallasTemperature@4.1.0"
```

**Mac Apple Silicon:** il toolchain ESP8266 per macOS è solo x86_64. Senza
Rosetta l'errore è `bad CPU type in executable`. Si installa con
`softwareupdate --install-rosetta --agree-to-license` (chiedi prima all'utente:
è una modifica di sistema). In alternativa compila la GitHub Action
`.github/workflows/firmware.yml`, che gira su Linux.

## Compilare

```bash
FQBN=esp8266:esp8266:nodemcuv2:eesz=4M2M
arduino-cli compile --fqbn $FQBN --warnings all --export-binaries centralina_termostati_4rele
arduino-cli compile --fqbn $FQBN --warnings all --export-binaries sketch_termiostati_mqtt_per_homeassistant_V1
```

I `.bin` finiscono in `<sketch>/build/esp8266.esp8266.nodemcuv2/` (ignorati da git).

## Cosa controllare nell'output

- Nessun warning nei `.ino` (quelli delle librerie si possono ignorare).
- RAM globale: sotto ~60% resta margine per heap, WiFi e TLS futuri.
- Sketch sotto ~1 MB, altrimenti l'OTA non ci sta più.
- Se cambi `FW_VERSION`, aggiornalo nel commento di versione in testa al file.

## Caricare via OTA

Vedi README, sezione *Aggiornamento OTA* (`termostato-<zona>`, `centralina-risc`,
oppure `espota.py -i <IP> -a <password> -f <file>.bin`). Non lanciare un
caricamento OTA senza conferma esplicita dell'utente: la centralina spegne tutti
i relè durante l'aggiornamento.
