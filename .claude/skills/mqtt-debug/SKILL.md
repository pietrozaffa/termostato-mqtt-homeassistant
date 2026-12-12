---
name: mqtt-debug
description: Osserva e simula il traffico MQTT di termostati e centralina con mosquitto_sub/mosquitto_pub per diagnosticare zone che non si accendono, termostati offline, riavvii o stati incoerenti in Home Assistant.
---

# Debug MQTT

Richiede `mosquitto_sub`/`mosquitto_pub` (`brew install mosquitto`). Chiedi
all'utente host, utente e password del broker: non scriverli in file della repo.

```bash
B="-h <broker> -u <utente> -P <password>"
```

## Osservare
```bash
mosquitto_sub $B -v -t 'termostato/#' -t 'riscaldamento/#'      # tutto
mosquitto_sub $B -v -t 'termostato/+/heating' -t 'riscaldamento/+/state'
mosquitto_sub $B -v -t '+/+/info'                               # diagnostica JSON
```

Nel JSON `info` guarda `reset` (motivo dell'ultimo riavvio), `rssi` (sotto
−80 dBm il WiFi è debole), `heap`, `uptime_s`.

## Diagnosi tipiche
| Sintomo | Controlla |
|---|---|
| Zona non si accende | `termostato/<Zona>/season` = `winter`? `heating` = `ON`? Nome zona identico (maiuscole!) tra termostato e centralina? Sono passati i 2 min di OFF minimo? |
| Zona si spegne da sola | `availability` del termostato `offline`? `heating` non arriva da 15 min? |
| Termostato "dimenticato" | `availability` retained `offline` rimasto da un vecchio dispositivo: cancellalo (sotto) |
| Riavvii | campo `reset` in `info`: `Hardware Watchdog`/`Exception` = software, `Power On` = alimentazione |

## Simulare (solo con conferma dell'utente: accende davvero il riscaldamento)
```bash
mosquitto_pub $B -r -t 'termostato/Sala/season'  -m winter
mosquitto_pub $B -r -t 'termostato/Sala/heating' -m ON
mosquitto_pub $B    -t 'termostato/Sala/setpoint_cmd' -m 21.5
mosquitto_pub $B -r -t 'termostato/Vecchia/availability' -n   # cancella un retained
```
