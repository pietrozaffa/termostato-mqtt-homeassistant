# PiZaff Termostati MQTT — termostato da stanza + centralina 4 relè

Sistema di termostati smart **fai-da-te** per Home Assistant, su ESP8266,
senza cloud e senza abbonamenti: ogni stanza ha un termostato con sensore di
temperatura ed encoder, che parla via **MQTT** con una centralina che accende
i relè del riscaldamento.

- **Termostato da stanza** — legge la temperatura (DS18B20), mostra tutto su
  un piccolo OLED, si regola con un encoder rotativo, pubblica/riceve stato e
  comandi via MQTT. **Un solo firmware per tutte le stanze**: la zona si
  sceglie dal portale web.
- **Centralina 4 relè** — un unico ESP8266 che pilota fisicamente il
  riscaldamento di 4 zone (relè), leggendo via MQTT cosa chiede ciascun
  termostato. Gestisce anche 4 pulsanti locali per comando manuale.

Nessun server proprio da mantenere: basta un broker MQTT qualunque (es.
**Mosquitto** dentro Home Assistant) e la rete WiFi di casa.

Entrambi i firmware si aggiornano **via OTA** (da Arduino IDE o caricando il
`.bin` dal portale web).

---

## Contenuto del repository

| Percorso | Cosa contiene |
|---|---|
| `sketch_termiostati_mqtt_per_homeassistant_V1/` | Firmware del termostato da stanza (ESP8266 + DS18B20 + OLED + encoder) |
| `centralina_riscaldamento/` | Firmware della centralina (ESP8266 + 4 relè + 4 pulsanti) |
| `centralina_raffrescamento/` | Firmware della centralina estiva per il canalizzato: 3 serrande + consenso macchina (stessa scheda) |
| `homeassistant/` | Esempi di configurazione Home Assistant |
| `test/host/` | Test della logica dei firmware che girano sul PC (`make -C test/host test`) |
| `images/` | Foto della realizzazione |
| `termostato v1 v13.3mf` | Case del termostato pronto per la stampa 3D (progetto slicer) |

---

## Architettura

```
┌─────────────────────┐        MQTT        ┌──────────────────────┐
│  Termostato Bagno    │ ───publish/sub───▶ │                      │
│  Termostato Sala     │ ───publish/sub───▶ │   Broker MQTT         │
│  Termostato Camera.. │ ───publish/sub───▶ │  (es. Mosquitto/HA)   │
│  Termostato Camera.. │ ───publish/sub───▶ │                      │
└─────────────────────┘                    └──────────┬───────────┘
                                                        │ publish/sub
                                                        ▼
                                            ┌──────────────────────┐
                                            │  Centralina 4 relè    │
                                            │  (accende il vero     │
                                            │   riscaldamento)      │
                                            └──────────────────────┘
```

Ogni termostato **non pilota nessun relè**: decide solo se "vorrebbe"
riscaldamento acceso e lo pubblica su MQTT. È la centralina a decidere se e
quando accendere fisicamente ciascuna zona, con le sue regole di sicurezza
(tempi minimi, spegnimento di emergenza, timeout).

Home Assistant si collega allo stesso broker MQTT e vede/comanda tutto:
è il punto in cui imposti orari, automazioni, presenza, ecc. — i due firmware
si limitano a eseguire.

Qualunque cosa pubblichi `termostato/<Zona>/heating` e `.../season` nel
formato giusto può sostituire un termostato ESP: per esempio uno **Shelly
Wall Display** tramite un'automazione di Home Assistant
(vedi `homeassistant/sala_x2i_bridge.yaml`).

---

## Hardware

### Termostato da stanza
- **NodeMCU ESP8266**
- Sensore di temperatura **DS18B20** (OneWire) + resistenza pull-up 4.7 kΩ tra DQ e VCC
- Display **OLED 128×32 SSD1306** (I²C)
- **Encoder rotativo** con pulsante (setpoint, stagione, portale)

```
Wire.begin(12,14):  SDA = D6 (GPIO12)   SCL = D5 (GPIO14)   [OLED]
PIN_ONEWIRE = D0 (GPIO16)                                   [DS18B20, DQ]
PIN_ENC_CLK = D1 (GPIO5)     (interrupt)
PIN_ENC_DT  = D2 (GPIO4)     (interrupt)
PIN_ENC_SW  = D7 (GPIO13)
PIN_FLASH   = GPIO0 (FLASH)  tenuto premuto 5 s = reset di fabbrica
```

> Il DS18B20 vicino all'ESP8266 legge qualche grado in più per il calore
> della scheda: per questo esiste la **correzione sensore** nel portale
> (default −2.5 °C). Meglio ancora: sensore su un cavetto, lontano dall'ESP.

### Centralina 4 relè
- **NodeMCU ESP8266**
- Modulo relè **4 canali, active-LOW** (IN1..IN4 a livello logico invertito)
- 4 pulsanti (uno per zona), verso GND, pull-up interno

```
Zona (default)  Relè (uscita)     Pulsante (ingresso)
Bagno           D0 (GPIO16)       D6 (GPIO12)
CameraPiccola   D1 (GPIO5)        D7 (GPIO13)
Sala            D2 (GPIO4)        D3 (GPIO0)   ⚠️ vedi nota sotto
CameraGrande    D5 (GPIO14)       D4 (GPIO2)   ⚠️ vedi nota sotto
```

> **Nota GPIO0 (pulsante Sala):** se è premuto mentre la centralina si
> accende, l'ESP8266 entra in modalità programmazione e non parte.
> **Nota GPIO2 (pulsante CameraGrande):** deve restare alto al boot; un
> pulsante con pull-up interno (come qui) va benissimo.

### Consigli di alimentazione (stabilità)
Riavvii casuali "ogni tot giorni" spesso sono elettrici, non software:
- alimentatore 5 V decente (≥1 A), non una porta USB qualsiasi;
- modulo relè con **JD-VCC separato** (togli il jumper, 5 V alle bobine,
  3.3 V alla logica degli optoisolatori) così l'uscita a 3.3 V dell'ESP
  spegne davvero il relè;
- **snubber RC / varistore** sui carichi induttivi a 230 V (valvole di zona,
  contattori): i disturbi allo stacco resettano l'ESP.

Il campo `reset` nel topic `.../info` dice il motivo dell'ultimo riavvio
(`Power On`, `Software/System restart`, `Hardware Watchdog`, `Exception`…).

---

## Compilazione e primo flash (via USB, una sola volta)

Progetti **Arduino IDE** (o arduino-cli) per **ESP8266**, core **3.1.x**.

Impostazioni scheda (Strumenti):
- **Scheda:** *NodeMCU 1.0 (ESP-12E Module)*
- **Flash Size:** **4MB (FS:2MB OTA:~1019KB)** — usa sempre questa: se cambi
  la dimensione del filesystem la configurazione salvata viene persa.

Librerie (Library Manager):
- `WiFiManager` (tzapu) **2.0.x**
- `PubSubClient` (Nick O'Leary)
- `ArduinoJson` (Benoit Blanchon, v6 o v7)
- Solo per il termostato: `Adafruit SSD1306`, `Adafruit GFX Library`, `OneWire`, `DallasTemperature`

`LittleFS` e `ArduinoOTA` sono già inclusi nel core ESP8266.

Il **primo** caricamento del firmware v2 va fatto via USB. Da lì in poi si
aggiorna via rete (vedi *Aggiornamento OTA*).

> **Aggiornando da v1:** al primo avvio il firmware converte la memoria da
> SPIFFS a LittleFS e **recupera da solo** WiFi e credenziali MQTT. Sul
> termostato si apre il portale per chiedere la **zona** (in v1 era scritta
> nel codice): è l'unica cosa da reinserire.

---

## Portale web, stato e log

Dalla versione 2.1 ogni dispositivo ha il suo portale **sempre raggiungibile
dalla rete di casa**, senza fermarlo:

- `http://<IP>` (l'IP che gli dà il router), oppure
- `http://termostato-<zona>.local` / `http://centralina-risc.local`
  (il nome `.local` funziona solo se PC e dispositivo sono nella stessa
  rete/VLAN o se il router inoltra l'mDNS; l'IP funziona sempre se il
  firewall lascia passare la porta 80).

La **home** mostra un riquadro di stato (temperatura, setpoint e richiesta
per il termostato; stato delle 4 zone per la centralina) e il menu di
configurazione. Il pulsante **Stato e log** apre la pagina completa
(`/stato`), che si aggiorna da sola ogni pochi secondi:

- **Termostato:** temperatura corretta e lettura grezza del sensore,
  setpoint, modo, stagione, richiesta, comando inviato alla centralina,
  stato del sensore, WiFi (rete e segnale), MQTT, IP, tempo dall'avvio,
  motivo dell'ultimo riavvio, firmware, memoria libera.
- **Centralina:** per ogni zona relè, richiesta (con i secondi che mancano
  se sta aspettando il tempo minimo), stagione, stato del termostato e
  ultimo comando ricevuto; più WiFi, MQTT, IP, riavvii, firmware.
- **Log eventi** (gli ultimi 40, dal più vecchio al più recente): avvio e
  motivo del riavvio, WiFi e MQTT connessi/persi, comandi ricevuti (anche
  quelli scartati), richiesta calore ON/OFF con temperatura e setpoint,
  letture del sensore scartate e guasti, ogni accensione/spegnimento di relè
  **con il motivo** (richiesta, fine richiesta, estate, termostato offline,
  timeout di sicurezza, pulsante, aggiornamento...), portale, OTA, salvataggi.
  L'ora è quella reale appena il dispositivo la prende da internet (NTP),
  altrimenti il tempo dall'avvio (`+00:12:34`). Il log è in RAM: si azzera a
  ogni riavvio.

Gli stessi dati, per altri programmi: `/stato.json` e `/log` (testo).

> Il portale non ha password: chiunque raggiunga il dispositivo in rete può
> cambiarne la configurazione o caricare un firmware. Tienilo in una
> rete/VLAN dedicata alla domotica, separata da firewall.

### Rete `ESP_Config` (quando il WiFi di casa non c'è)

Si apre da sola al primo avvio (o dopo un reset di fabbrica). Si può
aprire a mano **senza fermare il dispositivo**:
- **Termostato:** tieni premuto il pulsante dell'encoder **8 secondi**;
- **Centralina:** si apre **da sola se il WiFi manca da 5 minuti** (per 5
  minuti, o finché qualcuno è collegato); con i pulsanti montati anche
  tenendo premuti **Bagno + CameraGrande** per **3 secondi**.

Aperta a mano, si chiude da sola dopo 5 minuti.

1. Connettiti alla rete **`ESP_Config-XXXX`** (XXXX = ultime cifre del chip,
   le vedi sul display del termostato), password **`pizaff123`**.
2. Vai su **http://192.168.4.1**. Il menu ha solo le voci essenziali:
   - **Configure WiFi** — scegli la rete di casa e la password;
   - **Setup** — impostazioni del dispositivo:
     - *MQTT:* server, porta, utente, password;
     - *Termostato:* zona e correzione sensore (°C);
       *Centralina:* nomi delle 4 zone (uguali a quelli dei termostati);
     - *Aggiornamento OTA:* password OTA;
   - **Update** — carica un nuovo firmware `.bin` dal browser;
   - **Restart** / **Exit**.
3. Salva: il dispositivo si riavvia con la nuova configurazione.

È lo stesso menu del portale sulla rete di casa, comprese le pagine di stato
e log.

Se la password WiFi è sbagliata il portale **resta aperto** e puoi
correggerla. Le credenziali stanno solo nella flash del dispositivo
(`/net.json`), mai nel codice sorgente.

**Zona:** lettere, numeri, `_` e `-` (es. `Sala`, `CameraGrande`). Diventa
parte dei topic MQTT (`termostato/Sala/...`) e del nome di rete
(`termostato-sala`).

**Reset di fabbrica** (cancella WiFi, MQTT e impostazioni):
- **Termostato:** tieni premuto il tasto **FLASH** per 5 secondi;
- **Centralina:** tieni premuti **Bagno + CameraGrande** per 15 secondi
  (senza pulsanti: collega D6 e D4 a GND con due fili, a centralina accesa).

---

## Aggiornamento OTA

Due modi, entrambi senza cavo:

1. **Da Arduino IDE** — imposta una *Password OTA* nel portale. Il
   dispositivo compare tra le porte come `termostato-<zona>` o
   `centralina-risc`: selezionalo e premi *Carica* (chiede la password OTA).
   Se il PC è in un'altra VLAN, l'mDNS non passa: carica indicando l'IP con
   `espota.py -i <IP> -a <password> -f firmware.bin` (lo trovi nel core
   ESP8266, cartella `tools/`). Serve la porta UDP/TCP 8266 aperta verso il
   dispositivo.
2. **Dal portale web** — *Sketch → Esporta binario compilato* in Arduino
   IDE (o scarica il `.bin` dalla build su GitHub), apri `http://<IP>` del
   dispositivo e usa **Update**.

Durante l'aggiornamento il termostato mostra la barra di avanzamento; la
centralina **spegne tutti i relè** prima di iniziare. Al riavvio tutto
riparte dallo stato salvato.

---

## Uso quotidiano

### Termostato da stanza
- **Ruota l'encoder** → il primo scatto mostra il setpoint (etichetta `SET`),
  i successivi lo cambiano (0.5 °C a scatto, da 12 a 30 °C).
- **Sotto i 12 °C → OFF**: dal minimo, uno scatto in più spegne il
  termostato (display `OFF`, valvola chiusa, `off` anche in Home Assistant).
  Un giro veloce si ferma prima a 12. Girando in su si riaccende a 12 °C.
- **Pressione breve** → schermata info per 8 s: IP, nome `.local`, segnale
  WiFi, MQTT, zona e versione. Un'altra pressione la chiude.
- **Pressione lunga (2–8 s)** sul pulsante encoder → alterna inverno/estate.
- **Pressione 8 s** → apre la rete `ESP_Config`; il display alterna le
  istruzioni e la temperatura (etichetta `CONFIG` = modalità configurazione).
- Il display mostra la temperatura ambiente in grande, il setpoint in piccolo
  a destra (`►21.5`), `OFF` se il termostato è spento e in basso a destra il
  simbolo WiFi e le frecce ⇅ di MQTT (barrati quando la connessione manca). L'icona in alto a
  destra segue il **relè vero** della centralina (`riscaldamento/<Zona>/state`):

  | Icona | Significato |
  |-------|-------------|
  | fiamma vuota | inverno, relè spento (nessuna richiesta) |
  | fiamma piena | riscaldamento acceso |
  | lampeggia piena/vuota | richiesta e relè non coincidono ancora (tempi minimi della centralina) |
  | triangolo che lampeggia | si chiede calore ma la centralina non c'è o non esegue (vedi sotto) |
  | fiocco a righe sottili | estate, nessuna richiesta |
  | fiocco in un dischetto pieno | estate, raffrescamento richiesto |

  L'icona non sparisce mai: è sempre piena o vuota.

  Il triangolo compare, mentre si chiede calore, in uno di questi casi:
  - la centralina è **offline** (LWT dal broker, circa 45 s dopo lo spegnimento);
  - la centralina **tace**: lo stato della zona, che ripubblica ogni 5 s,
    manca da **30 s** (funziona anche se il broker non pubblica l'LWT);
  - la centralina risponde ma il relè resta **spento da 5 minuti** (l'attesa
    normale massima è circa 4 minuti: es. centralina in estate o relè guasto).

  Ogni caso finisce nel log e nella pagina di stato ("Relè in centralina").
  Senza centralina (o con zone dal nome diverso) la fiamma segue solo la
  richiesta del termostato.
- Dopo 1 minuto senza interazioni il display si **attenua**; il numero si
  sposta di qualche pixel ogni 2 minuti (anti burn-in dell'OLED).
- Facoltativo: **spegnimento completo** dopo N minuti senza toccarlo
  (portale → Setup → "Spegni il display dopo minuti", 0 = mai, predefinito).
  Il primo tocco dell'encoder lo riaccende soltanto, senza cambiare nulla;
  resta acceso con sensore guasto o rete `ESP_Config` aperta.

### Centralina
I 4 pulsanti sono **facoltativi**: senza, gli ingressi restano a riposo e
tutto si comanda da termostati, Home Assistant e portale web.
- **Pressione breve** su un pulsante zona → accende/spegne manualmente quella
  zona. Rispetta i tempi minimi ON/OFF e vale finché non arriva il prossimo
  comando del termostato (entro 10 s se è online): è pensata per le zone senza
  termostato o con termostato spento/scollegato.
- **Pressione lunga (≥2s)** su un pulsante qualsiasi → **spegnimento
  immediato di tutte le zone** (sicurezza, ignora l'ON minimo). Non è un
  blocco: se i termostati continuano a chiedere calore, le zone si
  riaccendono dopo l'OFF minimo di 2 minuti. Per fermare tutto a lungo metti i
  termostati in `off` o `summer`.
- Le zone seguono automaticamente i comandi dei termostati via MQTT.

---

## Protocollo MQTT

Ogni termostato pubblica/riceve sotto `termostato/<Zona>/...`:

| Topic | Direzione | Valori | Note |
|---|---|---|---|
| `.../temperature` | termostato → HA | numero (°C) | retained |
| `.../setpoint` | termostato → HA | numero (°C) | retained |
| `.../setpoint_cmd` | HA → termostato | numero (°C), 12–30 | |
| `.../heating` | termostato → **centralina** | `ON` / `OFF` | richiesta di riscaldamento, retained; sempre `OFF` in estate |
| `.../action` | termostato → HA | `heating` / `cooling` / `idle` / `off` | retained |
| `.../mode` | termostato → HA | `off` / `heat` / `cool` | retained |
| `.../mode_cmd` | HA → termostato | `off` / `heat` / `cool` | |
| `.../season` | termostato → **centralina** | `winter` / `summer` | retained |
| `.../season_cmd` | HA → termostato | `winter` / `summer` | |
| `.../sensor` | termostato → HA | `ok` / `error` | retained |
| `.../availability` | termostato → HA + centralina | `online` / `offline` | LWT |
| `.../info` | termostato → HA | JSON (fw, ip, rssi, reset, heap, uptime) | retained, ogni 5 min |

La centralina, per ogni zona, pubblica sotto `riscaldamento/<Zona>/...`:

| Topic | Direzione | Valori | Note |
|---|---|---|---|
| `.../state` | centralina → HA + termostato | `ON` / `OFF` | stato reale del relè, retained (il termostato lo mostra con l'icona) |
| `.../set` | HA → centralina | `ON` / `OFF` | override manuale, valido solo in `winter`; come `heating` va ripetuto entro 15 min, altrimenti la zona si spegne |

Più `riscaldamento/centralina/availability` (`online`/`offline`, LWT) e
`riscaldamento/centralina/info` (JSON diagnostico).

**Comandi:** `termostato/<Zona>/cmd` e `riscaldamento/centralina/cmd`
accettano `restart` (riavvio; la centralina spegne prima i relè). Utile da
un pulsante di Home Assistant:

```yaml
mqtt:
  button:
    - name: "Riavvia centralina riscaldamento"
      command_topic: "riscaldamento/centralina/cmd"
      payload_press: "restart"
```

### Esempio configurazione Home Assistant (per zona)

```yaml
mqtt:
  climate:
    - name: "Termostato Camera Piccola"
      unique_id: termostato_camerapiccola
      modes: ["off", "heat", "cool"]
      current_temperature_topic: "termostato/CameraPiccola/temperature"
      temperature_command_topic: "termostato/CameraPiccola/setpoint_cmd"
      temperature_state_topic: "termostato/CameraPiccola/setpoint"
      mode_command_topic: "termostato/CameraPiccola/mode_cmd"
      mode_state_topic: "termostato/CameraPiccola/mode"
      action_topic: "termostato/CameraPiccola/action"
      availability_topic: "termostato/CameraPiccola/availability"
      min_temp: 12
      max_temp: 30
      temp_step: 0.5
  binary_sensor:
    - name: "Sensore Camera Piccola guasto"
      unique_id: termostato_camerapiccola_sensor
      state_topic: "termostato/CameraPiccola/sensor"
      payload_on: "error"
      payload_off: "ok"
      device_class: problem
```

Ripeti per ciascuna zona cambiando `CameraPiccola` con il nome impostato nel
portale di quel termostato.

---

## Come funziona

### Isteresi e stagione (termostato)

La richiesta diventa vera/falsa con un'**isteresi** attorno al setpoint
(**0.3 °C** di serie, regolabile da 0.1 a 1.0 nel portale → Impostazioni:
con setpoint 21 e 0.3 si accende sotto 20.7 e si spegne sopra 21.3), invertita tra le due stagioni: in `winter` scalda sotto il
setpoint, in `summer` raffresca sopra. Il calcolo è sempre locale sul
termostato: funziona anche se la centralina o il broker sono momentaneamente
irraggiungibili.

Il sensore è considerato guasto dopo **3 letture errate consecutive**
(assente = −127, valore di accensione 85 °C, fuori range): la richiesta va a
`OFF`, il display mostra "Sensore non rilevato" e su MQTT esce
`sensor = error`. Una singola lettura sbagliata viene ignorata.

### Tempi minimi e sfasamento (centralina)

- **ON minimo 3 minuti**, **OFF minimo 2 minuti** per zona (anti-ciclo).
- Accensioni **sfasate di 800 ms** l'una dall'altra.
- **Timeout di sicurezza 15 minuti**: se una zona non riceve un comando
  `heating` aggiornato entro questa finestra, si spegne da sola. Ogni
  termostato ripubblica il proprio stato ogni 10 s.
- **Termostato offline** (LWT `availability = offline`): la zona si spegne
  subito (rispettando il tempo minimo ON), senza aspettare i 15 minuti.
- **In estate (`summer`) il relè della zona è sempre spento**, subito.
- **Antibloccaggio valvole** (dalla 2.2.0): una zona rimasta chiusa per 7
  giorni viene aperta **5 minuti**, tra le 12 e le 14, una zona alla volta,
  così le testine non si incollano durante l'estate. Giorni regolabili nel
  portale → Impostazioni (0 = disattivato). Se nel frattempo arriva una
  richiesta vera, comanda quella. Se le testine hanno il microinterruttore che
  chiama la caldaia, in estate la caldaia dev'essere in modalità solo acqua
  calda (di solito lo è già).
- Pulsanti fisici, MQTT e portale non sono mai bloccanti tra loro.

### Rete e memoria (affidabilità)

- Il WiFi si riconnette da solo; se resta giù a lungo il dispositivo
  ritenta ogni minuto e si riavvia dopo 10 min (termostato) / circa 15 min
  (centralina, che a metà apre per 5 minuti la rete `ESP_Config` per poter
  cambiare WiFi anche senza pulsanti). **Le credenziali non vengono mai
  cancellate** da questi tentativi.
- Se all'accensione il WiFi non c'è (es. router ancora spento dopo un
  blackout) il dispositivo **non** apre il portale: aspetta la rete.
- Configurazione e stato (setpoint, modo) sono in due file separati su
  LittleFS, scritti in modo atomico (file temporaneo + rinomina): un blackout
  durante il salvataggio lascia il file precedente intatto. Lo stato si salva
  solo se cambia davvero, 10 s dopo l'ultima modifica.

---

### Centralina raffrescamento (serrande canalizzato)

Stessa scheda della centralina del riscaldamento (NodeMCU + 4 relè), stessi
termostati, per l'impianto canalizzato d'estate:

| Relè | Funzione |
|---|---|
| 1, 2, 3 | Serrande delle zone 1-3 (ON = apre) |
| 4 | **Consenso macchina** del climatizzatore |

- La serranda di una zona si apre quando il suo termostato pubblica
  `termostato/<Zona>/action = cooling` (estate, temperatura sopra il setpoint
  più l'isteresi); con `idle`, `heating`, `off` o termostato offline si chiude.
- Il **consenso macchina** si chiude quando **una zona qualsiasi** chiede ed è
  aperta da 60 s (tempo di corsa della serranda) e si apre appena nessuna zona
  chiede. Dopo lo stop le serrande restano aperte altri 60 s
  (post-ventilazione): la macchina **non soffia mai con tutto chiuso**.
- Pausa minima della macchina 3 minuti; serrande aperte/chiuse almeno 2 minuti;
  senza comandi da 15 minuti la serranda si chiude.
- Antibloccaggio delle serrande come per le valvole (senza avviare la macchina).
- Dal portale il relè 4 può diventare una quarta serranda (senza consenso).
- MQTT: `clima/<Zona>/state` (ON = aperta), `clima/<Zona>/set` (override da
  HA), `clima/macchina/state`, `clima/centralina/availability|info|cmd`.
  Pagina di stato su `http://centralina-clima.local`.

## Test

La logica dei tre firmware (isteresi, tempi minimi e timeout dei relè,
stagioni, guasto sensore, MQTT, salvataggio in flash, pulsanti, OTA,
migrazione da v1, pagine di stato, log, portale di riserva) è coperta da test che girano sul PC, senza schede:

```bash
make -C test/host test
```

Compilano i `.ino` veri contro dei finti GPIO/WiFi/MQTT/flash
(`test/host/mocks/`) con un orologio simulato. Il display usa la vera
libreria Adafruit GFX (presa da `~/Documents/Arduino/libraries` o scaricata),
quindi i test controllano i pixel reali dell'OLED. Ogni push su GitHub esegue i
test e compila tutti i firmware per NodeMCU
(`.github/workflows/firmware.yml`), allegando i `.bin` alla build.

---

## Limiti noti

- **Nessuna cifratura verso il broker MQTT** (niente TLS): adeguato per una
  LAN domestica fidata (meglio se in una VLAN dedicata alla domotica).
- **Portale web senza password** sulla rete di casa (configurazione e
  *Update* compresi) e rete `ESP_Config` con password fissa (`pizaff123`,
  costante `AP_PASS` nel codice): pensato per una VLAN domotica isolata.
- **Log solo in RAM**: si perde a ogni riavvio (resta il motivo dell'ultimo
  riavvio). Mentre la centralina ha la rete `ESP_Config` aperta senza WiFi,
  non riprova la rete di casa (limite della libreria WiFiManager): per
  questo quella rete si chiude da sola dopo 5 minuti.
- **Durante il salvataggio di una nuova rete WiFi** dal portale la
  centralina resta occupata fino a 20 s (tentativo di connessione): i relè
  restano nello stato in cui sono.
- Se nel portale inserisci una password WiFi sbagliata e poi chiudi il
  portale, il dispositivo continuerà a provare quella: riapri il portale
  (encoder sul termostato; sulla centralina si riapre da sola dopo 5 minuti
  senza WiFi) e correggila.

---

## Licenza

Copyright (C) 2026 Pietro Zaffarano.

Questo progetto è distribuito con licenza **GNU GPL v3.0**: puoi usarlo,
studiarlo, modificarlo e ridistribuirlo, ma ogni derivato che distribuisci
deve restare open source con la stessa licenza — non può essere chiuso in un
prodotto proprietario né essere fatto passare per opera di qualcun altro.
Testo completo in [LICENSE](LICENSE).
