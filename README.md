# mighty_mule_arduino — Mighty Mule Driveway Alarm → Arduino Nano 33 IoT (Wi‑Fi + MQTT + Web Config + NTP)

This repo contains an Arduino sketch that converts a **Mighty Mule / “Mule” driveway alarm receiver** (the indoor chime unit) into a **Wi‑Fi-connected sensor** that can publish **MQTT** events (e.g., for Home Assistant, Hubitat, etc).

Instead of replacing the buried sensor or outdoor transmitter, I tapped the **receiver’s buzzer/chime output** and detect chime activity using an **opto‑isolator** so the Arduino stays electrically isolated from the receiver.

---

## What this sketch does

- Runs on **Arduino Nano 33 IoT (SAMD21 + WiFiNINA / NINA‑W102)**  
- **Always-on web config UI** on port **80** (no AP/config mode)
  - `GET /` config form
  - `POST /save` save + apply config (stored in flash)
  - `GET /status` JSON status
- Publishes a **car/driveway event** to MQTT when the receiver chimes
- Syncs time with **NTP** and includes an epoch timestamp in the MQTT payload (epoch is `0` until NTP sync happens)
- Stores configuration persistently using **FlashStorage_SAMD** with CRC validation

---

## How detection works (important)

The receiver’s chime/buzzer output often looks like a **burst of fast toggles** (not one clean steady level).  
This sketch uses **“single-beep mode”**:

1. An optocoupler converts chime drive into a logic signal on **D2**.
2. The sketch triggers on the **first valid falling-edge interrupt** it sees.
3. A configurable **lockout window** ignores the rest of the burst (and prevents re-triggers).

So: **first pulse = event**, then **lockout** prevents event spam while the buzzer is active.

You can tune:
- `pulseDebounceMs` (default 15 ms) — filters ultra-fast edges
- `lockoutMs` (default 8000 ms) — how long to ignore subsequent pulses after an event

Both are editable from the web UI and stored in flash.

---

## Hardware / parts list (BOM)

### Required
- **Arduino Nano 33 IoT**
- **PC817 optocoupler** (PC817 / EL817 compatible)  
- **2.2 kΩ resistor** (series resistor on the opto input LED side — across the buzzer leads)
- **10 kΩ resistor** (**pull-up** from Nano 33 IoT **3.3V → D2**)
- Hookup wire (thin, flexible), solder, heat-shrink/tape

### Optional but recommended
- Small project box / strain relief for wiring
- Twisted pair for the buzzer tap leads (reduces noise pickup)

---

## Wiring instructions

> The Nano 33 IoT uses **3.3V logic**. Do **not** drive its pins with 5V logic.

### 1) Power the Nano 33 IoT from the receiver
Most Mighty Mule receivers have a low-voltage supply (often **~12V DC**). Power the Nano 33 IoT from that:

- Receiver **+12V** → Nano 33 IoT **VIN**
- Receiver **GND** → Nano 33 IoT **GND**

⚠️ Double-check the receiver’s actual voltage with a meter before connecting.

### 2) Tap the buzzer/chime
Open the receiver and locate the buzzer / chime transducer (piezo or small speaker).  
Solder two wires **across the buzzer terminals** (or the pads feeding the buzzer).

These two wires are your “buzzer signal pair”.

### 3) PC817 optocoupler input (buzzer side)
PC817 DIP pinout:
- **Pins 1–2**: LED input
- **Pins 3–4**: transistor output

Wire the input like this:

- Buzzer wire A → **2.2 kΩ** resistor → **PC817 pin 1**
- Buzzer wire B → **PC817 pin 2**

If detection is weak, swapping the buzzer wires may help depending on buzzer drive polarity.

### 4) PC817 output (Arduino side)
- **PC817 pin 4 (collector)** → Nano 33 IoT **D2**
- **PC817 pin 3 (emitter)** → Nano 33 IoT **GND**

### 5) Add the pull-up resistor (critical)
Without a pull-up, D2 can float and cause false triggers.

- Nano 33 IoT **3.3V** → **10 kΩ** → **D2**

---

## Wiring diagram (ASCII)

```
Mighty Mule Receiver (buzzer)                  Arduino Nano 33 IoT

   (Buzzer terminal A) ----[ 2.2k ]-----> PC817 pin 1 (LED +)
   (Buzzer terminal B) ------------------> PC817 pin 2 (LED -)

                                           PC817 pin 4 (collector) ---> D2
                                           PC817 pin 3 (emitter) -----> GND

Arduino 3.3V ----[ 10k ]----+
                            |
                            +---------------------------> D2  (pull-up)

Receiver +12V  -----------------------------------------> VIN
Receiver GND   -----------------------------------------> GND
```

---

## Software dependencies

Install these libraries in the Arduino IDE (Library Manager):

- **WiFiNINA**
- **PubSubClient**
- **FlashStorage_SAMD** ✅ (required for persistent config)

The sketch also uses:
- `WiFiUdp` (comes with the core / WiFiNINA tooling)

---

## First-time setup

1. Open the sketch and flash it to an **Arduino Nano 33 IoT**
2. Open **Serial Monitor @ 115200**
3. On boot, the device will:
   - load config from flash (or defaults if none)
   - attempt Wi‑Fi and MQTT
   - start HTTP server on port 80
4. Watch Serial for the printed URL:

   - `Open http://<device_ip>/`

5. Open that URL, enter:
   - Wi‑Fi SSID / password
   - NTP server + sync interval
   - MQTT broker settings + topic
   - detection tuning (`pulseDebounceMs`, `lockoutMs`)
6. Click **Save & Apply**  
   The device stores config in flash, reconnects Wi‑Fi/MQTT, and restarts NTP sync.

### No AP / config mode warning
There is **no AP fallback**. If you save incorrect Wi‑Fi credentials, the device may become unreachable over the network until you reflash or otherwise fix config.

---

## MQTT behavior

### Topic
Configurable via web UI:
- default: `driveway/car_event`

### Payload
When a chime event occurs, the sketch publishes JSON like:

```json
{"event":"car","ts":1700000000,"uptime_ms":123456,"rssi":-57}
```

Fields:
- `event`: always `"car"` (you can rename if desired)
- `ts`: UNIX epoch seconds (0 until NTP sync)
- `uptime_ms`: current `millis()` at event time
- `rssi`: Wi‑Fi RSSI at publish time

---

## Web endpoints

- `GET /`  
  Config form (Wi‑Fi, NTP, MQTT, detection parameters)
- `POST /save`  
  Saves config to flash (CRC validated), applies immediately (reconnects Wi‑Fi/MQTT, resets NTP sync)
- `GET /status`  
  JSON status, including Wi‑Fi, MQTT, epoch and lockout state

---

## Debug logging

Controlled by `DEBUG_LEVEL`:

- `0` — minimal
- `1` — normal (Wi‑Fi/MQTT/NTP + heartbeat + events)
- `2` — verbose (includes `[RAW] CHIME_PIN=...` edge prints)

Heartbeat line example:

```
[HB] wifi=OK mqtt=OK epoch=1700000000 synced lockout=OFF
```

---

## Tuning guide

If you get multiple events per single chime:
- Increase `lockoutMs` (e.g., 8000 → 12000)

If you miss events:
- Decrease `pulseDebounceMs` slightly (e.g., 15 → 10)
- Confirm opto input wiring and resistor values (2.2k series, 10k pull-up)

If you see false triggers while idle:
- Confirm the **10k pull-up** from 3.3V → D2 is installed
- Keep buzzer leads short / twisted
- Ensure PC817 output is wired collector→D2, emitter→GND

---

## Security notes

- Wi‑Fi and MQTT credentials are stored in flash **in plaintext**.
- The web config is HTTP (no TLS) and **has no authentication**.
  - Use on a trusted LAN only.

---

## License

Mozilla Public License Version 2.0
