# ESPTracer: LilyGO T-SIM7000G motorcycle tracker + MQTT + key fob + Home Assistant

A low-power GPS tracker and anti-theft alarm for a motorcycle (or any vehicle), built on the
LilyGO T-SIM7000G. It sleeps most of the time, wakes on motion, checks for your BLE key fob,
and only powers up the cellular modem when it actually has something to report.

> **BEFORE YOU CONTINUE**: to run the board from its battery you need a small fix for an
> unexpected-shutdown issue: connect **VBAT− to GND** (a short 26 AWG wire is enough).
> See `https://github.com/Xinyuan-LilyGO/LilyGO-T-SIM7000G/issues/65`

> This project has only been tested on the LilyGO T-SIM7000G (ESP32).

---

## How it works

1. The ESP32 is in **deep sleep**. It wakes up on **motion** (SW-420 vibration sensor, or an
   MPU6050's INT pin), on a **power cut** (vehicle mode), or on a **timer** (heartbeat / alarm retry).
2. It runs a short **BLE scan** for your **key fob** (matched by MAC address) *before* the modem
   is switched on, because BLE is cheap and the modem is not.
3. It decides what state it is in and whether the modem is needed at all:

```mermaid
stateDiagram-v2
    [*] --> DISARMED: key fob present
    [*] --> ARMED: power-on without key fob
    DISARMED --> ARMED: key fob gone (2 missed scans)\nor first motion after you left
    ARMED --> ALARM: sustained motion without key fob\nor vehicle power cut
    ALARM --> DISARMED: key fob returns / remote disarm ON
    ALARM --> ARMED: no motion for MOTION_TIMEOUT\nor STOP_ALARM command
    ARMED --> ARMED: isolated bump (motion not verified)
```

| State | What the tracker does |
|---|---|
| **DISARMED** | You are nearby. While the bike is really moving it sends its position; when it has been parked for `PARKED_TIMEOUT_MS` it sends a final report and sleeps. No alarm. |
| **ARMED** | You are away. Nothing to do: deep sleep, modem off. |
| **ALARM** | Sustained motion (or a power cut) without the key fob. The **alarm event is sent first**, then the position until the bike stops moving, the key fob returns, or you send `STOP_ALARM`. |

### Motion filtering
- **Wake verification**: after a motion wake while ARMED, the tracker stays awake (modem still
  off) and needs `WAKE_VERIFY_COUNT` motion events within `WAKE_VERIFY_WINDOW_MS` before it raises
  an alarm. A truck passing by or a gust of wind is ignored.
- **Consensus filter**: while tracking, `MOTION_CONSENSUS_COUNT` events in a row are needed to
  count as "still moving".

### Key fob detection
- Two RSSI thresholds (hysteresis): the fob must be **close** (`BLE_RSSI`) to disarm, but only
  **visible** (`BLE_RSSI_KEEP`) to stay disarmed, so a weak signal from your pocket doesn't arm the
  bike under you.
- The fob must be missing for `FOB_MISSING_SCANS` scans in a row before the tracker arms, because
  a single scan can miss an advertisement.
- Use a BLE beacon with a **fixed MAC address** (iBeacon / Eddystone keychain). AirTag, SmartTag
  and Tile rotate their address and will not work.

### Power modes
The 12V of the vehicle is measured through a voltage divider, so the tracker knows where its
power comes from:

| | Vehicle power | Battery only |
|---|---|---|
| **DISARMED** | position every `TRACK_INTERVAL_MS` (10 s), modem always on | modem **off**; one report every `BATTERY_REPORT_INTERVAL_MS` (5 min) + one when parked |
| **ARMED** | sleep | sleep |
| **ALARM** | position every 10 s | position every `BATTERY_ALARM_INTERVAL_MS` (30 s) |
| **Power cut while asleep** | wakes immediately; without the key fob → **ALARM** (`power_cut`) | — |

Switching between the two happens on the fly (debounced, so the voltage dip when the engine is
cranked doesn't flip modes).

### Robustness
- **Watchdog**: if the firmware gets stuck for `WDT_TIMEOUT_S` (e.g. a modem call that never
  returns), the ESP32 restarts itself. The state lives in RTC memory, so an **alarm in progress
  continues** after the restart. Restarts are counted and reported.
- **Heartbeat**: while asleep (not in ALARM) the tracker wakes every `HEARTBEAT_INTERVAL_H` hours
  and sends a short report. If the reports stop, the tracker was removed, broke or lost signal.
- **Alarm retry**: if an alarm cannot be delivered (no network), the tracker retries every
  `ALARM_RETRY_INTERVAL_S`, even if the bike is no longer moving.
- **MQTT reconnect** while tracking, bounded retries everywhere (modem, GPRS, MQTT): the device
  never hangs with the modem on.
- **Last Will**: if the tracker disappears without a goodbye, the broker itself publishes `lost`.

---

## Getting started

Create your own `include/config.h` based on `include/config.example.h` (broker, APN, key fob MAC
etc.). Every setting is in that one file; the ones marked `[TEST]` can be lowered temporarily to
speed up testing. **Put them back before installing the tracker on the bike.**

To flash the code use the **PlatformIO** extension in **VS Code**.

- **[Visual Studio Code](https://code.visualstudio.com/)**
- **[PlatformIO IDE](https://platformio.org/install/ide?install=vscode)**

### Main settings (`config.h`)

| Setting | Default | Meaning |
|---|---|---|
| `KEYFOB_MAC_ADDRESS` | — | Key fob MAC, **lowercase** (as shown by nRF Connect) |
| `BLE_RSSI` / `BLE_RSSI_KEEP` | -75 / -95 | RSSI to disarm / to stay disarmed |
| `TRACK_INTERVAL_MS` | 10 s | Position interval on vehicle power |
| `BATTERY_REPORT_INTERVAL_MS` | 5 min | Battery mode report interval (0 = only when parked) |
| `BATTERY_ALARM_INTERVAL_MS` | 30 s | Position interval in ALARM on battery |
| `PARKED_TIMEOUT_MS` | 3 min | No motion in DISARMED = parked |
| `MOTION_TIMEOUT_MS` | 2 min | No motion in ALARM = end of alarm tracking |
| `HEARTBEAT_INTERVAL_H` | 12 h | "Still alive" report while asleep (0 = off) |
| `VEHICLE_DIVIDER_RATIO` | 4.7037 | Divider ratio, calibrate with a multimeter |
| `VEHICLE_PRESENT_V` | 9.0 V | Above this = on vehicle power |
| `WDT_TIMEOUT_S` | 180 s | Watchdog timeout |

---

## Wiring

### Motion sensor

| Sensor | Pin | ESP32 |
|---|---|---|
| **SW-420** (default) | VCC / GND / DO | 3.3V / GND / **GPIO32** |
| **MPU6050** (optional) | SDA / SCL / INT | GPIO21 / GPIO22 / **GPIO33** |

Select the sensor at the top of `main.cpp` (`USE_SW420` / `USE_MPU6050`).

- **SW-420**: power it from **3.3V** (5V would put 5V on the GPIO) and keep it powered in deep
  sleep. For long battery life remove its power LED. Tune the potentiometer just below the point
  where the output stays HIGH at rest.
- **MPU6050 and the voltage divider both default to GPIO33.** If you use the MPU6050, move the
  divider to another ADC1 pin (`VEHICLE_VOLTAGE_PIN`, e.g. 34 or 39); the build stops with an
  error if they clash.

### Vehicle power

```
Vehicle +12V ──[fuse 1–2A]──┬──► buck 12V→5V (automotive) ──► VIN (5V)
  (constant, not ignition)  │
                            └──► R1 100k ──┬──► GPIO33 (measurement only)
                                           │
                               R2 27k ∥ zener 3.3V ∥ 100nF
                                           │
Vehicle GND ───────────────────────────────┴──► GND (common for everything)

18650 in the board's holder (or LiPo on VBAT, not both) = backup battery
```

- Connect to a **constant** +12V, so the tracker has power with the ignition off.
- Put the **fuse as close to the battery as possible**.
- **Measure the buck output (5.0–5.1V) before connecting it to VIN.** Never put 12V on VIN.
- Zener: cathode (stripe) towards GPIO33. 1% resistors.
- VIN is the same line as USB: **disconnect the 12V while flashing from a computer.**
- The board charges its battery from VIN, so the backup battery stays full while the bike
  powers the tracker and takes over if the power is cut.
- Without the divider (battery-only use), **tie GPIO33 to GND**, otherwise the floating pin
  makes the tracker flip between modes.

---

## MQTT

### Topics published by the tracker

| Topic | Retained | Payload |
|---|:---:|---|
| `esptracer/location` | ✓ | `{"latitude","longitude","altitude","speed","gps_accuracy"}` |
| `esptracer/battery` | ✓ | `{"battery": V, "batteryLevel": %}` (board battery) |
| `esptracer/modem` | ✓ | `{"modemInfo","signalQuality"}` |
| `esptracer/status` | ✓ | `{"sleeping": true/false}` |
| `esptracer/state` | ✓ | `DISARMED` / `ARMED` / `ALARM` |
| `esptracer/alarm` | ✗ | `{"event":"ALARM_TRIGGERED","uptime_ms"}`, once per alarm |
| `esptracer/power` | ✓ | `{"source":"vehicle/battery","vehicle_v","event":"status/power_lost/power_restored/power_cut"}` |
| `esptracer/connection` | ✓ | `{"conn":"online/offline/lost","wdt_resets"}` (`lost` = Last Will) |

### Commands: `esptracer/command` (publish **NOT retained**)

| Command | Effect |
|---|---|
| `stop_alarm` | Ends the current alarm, back to ARMED |
| `locate` | Sends a position immediately |
| `reboot` | Restarts the ESP32 |
| `power_off` | Permanent shutdown (needs a reset / power cycle to come back) |

Commands only reach the tracker **while it is awake** and are never queued: a `stop_alarm` sent
days ago must not cancel a real alarm today. Commands arriving in the first 1.5 s after the
tracker connects are ignored, because those are retained copies (a retained `reboot` would
otherwise cause endless reboots).

### Remote disarm: `esptracer/disarm` (publish **retained**)

`ON` / `OFF`. A **setting**, not a command: the tracker reads it at every connection (also at the
heartbeat) and, while it is `ON`, behaves as if the key fob were next to it. Before sending an
alarm event it first waits for this value, so `ON` cancels the alarm. Useful when the key fob is
lost or its battery is dead.

- Keep a retained value there at all times (at least `OFF`), so the tracker gets it instantly.
- No value on the broker counts as `OFF` (fail towards armed).
- **Remember to switch it back to `OFF`**, otherwise the bike is never armed.

```bash
mosquitto_pub -h BROKER -u USER -P PASS -t esptracer/disarm  -m ON  -r   # retained
mosquitto_pub -h BROKER -u USER -P PASS -t esptracer/command -m locate    # NOT retained
```

---

## Home Assistant

**NOTE**: `esptracer_mqtt.yaml` defines all entities for Home Assistant's MQTT integration.

- In the Home Assistant config folder, add to `configuration.yaml`: `mqtt: !include esptracer_mqtt.yaml`
- Add the file `config/esptracer_mqtt.yaml`.
- Restart Home Assistant.
- Go to Settings → Devices & services → Add integration → MQTT.
- A device **ESPTracer** appears with these entities:

| Entity | Shows |
|---|---|
| `device_tracker.esptracer_gps_tracker` | Position on the map (zones work: home / not_home / …) |
| `sensor.esptracer_device_state` | DISARMED / ARMED / ALARM |
| `event.esptracer_alarm` | Fires once per alarm: use it for notifications |
| `sensor.esptracer_speed` / `_altitude` / `_accuracy` | GPS data |
| `sensor.esptracer_battery_voltage` / `_battery_level` | Board battery |
| `sensor.esptracer_power_source` | vehicle / battery |
| `sensor.esptracer_vehicle_voltage` | Motorcycle battery voltage |
| `sensor.esptracer_power_event` | status / power_lost / power_restored / power_cut |
| `sensor.esptracer_connection` | online / offline / lost |
| `sensor.esptracer_signal_quality` | Modem signal (CSQ) |
| `sensor.esptracer_watchdog_restarts` | Diagnostic: should stay 0 |
| `binary_sensor.esptracer_device_sleeping` | Sleeping / awake |
| `switch.esptracer_remote_disarm` | Remote disarm ON / OFF |
| `button.esptracer_locate` / `_stop_alarm` / `_reboot` / `_power_off` | Commands |

> **button.\*** entities only work while the tracker is awake (check `sensor.esptracer_connection`).
> After installing, switch **Remote Disarm** to OFF once, so a retained value exists on the broker.

---

## Hardware components

| Component | Description |
|---|---|
| **LilyGO T-SIM7000G** | ESP32 board with integrated SIM7000G (LTE-M / NB-IoT / GSM + GNSS) modem |
| **SW-420 vibration sensor** | Detects motion to trigger wake-up (default) |
| **MPU6050 sensor** | Alternative motion sensor with an adjustable threshold |
| **BLE key fob / beacon** | Fixed-MAC beacon you carry with you |
| **SIM card** | Data connection (LTE-M recommended) |
| **GPS antenna** | Required for location |
| **18650 cell or 3.7V LiPo** | Backup battery (board holder, or VBAT; not both) |
| **Automotive buck converter 12V→5V** | Vehicle power to VIN (8–30V+ input, reverse-polarity protection preferred) |
| **Inline fuse 1–2A** | Close to the vehicle battery |
| **100k + 27k resistors (1%), 3.3V zener, 100nF** | Vehicle voltage divider |

---

## Antenna / sensor EMI considerations

1. Keep the cellular antenna physically away from the motion sensor.
   The SIM7000G's LTE/GSM antenna transmits in bursts (TX), which can induce false triggers on the
   SW-420's DO pin if it is too close.
2. Use twisted-pair or shielded cable for the motion sensor's DO line.
   If the sensor cable must be longer to get enough distance from the antenna, avoid a single
   unshielded wire. Twisted-pair or shielded cable greatly reduces EMI coupling, especially over
   longer runs.
3. If close proximity cannot be avoided in the final enclosure / PCB:
    1. Add a 100nF ceramic capacitor across VCC–GND right at the SW-420 module, to filter small
       power-line spikes.
    2. Route the SW-420's ground carefully: no large ground loops near the antenna, and a short,
       direct path to the common ground.

---

## Battery tests

Runtime tests of the LilyGO T-SIM7000G in **battery-powered mode**.

| Test # | Mode / functionality | Battery capacity (mAh) | Runtime (hours) | Notes |
|:------:|----------------------|:----------------------:|:----------------|:------|
| 1 | Continuous GPS tracking (LTE on) | 3000 | -- | --- |
| 2 | GPS + MQTT updates every 10 seconds | 3000 | -- | --- |
| 3 | Battery mode: report every 5 min while moving | 3000 | -- | --- |
| 4 | GPS + MQTT updates every 30 min | 3000 | -- | --- |
| 5 | Deep sleep | 3000 | 18072 | Based on LilyGO statistics |

> **Note:** runtime values are approximate and depend on signal strength, temperature and board revision.
> T-SIM7000G-S3-Standard deep sleep current: min 59 µA, max 273 µA, avg 166 µA.

---

## Libraries used

- TinyGSM by Volodymyr Shymanskyy
- PubSubClient by Nick O'Leary

---

## TODO list

**Done**
- [x] Battery / vehicle power modes, power-cut alarm
- [x] Watchdog, heartbeat, MQTT Last Will, MQTT reconnect
- [x] Remote disarm + `locate` command
- [x] Home Assistant alarm event (for notifications)

**Next**
- [ ] Split `main.cpp` into modules (motion, key fob, vehicle power, connectivity)
- [ ] Low vehicle-battery warning (protect the bike's battery)
- [ ] Ignition (ACC) detection: ignition on without the key fob = instant alarm
- [ ] Distance from the parked position in ALARM
- [ ] GPS timestamp + store positions while offline, send when back online
- [ ] Send interval according to speed
- [ ] Optional auto-expiry for remote disarm
- [ ] NB-IoT as a fallback network
- [ ] Own BLE key fob (ESP32-C3) with a rolling code, so the fob can't be cloned
- [ ] Geofence and SMS / Telegram notification
- [ ] Backup commands via SMS, without an internet connection
- [ ] Configure the device via MQTT (key fob MAC, APN, server, …)
- [ ] MQTT over TLS
- [ ] OTA updates
- [ ] 3D printed case