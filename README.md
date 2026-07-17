# Smart Irrigation System

ESP32-based automated garden watering system with real-time sensor monitoring, a full web dashboard, REST API, and dual-safety watchdog architecture. Designed for reliable unattended operation with scheduled watering sessions, persistent configuration, and robust fail-safe mechanisms.

![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20(Arduino)-orange)
![License](https://img.shields.io/badge/License-MIT-green)

---

## Overview

This project automates garden irrigation using an ESP32 microcontroller that drives a 24V DC solenoid valve through a relay module. It reads environmental data from a DHT22 sensor and 8 capacitive soil moisture sensors (multiplexed via a 74HC4051), exposes a responsive web dashboard for remote monitoring and manual control, and runs two configurable daily watering schedules with flash-persistent settings that survive power loss.

The system was designed with safety as a first-class concern: a dual watchdog (millis-based + NTP epoch-based) ensures the valve always closes on time, and a hard ceiling prevents any scenario where the valve could be left open indefinitely.

---

## Features

- **Automated Scheduled Watering** -- Two configurable daily sessions (default 06:00 and 18:00) with adjustable duration (1-120 minutes). Schedules are persisted to ESP32 flash (Preferences API) and survive reboots and power loss.

- **Real-Time Sensor Monitoring** -- DHT22 (AM2302) for air temperature and humidity using a custom bit-bang protocol (no external library dependency). Eight capacitive soil moisture sensors read through a 74HC4051 analog multiplexer with 4-sample averaging for stability.

- **Full Web Dashboard** -- Animated, responsive HTML/CSS/JS UI served directly from ESP32 PROGMEM. Real-time sensor visualization, valve status with countdown timer, manual open/close controls, and schedule configuration -- all accessible from any browser on the local network.

- **REST API** -- JSON endpoints for programmatic access and integration with home automation systems.

- **Dual Safety Watchdog** -- millis()-based timer (rollover-safe unsigned arithmetic) + NTP epoch-based independent watchdog + hard safety ceiling (120-minute maximum). The valve is guaranteed to close even if one timer mechanism fails.

- **NTP Time Synchronization** -- Dual NTP servers (pool.ntp.org + time.google.com) configured for Saudi Arabia UTC+3, with automatic 6-hour periodic resync to prevent clock drift.

- **WiFi Auto-Reconnect** -- Non-blocking reconnection logic. The valve continues its timer-based operation regardless of WiFi state -- network issues never leave your garden unwatered (or flooded).

- **Safe Boot Behavior** -- Valve is forced closed (relay OFF) as the very first action in `setup()`, before WiFi or any other initialization.

---

## Hardware

### Components

| Component | Model / Spec | Role |
|---|---|---|
| Microcontroller | ESP32 DevKit | Main controller, WiFi, web server |
| Solenoid Valve | FCD-270A (24V DC, Normally Closed) | Water flow control |
| Relay Module | JQC3F-05VDC-C | Switches 24V solenoid from ESP32 logic level |
| Buck Converter | LM2596 (24V to 5V) | Power regulation for ESP32 and relay |
| Flyback Diode | 1N5408 | Protects relay from solenoid back-EMF |
| Temp/Humidity Sensor | DHT22 (AM2302) | Air temperature and humidity |
| Soil Moisture Sensors | 8x Capacitive (analog output) | Per-plant soil moisture monitoring |
| Analog Multiplexer | 74HC4051 (8-channel) | Routes 8 soil sensors to one ADC pin |
| Power Supply | 24V DC adapter | Main system power |

### Pin Mapping

| ESP32 GPIO | Function | Notes |
|---|---|---|
| GPIO26 | Relay control | Active LOW (LOW = valve open) |
| GPIO27 | DHT22 data | Bidirectional, custom bit-bang protocol |
| GPIO32 | Mux signal (ADC1_CH4) | Analog input from 74HC4051 |
| GPIO16 | Mux select S0 | 74HC4051 address bit 0 |
| GPIO17 | Mux select S1 | 74HC4051 address bit 1 |
| GPIO4 | Mux select S2 | 74HC4051 address bit 2 |

---

## Wiring Diagram

```
                    24V DC Power Supply
                         |
              +----------+----------+
              |                     |
         LM2596 Buck           Solenoid Valve
         Converter             FCD-270A (NC)
         24V -> 5V                  |
              |               1N5408 flyback
         +----+----+          diode across
         |         |          solenoid terminals
       ESP32    Relay Module        |
       (5V)    JQC3F-05VDC-C ------+
                    |
               GPIO26 (relay IN, active LOW)


    ESP32 GPIO27 ---- DHT22 (AM2302)
                      (data pin, internal pull-up)


    74HC4051 Analog Multiplexer
    +-----------+
    | S0 = GPIO16 |
    | S1 = GPIO17 |
    | S2 = GPIO4  |
    | SIG = GPIO32 (ADC1_CH4) |
    +-----------+
    CH0 -> Soil Sensor 1 (Plant 1)
    CH1 -> Soil Sensor 2 (Plant 2)
    CH2 -> Soil Sensor 3 (Plant 3)
    CH3 -> Soil Sensor 4 (Plant 4)
    CH4 -> Soil Sensor 5 (Plant 5)
    CH5 -> Soil Sensor 6 (Plant 6)
    CH6 -> Soil Sensor 7 (Plant 7)
    CH7 -> Soil Sensor 8 (Plant 8)
```

**Important wiring notes:**
- The 1N5408 flyback diode must be placed across the solenoid terminals (cathode to positive) to protect the relay from inductive voltage spikes when the solenoid de-energizes.
- The relay module uses active LOW logic: GPIO26 LOW = relay energized = valve open.
- The LM2596 buck converter steps down from 24V to 5V to power both the ESP32 and the relay module coil.

---

## Software Architecture

```
GardenWatering.ino
|
+-- Configuration block (pins, WiFi, NTP, schedule defaults, calibration)
|
+-- Persistence layer (ESP32 Preferences API - flash read/write)
|   +-- loadSettings() / saveSettings()
|
+-- Valve control
|   +-- openValve(duration, source) - starts both millis + NTP timers
|   +-- closeValve(reason) - resets all state
|   +-- remainingSeconds() - countdown for UI
|
+-- Sensor subsystem
|   +-- readDHT22() - custom bit-bang DHT22 protocol (no library)
|   +-- readMuxChannel() - 74HC4051 channel selection + 4-sample ADC average
|   +-- readSensors() - periodic polling (3-second interval)
|
+-- Web server (ESP32 WebServer library)
|   +-- "/" - serves full HTML/CSS/JS dashboard from PROGMEM
|   +-- "/api/status" - JSON system status
|   +-- "/api/open?dur=N" - manual valve open
|   +-- "/api/close" - manual valve close
|   +-- "/api/schedule?s1h=&s1m=&s2h=&s2m=&dur=" - update schedule
|   +-- "/api/sensors" - JSON sensor readings
|   +-- "/audio.mp3" - background audio asset
|
+-- Scheduling engine
|   +-- checkSchedule() - evaluates two daily time slots
|   +-- Daily flag reset at midnight
|   +-- 6-second trigger window to prevent double-fires
|
+-- Safety systems
|   +-- checkAutoClose() - triple-layer watchdog
|   |   +-- millis()-based timer (rollover-safe)
|   |   +-- NTP epoch-based watchdog (independent clock)
|   |   +-- Hard ceiling (MAX_VALVE_MINUTES = 120)
|   +-- checkWiFi() - non-blocking reconnect (30s interval)
|   +-- checkNtpResync() - periodic NTP sync (6-hour interval)
|
+-- loop() - cooperative multitasking with 50ms yield
```

### DHT22 Custom Implementation

Instead of relying on an external library, the DHT22 sensor is read using a hand-written bit-bang protocol implementation. This sends the start signal (pull low for 1.2ms, release), then reads the 40-bit response (16-bit humidity + 16-bit temperature + 8-bit checksum) by timing the duration of each HIGH pulse. A pulse longer than 40 microseconds indicates a `1` bit. The checksum byte is verified before accepting the reading.

### Soil Moisture Multiplexing

Eight capacitive soil moisture sensors are connected through a 74HC4051 8-channel analog multiplexer. The ESP32 selects each channel by setting three GPIO address lines (S0, S1, S2), waits 10 microseconds for settling, then takes 4 ADC readings and averages them. Raw ADC values are mapped to 0-100% using configurable dry/wet calibration points (default: 3200 = dry, 1200 = wet).

---

## API Endpoints

### `GET /api/status`

Returns current system state.

```json
{
  "time": "14:32:08",
  "valve": false,
  "remain": 0,
  "s1h": 6, "s1m": 0,
  "s2h": 18, "s2m": 0,
  "dur": 4,
  "rssi": -42,
  "last": "06:00 Sched1 (4 min)"
}
```

### `GET /api/sensors`

Returns sensor readings.

```json
{
  "temp": 32.5,
  "hum": 61.0,
  "dht": true,
  "soil": [45, 67, 23, 89, 55, 31, 72, 60]
}
```

### `GET /api/open?dur=N`

Opens the valve for N minutes (1-120). Returns confirmation message.

### `GET /api/close`

Closes the valve immediately. Returns confirmation message.

### `GET /api/schedule?s1h=6&s1m=0&s2h=18&s2m=0&dur=4`

Updates the watering schedule and persists it to flash storage. All parameters are optional (only provided values are updated).

---

## Web Dashboard

The web dashboard is a fully self-contained single-page application embedded in the ESP32 firmware as a PROGMEM string. No external CDN dependencies -- it works entirely on the local network with no internet required.

**Dashboard features:**
- Live clock with NTP-synced time display
- Animated valve status indicator with countdown timer and progress bar
- Real-time air temperature and humidity display (DHT22)
- Per-plant soil moisture bars with color-coded thresholds (dry/medium/wet)
- Manual valve control (open with configurable duration / emergency close)
- Schedule editor for both daily watering sessions
- WiFi signal strength (RSSI) indicator
- Last watering event log
- Responsive design optimized for mobile and desktop browsers

---

## Setup and Installation

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/en/software) (2.0+) or [PlatformIO](https://platformio.org/)
- ESP32 board support package installed
- USB cable for flashing

### Steps

1. **Clone this repository**
   ```bash
   git clone https://github.com/ALMOWAFI/SmartIrrigationSystem.git
   cd SmartIrrigationSystem
   ```

2. **Configure WiFi credentials**
   Open `src/GardenWatering.ino` and update:
   ```cpp
   const char* WIFI_SSID     = "YOUR_WIFI_SSID";
   const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
   ```

3. **Calibrate soil sensors** (optional)
   Adjust `SOIL_DRY` and `SOIL_WET` constants to match your specific capacitive sensors:
   ```cpp
   const int SOIL_DRY = 3200;  // ADC reading in dry air
   const int SOIL_WET = 1200;  // ADC reading submerged in water
   ```

4. **Upload to ESP32**
   - Select board: "ESP32 Dev Module"
   - Select the correct COM port
   - Upload

5. **Access the dashboard**
   - Open Serial Monitor (115200 baud) to see the assigned IP address
   - Navigate to `http://<ESP32_IP>` in any browser

### Adjusting the Schedule

The default schedule (06:00 and 18:00, 4 minutes each) can be changed either through the web dashboard or by modifying the defaults in the source code. Changes made through the web UI are persisted to flash and survive power cycles.

---

## Safety Features

| Layer | Mechanism | Purpose |
|---|---|---|
| Primary Timer | `millis()` duration check | Closes valve after requested duration (rollover-safe unsigned subtraction) |
| NTP Watchdog | `time()` epoch comparison | Independent second clock source catches millis() anomalies |
| Hard Ceiling | 120-minute absolute maximum | Catches stuck state, software bugs, or unexpected conditions |
| Boot Safety | `digitalWrite(RELAY_PIN, HIGH)` first in `setup()` | Valve is always closed on power-up before any other initialization |
| WiFi Independence | Non-blocking reconnect | Valve timer runs on local hardware timers regardless of network state |
| Schedule Guards | 6-second trigger window + daily flags | Prevents double-triggering and missed schedules |
| Solenoid Protection | 1N5408 flyback diode | Absorbs back-EMF voltage spikes from inductive solenoid coil |

---

## Project Structure

```
SmartIrrigationSystem/
+-- src/
|   +-- GardenWatering.ino    # Main firmware (all logic, web UI, API)
|   +-- audio_data.h           # Embedded MP3 audio asset (PROGMEM)
+-- .gitignore
+-- README.md
```

---

## License

MIT License. See [LICENSE](LICENSE) for details.
