# ESP32-S3 SIM7670G Dual-Use 4G Wi-Fi Router & Autonomous Car Tracker

<p align="center">
  <img src="docs/images/device.jpg" alt="Waveshare ESP32-S3-SIM7670G-4G Board" width="600">
</p>

ESP-IDF (`v5.5+`) firmware for the **Waveshare ESP32-S3-SIM7670G-4G** (`ESP32-S3R2`, 16 MB QIO Flash, 2 MB Quad SPI PSRAM) paired with an external **GY-521 (MPU-6050)** IMU and a single-file **PHP + SQLite** telemetry backend (`public_html/ingest.php`).

Switch between two overarching personalities with a single dropdown in the Web UI (or `POST /api/mode`):

- **WiFi Access Point *(Default)*** — Always-on 4G LTE-to-Wi-Fi SoftAP router with LwIP NAPT, high-throughput **USB RNDIS** (`iot_usbh_rndis` + `iot_eth`) with persistent watchdog & automatic UART1 RNDIS provisioning (`AT$MYCONFIG` / `AT+DIALMODE`), non-disruptive UART1 AT console, SMS inbox/outbox, live OpenStreetMap GNSS view, and hardware diagnostics. Automatic trip logging, remote uploads, and auto-sleep are disabled.
- **5×–10× Faster 4G Throughput (USB RNDIS vs. PPP)** — Replacing serial-emulated USB CDC-ACM PPP with native **USB RNDIS** Ethernet framing is **at least 5× faster than the Waveshare PPP baseline, and sometimes up to 10× faster**, with lower CPU overhead and instant DHCP lease recovery.
- **Car Tracker** — Autonomous low-power vehicle tracker. Wakes on MPU-6050 hardware motion interrupt (`GPIO21`), turns off idle Wi-Fi after 2 minutes, detects & logs trips (GNSS + IMU + battery) to LittleFS with stationary GPS drift filtering, uploads the full trip to your HTTP/HTTPS endpoint as soon as the vehicle parks, and returns to **Parked Sleep** (**Light Sleep + 7 s 33% orange LED pulse** or **Deep Sleep — LED Off**) until the next drive.

---

## Web Administration Interface (Mocked Telemetry Preview)

Connect to the ESP32-S3 SoftAP (default SSID: `ESP-USB-4G`, URL: `http://192.168.4.1`, default login: `esp32` / `12345678`).

### System Overview & Operating Mode Switcher
![System Overview](docs/screenshots/overview.png)

### Network Statistics (4G RNDIS, LTE RSRP/RSRQ, LwIP NAPT & AP Clients)
![Network Statistics](docs/screenshots/network.png)

### Trip Logger & Cloud Endpoint
![Trip Logger](docs/screenshots/trip_logger.png)

### Sleep / Wake Test & Parked Sleep Mode Selector
![Sleep and Wake-Up Test](docs/screenshots/sleep_test.png)

### Modem Administration (Dedicated UART1 AT Console)
![Modem Administration](docs/screenshots/modem_admin.png)

---

## Operating Modes & Logic Flow

### Mode 1: `WiFi Access Point` *(Default)*
Designed for bench testing, portable 4G hotspot use, SMS management, and AT diagnostics.

```mermaid
flowchart TD
    Boot["Boot ESP32-S3"] --> Init["Init MAX17048, WS2812B, MPU-6050"]
    Init --> AP["Start Wi-Fi SoftAP"]
    AP --> Modem["Power Modem (GPIO33 HIGH) + USB RNDIS + UART1"]
    Modem --> Steady["Always-On 4G Wi-Fi Router"]
    Steady --> Watchdog["RNDIS Watchdog (DHCP Renew & Soft/Hard Reset)"]
    Steady --> WebUI["Web Admin UI + REST API + UART1 AT/GNSS/SMS"]
```

- **No automatic trip recording**, **no background server uploads**, **no Wi-Fi auto-shutdown**, and **no automatic sleep**.
- Manual buttons (**Start Trip**, **End Trip**, **Push Now**, and **Start Sleep & Wake-Up Test**) remain available whenever you want to test them explicitly.

---

### Mode 2: `Car Tracker`
Designed for unattended in-vehicle operation on an 18650 cell (optionally topped up from an ignition-switched 12 V → 5 V car charger).

```mermaid
flowchart TD
    Sleep["Parked Sleep<br/>(Light Sleep + 7s Orange Pulse OR Deep Sleep LED Off)<br/>Modem OFF (GPIO33 LOW) • MPU-6050 5Hz WoM Armed"]
    Sleep -->|"Vehicle moves<br/>MPU INT pulls GPIO21 LOW"| Wake["Wake ESP32-S3 (RTC EXT0)<br/>Reuse RTC Gyro Bias • Power Modem ON"]
    Wake --> Active["Active Monitoring<br/>4G RNDIS + GNSS (CGNSSINFO) + 50Hz MPU-6050"]
    Active --> WifiCheck{"0 Wi-Fi clients<br/>for 120s?"}
    WifiCheck -->|Yes| WifiOff["Stop Wi-Fi Radio (~100 mA saved)<br/>HTTP server sleeps in select()"]
    WifiCheck -->|No| MotionCheck
    WifiOff --> MotionCheck{"Sustained motion?<br/>MPU >= threshold (0.6s)<br/>OR GPS > drift radius / >= 6 km/h<br/>OR (no GPS lock) gyro active >= 3s"}
    MotionCheck -->|Yes| Log["Log Aggregated MPU + GPS + Battery<br/>to LittleFS (/spiffs/trip_queue.jsonl)"]
    Log --> Active
    MotionCheck -->|"Stationary for trip_timeout_sec<br/>(default 15 min, ignores HDOP > 4.0 & drift)"| EndTrip["Finalize Trip (trip_end record)"]
    EndTrip --> Upload["Drain LittleFS Queue via HTTP/HTTPS POST<br/>Delete Sent Records on HTTP 2xx"]
    Upload --> Sleep
```

#### Smart Stationary Drift Filtering
GPS receivers naturally wander 5–25 m while parked under roofs or near buildings. To prevent false resets of the 15-minute stillness timer:
- Fixes with poor satellite geometry (`HDOP > 4.0`) are ignored for movement detection.
- A stationary anchor point is tracked; small wander inside `gps_drift_radius_m` (default **35 m**, configurable `10–200 m`) does not reset stillness.
- Movement is only counted if the vehicle moves `>= gps_drift_radius_m` from the anchor, sustains GPS speed `>= 6.0 km/h` for 2 ticks, or sustains MPU linear acceleration above `motion_g_threshold` for 3 consecutive 200 ms ticks (`0.6 s`).
- Only a **current** GPS lock is trusted (`fix_mode != 0` and fix younger than `max(15 s, 3 × GPS poll interval)`); the modem's last-known fix after losing signal is ignored.

#### Gyro Stillness Fallback (No GPS Lock)
When there is no current GPS lock (tunnel, underground car park, cold start), the MPU-6050 gyro decides whether the vehicle is still moving:
- Gyro samples are evaluated in 1 s windows. A window is *active* if any axis has a standard deviation `>= 0.30 °/s` (road/engine rotational jitter) or a sustained rate `>= 2 °/s` away from the tracked resting bias (turning).
- `>= 3` consecutive active seconds counts as movement and resets the stillness timer; `>= 10` consecutive active seconds starts a trip if none is running (`trigger=gyro_motion`).
- No significant x/y/z rotation for `trip_timeout_sec` (default **15 min**) ends the trip / returns to parked sleep. Live values are exposed under `imu.gyro_activity` in the status API for tuning (`MPU6050_GYRO_STILL_*` in `mpu6050_sensor.h`).

#### Parked Sleep Options
Configurable on the **Sleep / Wake Test** tab (persisted in NVS):
1. **Light Sleep + 7 s Orange LED Pulse *(Default)*** — Smoothly fades the WS2812B **1 s in / 1 s out** to 33% orange every 7 seconds (2 s fade + 5 s `esp_light_sleep_start()`), waking immediately on `GPIO21` even mid-pulse.
2. **Deep Sleep — LED Off** — Forces the WS2812B to `(0,0,0)` and enters full ESP32-S3 Deep Sleep (~20 µA on the SoC) for maximum parked battery life. *(Because `GPIO38` is not an ESP32-S3 RTC GPIO and RMT is powered off in Deep Sleep, the ULP coprocessor cannot drive the onboard WS2812B during Deep Sleep.)*

### Status LED Colour Codes (WS2812B on `GPIO38`)

In automatic mode, the onboard WS2812B pulses smoothly (1 s fade every 10 s while awake; orange pulse in Light Sleep):

| Colour | RGB | State | Meaning |
| :--- | :---: | :--- | :--- |
| **Red** | `(128, 0, 0)` | `disconnected` / `connecting` / `error` | Booting, modem offline, or no 4G link (and not in intentional Flight Mode with GPS lock) |
| **Amber** | `(128, 128, 0)` | `4g_connected` | 4G connected, waiting for a fresh GNSS lock and `8.8.8.8` ping check |
| **Green** | `(0, 128, 0)` | `4g_and_gps_lock` | 4G attached over AT + fresh GNSS lock + ping OK (USB RNDIS not up) |
| **Blue** | `(0, 0, 128)` | `4g_rndis_and_gps_lock` | 4G USB RNDIS WAN connected + fresh GNSS lock + ping OK (fully online) |
| **Purple** | `(128, 0, 128)` | `gps_lock_radio_sleep` | Fresh GNSS lock active while 4G radio is intentionally asleep in Flight Mode (`AT+CFUN=4`) to save power |
| **Orange** | Light Sleep | Parked Light Sleep | Vehicle parked in Light Sleep (modem powered off via `GPIO33`), waking periodically to check gyro movement |
| **Off** | `(0, 0, 0)` | Parked Deep Sleep / Disabled | Deep Sleep (lowest power) or LED disabled in Web UI |

*Brief activity flash overlays: **Cyan** on SMS send/receive, **White** on AT command activity.*

---

## Rant: Waveshare Sample Code & Hardware Pitfalls (What Was Wrong & How We Fixed It)

If you bought the **Waveshare ESP32-S3-SIM7670G-4G** expecting their official sample code and wiki to just work out of the box, here is a list of the traps we hit and had to reverse-engineer from the schematic, serial logs, and AT manuals:

1. **Cutting `GPIO33` Without a Safe Power-Down Can Damage SIM7670G Flash Memory**
   **`GPIO33 = HIGH` is Modem ON and `GPIO33 = LOW` is Modem OFF** (via the `FDC6333C` `VVBAT` MOSFET `M2A`/`M2B`). Simply yanking `GPIO33` `LOW`—or blindly toggling it on every reboot/reset—cuts power mid-write and can corrupt or permanently damage the SIM7670G's internal NOR flash memory. Before driving `GPIO33` `LOW` (for Parked Sleep or a hard power-cycle), firmware must first issue a graceful `AT+CPOF` shutdown and wait `2.5 s` (`Toff >= 2 s` per the SIM7670G Hardware Design spec) so the modem detaches from LTE, flushes its flash, and powers down its PMU cleanly (`modem_manager_safe_power_off()`).
2. **Silent Rejection of the `SIM7670G-MNGV` Modem (`VID: 0x05C6, PID: 0x9330`) & Slow PPP Baseline**
   Waveshare's `iot_usbh_modem` PPP examples hardcode older SIMCom USB IDs (`0x1E0E:0x9001` / `0x9011`, interface 5) and bottleneck throughput over serial PPP framing. Newer boards ship with the **Qualcomm QCX216-based `SIM7670G-MNGV`** (`VID: 0x05C6, PID: 0x9330`). On this branch, we replaced PPP with **`espressif/iot_usbh_rndis` + `espressif/iot_eth`** using wildcard USB matching (auto-detecting the RNDIS IAD across modem revisions), automatic UART1 RNDIS provisioning (`AT$MYCONFIG="USBNETMODE",0` and `AT+DIALMODE=0` when needed), *and* a **USB Host Enumeration** diagnostic (`GET /api/modem/usb`) — delivering **5× to 10× higher throughput** than the Waveshare PPP baseline.
3. **2 MB Quad SPI PSRAM vs. 8 MB Octal PSRAM Boot Loops**
   Despite various listings/templates suggesting 8 MB Octal PSRAM, the board actually uses an **`ESP32-S3R2`** with **2 MB Quad SPI PSRAM**. Enabling Octal PSRAM in `sdkconfig` causes `W octal_psram: PSRAM ID read error: 0x0000001c` and an endless reboot loop — *and* Octal PSRAM claims `GPIO33–GPIO37`, directly colliding with `GPIO33` (the modem power MOSFET!). Using `CONFIG_SPIRAM_MODE_QUAD=y` fixes both the boot loop and the GPIO33 conflict.
4. **Sticky `"default"` APN**
   Sending `AT+CGDCONT=1,"IP","<apn>"` *after* the modem has already LTE-attached leaves CID 1 stuck on an unrouted `"default"` bearer (`+CGCONTRDP: 1,5,"default",...`) with empty DNS — `AT+CPING` works on the modem, the ESP32 gets an IP, and yet zero packets route to the internet. Fixing this required a proper **`AT+CFUN=0` → `AT+CGDCONT` → `AT+CGAUTH` → `AT+CFUN=1`** LTE re-attach sequence and enabling SoftAP NAPT via `esp_netif_napt_enable()`.
5. **DIP Switch Gotchas (`4G`, `USB`, `HUB`)**
   - `4G` DIP **ON** ORs `BAT_SET` directly onto `M2A`'s gate, forcing the SIM7670G permanently ON regardless of `GPIO33` (handy on USB power without a battery, fatal for battery standby).
   - `HUB` DIP **OFF** saves quiescent power in the car, *but* because the `CH343P` (`COM6`) sits downstream of the `CH334F` USB hub, you lose `COM6` flashing/monitoring until you flip `HUB` back **ON**.

---

## Hardware Architecture, Pin Mapping & Battery Life

### Onboard Peripherals (Fixed by Waveshare PCB)

| Peripheral | Signal | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **SIM7670G USB RNDIS** | USB D- / D+ | `GPIO19` / `GPIO20` | Native USB Host RNDIS Ethernet (`iot_usbh_rndis` wildcard IAD auto-detect) |
| **SIM7670G Main UART** | UART1 TX / RX | `GPIO18` / `GPIO17` | 115200 8N1 via TXB0104 level shifter (AT, GNSS `AT+CGNSSINFO`, SMS) |
| **SIM7670G Modem Ctrl** | DTR / RI | `GPIO45` / `GPIO40` | DTR held LOW (UART awake); RI input |
| **SIM7670G Power** | VVBAT MOSFET | `GPIO33` | **Active HIGH = Modem ON**, **LOW = OFF** (`FDC6333C` `M2A`/`M2B`) |
| **MAX17048 Battery IC** | I2C0 SDA / SCL | `GPIO3` / `GPIO2` | Internal PCB trace only (addr `0x36`: VCELL, SOC %, CRATE %/hr) |
| **WS2812B RGB LED** | DIN (`RGB_CTRL`) | `GPIO38` | Driven via ESP-IDF `rmt_tx` (GRB order, ~30 FPS breathing + Light Sleep orange pulse) |
| **Console / Flashing** | UART0 TX / RX | `GPIO43` / `GPIO44` | CH343P USB-UART bridge (downstream of `CH334F` hub) |

### External GY-521 (MPU-6050) Wiring (Header `P2` / `P3`)

| GY-521 Pin | ESP32-S3 Pin | Header Location | Function |
| :--- | :--- | :--- | :--- |
| **VCC** | `3V3` (`VCC3V3`) | Header `P3` pin 1 or 2 | 3.3 V power (safe 3.3 V I2C logic) |
| **GND** | `GND` | Header `P2` pin 1 or 19 | Common ground |
| **SDA** | **`GPIO1`** | Header `P2` pin 10 | `I2C_NUM_1` SDA (Free) |
| **SCL** | **`GPIO42`** | Header `P2` pin 9 | `I2C_NUM_1` SCL (Free) |
| **INT** | **`GPIO21`** | Header `P2` pin 11 | RTC GPIO for `EXT0` Deep/Light Sleep Wake-on-Motion (Free) |
| **AD0** | Unconnected / `GND` | — | 7-bit I2C address `0x68` |

### Recommended DIP Switch Settings

| Deployment | `4G` DIP | `USB` DIP | `HUB` DIP | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Bench (No 18650 battery)** | **ON** | **OFF** | **ON** | Keeps modem powered without `UV3V3` brownouts; `COM6` active |
| **In-Car Battery Deployment** | **OFF** | **OFF** | **OFF** | `GPIO33` cuts modem power in sleep; hub powered off for lowest draw |

### Estimated Battery Life (2500 mAh 18650, ~2200 mAh Usable)

| Scenario | Est. Avg Current | Est. Runtime |
| :--- | :---: | :---: |
| **Deep Sleep — LED Off** (`4G` OFF, `HUB` OFF) | ~2 – 5 mA | **~18 – 45 days** |
| **Light Sleep + 7 s Orange LED Pulse** (`4G` OFF, `HUB` OFF) | ~6 – 8 mA | **~11 – 15 days** |
| **Car Tracker Active Driving (Wi-Fi OFF after 2 min)** | ~150 – 210 mA | **~10 – 14 hours** |
| **WiFi Access Point Hotspot (Wi-Fi ON + 4G RNDIS + GNSS)** | ~270 – 410 mA | **~5.5 – 8 hours** |
| **Typical Car Use (1 hr drive/day + 23 hr Deep Sleep, no charger)** | ~250 – 300 mAh/day | **~7 – 9 days** |

---

## Flash Partition Scheme & PSRAM Configuration

Configured for **16 MB QIO Flash** (`partitions_16m_littlefs.csv`) and **2 MB Quad SPI PSRAM** (`ESP32-S3R2`):

| Partition | Type / Subtype | Offset | Size | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `nvs` | `data` / `nvs` | `0x00a000` | 24 KB | Wi-Fi, APN/auth, GNSS, mode, trip & admin credentials |
| `otadata` | `data` / `ota` | `0x010000` | 8 KB | Dual-OTA boot slot selection |
| `phy_init` | `data` / `phy` | `0x012000` | 4 KB | RF calibration data |
| `ota_0` | `app` / `ota_0` | `0x020000` | 4 MB | Primary firmware slot |
| `ota_1` | `app` / `ota_1` | `0x420000` | 4 MB | Secondary OTA firmware slot |
| `storage` | `data` / `littlefs` | `0x820000` | 7 MB | LittleFS volume (Web UI assets + `/spiffs/trip_queue.jsonl`) |
| `coredump` | `data` / `coredump` | `0xF20000` | 64 KB | Crash dump storage |

---

## Complete REST JSON API Reference

All endpoints (except `/api/login`) require HTTP Basic Auth (`esp32` / `12345678` by default).

| Method & Endpoint | Description |
| :--- | :--- |
| `POST /api/login` | Validate admin credentials |
| `POST /api/mode` | Switch overarching mode: `{"mode":"wifi_ap"}` or `{"mode":"car_tracker"}` |
| `GET /api/system` | Full system telemetry (CPU, heap, PSRAM, LittleFS, `device_mode`, Wi-Fi, RNDIS, battery, LED, IMU, clients) |
| `GET /api/system/hardware` | Detailed chip, PSRAM bus/size, flash mode, LittleFS & partition table dump |
| `POST /api/system/reboot` | Reboot ESP32-S3 |
| `POST /api/system/client_kick` | Disconnect a SoftAP client (`{"mac":"AA:BB:CC:DD:EE:FF"}`) |
| `GET /api/clients` | Connected Wi-Fi SoftAP clients (MAC, DHCP IP, RSSI, PHY mode, uptime) |
| `GET /api/network` | RNDIS status, signal, 4G AT telemetry (`CEREG`, `CGREG`, `CGATT`, `CPSI` RSRP/RSRQ, `ICCID`), LwIP NAPT/routing counters |
| `POST /api/network/ping` | Run ICMP ping diagnostic (`{"target":"1.1.1.1","count":4}`) |
| `POST /api/network/reconnect` | Trigger graceful RNDIS DHCP renew / reconnection |
| `GET /api/modem/info` | Manufacturer, model, revision, IMEI, IMSI, ICCID, UART1 status |
| `GET /api/modem/usb` | Enumerate connected USB Host devices (VID, PID, manufacturer, product, serial) |
| `POST /api/modem/at` | Execute AT command over UART1 (`{"cmd":"AT+CSQ","timeout_ms":4000}`) |
| `POST /api/modem/reset` | Soft (`{"hard":false}`) or hardware `GPIO33` (`{"hard":true}`) modem reset |
| `POST /api/modem/clear_apn` | Explicit SIM-swap APN flush (`AT+CFUN=0` → `AT+CGDCONT=1,"IP",""` → `AT+CFUN=1`) |
| `GET /api/sms` | List stored SMS messages and storage usage |
| `POST /api/sms/send` | Send SMS (`{"to":"+447700900123","text":"Hello"}`) |
| `POST /api/sms/delete` | Delete single (`{"index":1}`) or all (`{"all":true}`) SMS messages |
| `GET /api/location` | Current GNSS fix (`AT+CGNSSINFO`: fix mode 2D/3D, GPS/GLO/BDS/GAL SVs, PDOP/HDOP/VDOP) & history array |
| `POST /api/location/clear` | Clear stored GNSS history |
| `GET /api/battery` | MAX17048 battery voltage, percentage, charge/discharge rate, and state |
| `GET /api/led` / `POST /api/led` | Query or configure WS2812B LED (`enabled`, `brightness`, `manual_override`, `color_hex`, `flash`) |
| `GET /api/imu` | MPU-6050 pitch, roll, raw & linear acceleration, G-force, gyro, die temp |
| `POST /api/imu/calibrate` | Recalibrate MPU-6050 resting gyro bias (keep stationary) |
| `GET /api/trip` | Active trip summary, LittleFS queue stats, upload stats, and trip config |
| `POST /api/trip/config` | Update endpoint URL, API key, device ID, log interval, stillness timeout, `gps_drift_radius_m`, motion G threshold |
| `POST /api/trip/action` | Manual actions: `{"action":"start_trip"|"end_trip"|"push_now"|"clear_queue"}` |
| `GET /api/sleep_test` | 2-cycle sleep/wake test status, wake count, Wi-Fi idle countdown, and `light_sleep_pulse` setting |
| `POST /api/sleep_test` | `{"action":"start"|"reset"|"config","light_sleep_pulse":true}` |
| `GET /api/settings` / `POST /api/settings` | Read or update NVS-persisted Wi-Fi, Cellular APN/PAP/CHAP, GNSS, and admin settings |

---

## Self-Hosted PHP + SQLite Backend (`public_html/ingest.php`)

Drop [public_html/ingest.php](public_html/ingest.php) onto any PHP 8+ web host with `pdo_sqlite`:
- Master kill-switch at the top of the file: `const INGEST_ENABLED = true;` (returns `503` when `false`).
- Optional `X-API-Key` authentication.
- Stores trips and telemetry points in SQLite (`WAL` mode), provides a built-in dark HTML trip dashboard, and supports JSON & **GPX** track export.
- Successfully uploaded records (HTTP `2xx`) are immediately pruned from the ESP32-S3's LittleFS queue.

---

## Project Structure

```text
ESP32-S3-SIM7670G-4G-Tracker/
├── README.md
├── docs/screenshots/                  # Mocked Web UI previews
├── public_html/
│   └── ingest.php                     # Single-file PHP + SQLite trip ingest & GPX viewer
└── usb_cdc_4g_module/
    ├── main/
    │   └── app_main.c                 # Boot sequence, peripheral init, SoftAP & modem wiring
    ├── components/
    │   ├── board_peripherals/         # MAX17048 (I2C0), WS2812B (RMT), MPU-6050 (I2C1 + Light/Deep Sleep WoM)
    │   ├── modem_manager/             # USB RNDIS (iot_usbh_rndis + iot_eth) watchdog + UART1 AT/CGNSSINFO/SMS
    │   ├── trip_logger/               # Dual-mode controller, drift-immune trip engine, LittleFS queue & HTTP/HTTPS push
    │   └── web_wifi/                  # SoftAP + NAPT, LittleFS HTTP server, REST API & SPA Web UI
    ├── partitions_16m_littlefs.csv    # 16 MB Dual-OTA + 7 MB LittleFS partition table
    └── sdkconfig.defaults             # 16 MB QIO Flash, 2 MB Quad SPI PSRAM, UART0 console, LwIP NAPT & USB RNDIS
```

---

## Building & Flashing

Requires **ESP-IDF v5.5+**.

```powershell
cd usb_cdc_4g_module
idf.py set-target esp32s3
idf.py build
idf.py -p COM6 flash monitor
```

> **First-time flash note:** When switching from a 4 MB SPIFFS partition layout to the 16 MB Dual-OTA + LittleFS layout, run `idf.py -p COM6 erase-flash` once before `idf.py -p COM6 flash`.
