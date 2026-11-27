# ESP32 GPS Anti-Theft Tracker

ESP32 firmware that reports GPS location and detects tampering or theft with an MPU6050 accelerometer/gyroscope. It publishes both to AWS IoT Core over MQTT with mutual TLS.

- **GPS telemetry**: publishes the first valid fix right after boot, then the current fix state every 15 minutes (MQTT QoS 1).
- **Motion alarm**: calibrates a stationary baseline. Sustained acceleration or rotation away from that baseline raises an alarm (QoS 1, at most one per minute).
- **Self-recovery**: after an alarm the detector waits for the device to be still again, recalibrates, and re-arms. Sensor faults are retried automatically.
- **Measurement mode**: streams a 100 Hz CSV of raw and derived sensor values for tuning thresholds. A Python tool plots and records it.

## Hardware

| Part | Connection |
| --- | --- |
| ESP32 dev board (`esp32dev`) | — |
| GPS module (NMEA, 9600 baud) | GPS TX → GPIO16 (RX2), GPS RX → GPIO17 (TX2, optional) |
| MPU6050 (I2C, address `0x68`) | SDA → GPIO21, SCL → GPIO22 |

Connect a common ground and a suitable supply for each module. Pins and timings are set in [`Config.h`](GpsAntiTheftTracker/Config.h).

## Repository layout

```
GpsAntiTheftTracker/         Arduino sketch (folder name matches the .ino)
  GpsAntiTheftTracker.ino    Main loop: Wi-Fi, MQTT, GPS publish, alarm publish
  Config.h                   Device ID, pins, thresholds, modes
  Secrets.h.example          Template for Wi-Fi, broker, and device certificate
  GpsTracker.*               FreeRTOS task that parses NMEA into snapshots
  AntiTheftDetector.*        FreeRTOS task: MPU6050 sampling, calibration, detection
  MQTT.h                     ESP-MQTT client over TLS (QoS 1)
  WifiClient.h               Wi-Fi connect and reconnect
  AmazonRootCA1Pem.h         Public Amazon Root CA 1
tools/sensor_lab.py          Live plot and labelled CSV recorder
docs/MQTT_PROTOCOL.md        Topics and payload format
```

## Build and flash

Dependencies:

- Arduino ESP32 core **2.0.17**. It bundles WiFi, Wire, and ESP-MQTT (`mqtt_client.h`).
- [TinyGPSPlus](https://github.com/mikalhart/TinyGPSPlus) 1.0.3
- [ArduinoJson](https://arduinojson.org/) 6.x or 7.x. Version 7 prints a deprecation warning for `StaticJsonDocument`, but the build succeeds.

Steps:

1. Copy `GpsAntiTheftTracker/Secrets.h.example` to `GpsAntiTheftTracker/Secrets.h`. Fill in your Wi-Fi credentials, AWS IoT endpoint, device certificate, and private key. `Secrets.h` is git-ignored.
2. Set `TRACKER_DEVICE_ID` in `Config.h`.
3. In AWS IoT, attach a policy to the device certificate that allows `iot:Connect` for client ID `<TRACKER_DEVICE_ID>-tracker` and `iot:Publish` on the tracker topic.
4. Open the `GpsAntiTheftTracker` folder in the Arduino IDE (or add it to a PlatformIO project), select an ESP32 board, and upload.
5. Open the Serial Monitor at **115200 baud**.

## Configuration

| Setting in `Config.h` | Default | Meaning |
| --- | --- | --- |
| `TRACKER_DEVELOPMENT` | `1` | `1` publishes to `.../tracker/dev`; `0` publishes to `.../tracker` |
| `TRACKER_MEASUREMENT_MODE` | `0` | `0` = Active (alarms on); `1` = Measurement (100 Hz CSV, alarms off) |
| `TRACKER_GPS_DEBUG` | `0` | `1` prints a `GPS debug:` line every `TRACKER_GPS_DEBUG_INTERVAL_MS` |
| `TRACKER_GPS_INTERVAL_MS` | 15 min | Routine GPS publish interval |
| `TRACKER_ALARM_MIN_INTERVAL_MS` | 60 s | Minimum time between alarm publish attempts |
| `TRACKER_NOISE_MULTIPLIER`, `*_NOISE_FLOOR_*` | — | Detection thresholds, derived from calibration noise |

## How detection works

1. **Calibrate**: collect 500 stationary samples at 100 Hz (5 s), then compute a baseline and the noise on each axis.
2. **Arm**: thresholds are `max(noise floor, multiplier × measured noise)` for acceleration and rotation.
3. **Detect**: a sample is suspicious if its deviation from the baseline exceeds a threshold. 20 suspicious samples out of the last 30 latch an alarm.
4. **Recover**: after a 5 s cooldown, wait for 2 s of stillness, recalibrate, and re-arm.

The detector senses motion and tilt only. Tune thresholds on the mounted device, because vibration from the surroundings differs between installations.

## Tuning with the Sensor Lab

Flash with `TRACKER_MEASUREMENT_MODE 1` and `TRACKER_GPS_DEBUG 0`, then run:

```sh
pip install -r tools/requirements.txt
python3 tools/sensor_lab.py --port /dev/ttyUSB0
```

Pick a scenario, press **Start REC**, perform the activity, and press **Stop REC**. Each recording is saved as its own CSV in `recordings/`.

## Serial diagnostics

With `TRACKER_GPS_DEBUG 1`, a line like this prints every 5 s:

```
GPS debug: fix=no-fix satsUsed=0 HDOP=n/a pos=null ... NMEAchars=1250 (+500) ...
```

- `NMEAchars` increasing but `fix=no-fix`: data is arriving, but the receiver has no position yet. Move it to a spot with a clear view of the sky.
- `NMEAchars=0 (+0)`: check GPS power, the TX → GPIO16 wire, common ground, and 9600 baud.
- `MQTT QoS 1 PUBACK: messageId=...`: the broker acknowledged that publish.

## MQTT

See [docs/MQTT_PROTOCOL.md](docs/MQTT_PROTOCOL.md) for the topic layout, payloads, and delivery guarantees.
