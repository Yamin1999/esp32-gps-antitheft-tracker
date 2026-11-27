#pragma once

#include "Secrets.h"

// Unique ID for this device. It forms the MQTT client ID and topic.
// Wi-Fi credentials, the MQTT broker, and the device certificate live in
// Secrets.h (copy Secrets.h.example).
#define TRACKER_DEVICE_ID "1234"
#define TRACKER_MQTT_PORT 8883

// 1 publishes to the "/dev" test topic; 0 publishes to the production topic.
#define TRACKER_DEVELOPMENT 1

// GPS module on ESP32 UART2.
#define TRACKER_GPS_RX_PIN 16
#define TRACKER_GPS_TX_PIN 17
#define TRACKER_GPS_BAUD 9600

// MPU6050 on the ESP32's otherwise unused I2C bus. Tune the provisional
// noise floors and stillness limits from this device's recorded CSV data.
#define TRACKER_MPU_SDA_PIN 21
#define TRACKER_MPU_SCL_PIN 22
#define TRACKER_MPU_ADDRESS 0x68
// 1 streams CSV measurements without theft alarms; 0 enables active detection.
#ifndef TRACKER_MEASUREMENT_MODE
#define TRACKER_MEASUREMENT_MODE 0  // 1 = Measurement, 0 = Active
#endif
// Serial GPS diagnostics. Keep off by default in Measurement Mode so its
// 100 Hz sensor CSV remains machine-readable.
#ifndef TRACKER_GPS_DEBUG
#define TRACKER_GPS_DEBUG 0
#endif
#define TRACKER_GPS_DEBUG_INTERVAL_MS 5000UL
// Higher than the GPS and Arduino loop tasks (both priority 1).
#define TRACKER_MPU_TASK_PRIORITY 2
#define TRACKER_STILL_GYRO_DPS 3.0f
#define TRACKER_STILL_ACCEL_DELTA_G 0.04f
#define TRACKER_CALIB_MAX_ACCEL_STD_G 0.04f
#define TRACKER_CALIB_MAX_GYRO_STD_DPS 1.0f
#define TRACKER_ACCEL_NOISE_FLOOR_G 0.03f
#define TRACKER_GYRO_NOISE_FLOOR_DPS 1.5f
#define TRACKER_NOISE_MULTIPLIER 8.0f
// After an alarm, find a stationary interval and calibrate a new baseline.
#define TRACKER_ALARM_COOLDOWN_MS 5000UL
#define TRACKER_RECOVERY_STABLE_MS 2000UL
#define TRACKER_SENSOR_RETRY_MS 5000UL
#define TRACKER_ALARM_MIN_INTERVAL_MS 60000UL
#define TRACKER_GPS_INTERVAL_MS 900000UL
// Measurement Mode always logs the existing 13-column 100 Hz CSV.
#if TRACKER_MEASUREMENT_MODE
#define TRACKER_ANTITHEFT_LOG_SAMPLES 1
#else
#define TRACKER_ANTITHEFT_LOG_SAMPLES 0
#endif
