#include <Arduino.h>
#include <ArduinoJson.h>
#include "Config.h"
#include "GpsTracker.h"
#include "AntiTheftDetector.h"
#include "MQTT.h"

static bool gpsReady = false;
static bool mqttReady = false;
static bool hasPublishedGps = false;
static bool hasPublishedFirstFix = false;
static uint32_t lastGpsPublishMs = 0;
#if !TRACKER_MEASUREMENT_MODE
static bool hasAttemptedAlarm = false;
static uint32_t lastAlarmAttemptMs = 0;
#endif

static const char *antiTheftStateName(AntiTheftState state) {
  switch (state) {
    case AntiTheftState::INITIALIZING: return "INITIALIZING";
    case AntiTheftState::CALIBRATING: return "CALIBRATING";
    case AntiTheftState::ARMED:
#if TRACKER_MEASUREMENT_MODE
      return "MEASURING";
#else
      return "ARMED";
#endif
    case AntiTheftState::ALARM_PENDING: return "ALARM_LATCHED";
    case AntiTheftState::SENSOR_FAULT: return "SENSOR_FAULT";
  }
  return "UNKNOWN";
}

static void logFirmwareStatus() {
  static uint32_t lastLogMs = 0;
  static bool hasLogged = false;
  const uint32_t now = millis();
  if (hasLogged && now - lastLogMs < 5000UL) return;
  hasLogged = true;
  lastLogMs = now;
  const AntiTheftState sensorState = antiTheftState();
#if TRACKER_MEASUREMENT_MODE
  const char *eventStatus = "disabled";
#else
  TheftEvent pendingEvent;
  const char *eventStatus = peekTheftEvent(pendingEvent) ? "queued" :
      sensorState == AntiTheftState::ALARM_PENDING ? "submitted" : "none";
#endif
  Serial.printf("Tracker %lu ms: MPU=%s event=%s GPS=%s WiFi=%s MQTT=%s\n",
                static_cast<unsigned long>(now),
                antiTheftStateName(sensorState), eventStatus,
                gpsReady ? "task-started" : "failed",
                WiFi.status() == WL_CONNECTED ? "connected" : "disconnected",
                mqttReady && mqttConnected ? "connected" : "disconnected");
}

#if TRACKER_GPS_DEBUG
static void logGpsDebug() {
  static bool hasLogged = false;
  static uint32_t lastLogMs = 0;
  static uint32_t lastNmeaChars = 0;
  const uint32_t now = millis();
  if (hasLogged && now - lastLogMs < TRACKER_GPS_DEBUG_INTERVAL_MS) return;
  hasLogged = true;
  lastLogMs = now;

  GpsSnapshot snapshot = {};
  if (!gpsReady || !readGpsSnapshot(snapshot)) {
    Serial.println("GPS debug: waiting for GPS task snapshot");
    return;
  }
  const uint32_t snapshotAgeMs = now - snapshot.capturedAtMs;
  const bool fresh = snapshotAgeMs <= 3000UL;
  const bool fix = fresh && snapshot.fixValid;
  char satellites[16] = "n/a";
  char hdop[16] = "n/a";
  char locationAge[16] = "n/a";
  char speed[20] = "n/a";
  char position[48] = "null";
  if (fresh && snapshot.satellitesValid)
    snprintf(satellites, sizeof(satellites), "%lu",
             static_cast<unsigned long>(snapshot.satellites));
  if (fresh && snapshot.hdopValid)
    snprintf(hdop, sizeof(hdop), "%.2f", snapshot.hdop);
  if (fresh && snapshot.locationSeen)
    snprintf(locationAge, sizeof(locationAge), "%lu ms",
             static_cast<unsigned long>(snapshot.locationAgeMs));
  if (fix) {
    snprintf(position, sizeof(position), "%.6f,%.6f",
             snapshot.latitude, snapshot.longitude);
    if (snapshot.speedValid)
      snprintf(speed, sizeof(speed), "%.2f", snapshot.speedKmph);
  }
  const uint32_t newChars = snapshot.nmeaChars - lastNmeaChars;
  lastNmeaChars = snapshot.nmeaChars;
  Serial.printf("GPS debug: fix=%s satsUsed=%s HDOP=%s pos=%s "
                "locAge=%s speedKmph=%s UTC=%s NMEAchars=%lu (+%lu) "
                "fixSentences=%lu checksumFails=%lu snapshotAge=%lu ms\n",
                fix ? "valid" : "no-fix", satellites, hdop, position,
                locationAge, speed,
                fresh && snapshot.timeValid ? snapshot.timestamp : "n/a",
                static_cast<unsigned long>(snapshot.nmeaChars),
                static_cast<unsigned long>(newChars),
                static_cast<unsigned long>(snapshot.sentencesWithFix),
                static_cast<unsigned long>(snapshot.failedChecksums),
                static_cast<unsigned long>(snapshotAgeMs));
}
#endif

#if !TRACKER_MEASUREMENT_MODE
static void publishPendingAlarm() {
  TheftEvent event;
  if (!mqttReady || !mqttConnected || WiFi.status() != WL_CONNECTED ||
      !peekTheftEvent(event)) return;
  const uint32_t now = millis();
  if (hasAttemptedAlarm && now - lastAlarmAttemptMs < TRACKER_ALARM_MIN_INTERVAL_MS)
    return;

  // Rate-limit attempts, including a write that fails after reaching the wire.
  hasAttemptedAlarm = true;
  lastAlarmAttemptMs = now;
  static const char payload[] = "{\"info\":\"alarm\",\"type\":\"VANDALIZATION\"}";
  const int messageId = publishTracker(payload, 1);
  if (messageId >= 0) {
    // ESP-MQTT retains QoS 1 packets until MQTT PUBACK. This removes only
    // the detector's separate RAM event record, not an application ACK.
    acknowledgeTheftEvent();
    Serial.printf("MQTT QoS 1 alarm submitted: messageId=%d %s %s\n",
                  messageId, trackerTopic, payload);
  } else {
    Serial.printf("MQTT QoS 1 alarm publish failed: %s\n", trackerTopic);
  }
}
#endif

static void publishGpsIfDue() {
  if (!gpsReady || !mqttReady || !mqttConnected ||
      WiFi.status() != WL_CONNECTED) return;
  GpsSnapshot snapshot = {};
  if (!readGpsSnapshot(snapshot)) return;

  // A stopped GPS task must never leave its last coordinates looking live.
  if (millis() - snapshot.capturedAtMs > 3000UL) snapshot.fixValid = false;
  const uint32_t now = millis();
  if (hasPublishedGps &&
      !(snapshot.fixValid && !hasPublishedFirstFix) &&
      now - lastGpsPublishMs < TRACKER_GPS_INTERVAL_MS) return;

  StaticJsonDocument<128> doc;
  doc["info"] = "gps";
  doc["fixValid"] = snapshot.fixValid;
  if (snapshot.fixValid) {
    doc["latitude"] = snapshot.latitude;
    doc["longitude"] = snapshot.longitude;
  } else {
    doc["latitude"] = nullptr;
    doc["longitude"] = nullptr;
  }
  char payload[128];
  const size_t length = serializeJson(doc, payload, sizeof(payload));
  if (doc.overflowed() || length == 0 || length >= sizeof(payload) - 1) {
    Serial.println("GPS payload did not fit the MQTT buffer");
    return;
  }
  // Do not create routine GPS samples while disconnected. ESP-MQTT retains
  // accepted QoS 1 packets in RAM until MQTT PUBACK or outbox expiry.
  const int messageId = publishTracker(payload, 1);
  if (messageId >= 0) {
    hasPublishedGps = true;
    if (snapshot.fixValid) hasPublishedFirstFix = true;
    lastGpsPublishMs = millis();
    Serial.printf("MQTT QoS 1 GPS submitted: messageId=%d %s %s\n",
                  messageId, trackerTopic, payload);
  } else {
    Serial.printf("MQTT QoS 1 GPS publish failed: %s\n", trackerTopic);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("Tracker boot: Serial 115200 baud");
#if TRACKER_MEASUREMENT_MODE
  Serial.println("Tracker mode: MEASUREMENT (alarms disabled)");
#else
  Serial.println("Tracker mode: ACTIVE");
#endif
  gpsReady = beginGps();
  if (!gpsReady) Serial.println("GPS task initialization failed");
  if (!beginAntiTheft()) Serial.println("MPU6050 task initialization failed");
  beginWifi();
  mqttReady = setupMqtt();
  if (!mqttReady) Serial.println("MQTT initialization failed");
}

void loop() {
  logFirmwareStatus();
#if TRACKER_GPS_DEBUG
  logGpsDebug();
#endif
  maintainWifi();
#if !TRACKER_MEASUREMENT_MODE
  publishPendingAlarm();
#endif
  publishGpsIfDue();
  delay(20);
}
