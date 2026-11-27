#include "GpsTracker.h"

#include <TinyGPS++.h>
#include <math.h>
#include "Config.h"

// A dedicated task keeps reading NMEA from UART2 while the Arduino loop task
// is busy with Wi-Fi/TLS/MQTT operations.
static HardwareSerial gpsSerial(2);
static TinyGPSPlus gps;
static QueueHandle_t snapshotQueue = nullptr;

static void gpsTask(void *) {
  for (;;) {
    while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

    GpsSnapshot snapshot = {};
    snapshot.capturedAtMs = millis();
    const double lat = gps.location.lat();
    const double lon = gps.location.lng();
    snapshot.locationSeen = gps.location.isValid();
    snapshot.locationAgeMs = gps.location.age();
    snapshot.fixValid = snapshot.locationSeen &&
        snapshot.locationAgeMs <= 3000UL &&
        isfinite(lat) && isfinite(lon) &&
        lat >= -90.0 && lat <= 90.0 &&
        lon >= -180.0 && lon <= 180.0 &&
        !(lat == 0.0 && lon == 0.0);
    if (snapshot.fixValid) {
      snapshot.latitude = lat;
      snapshot.longitude = lon;
    }

    snapshot.timeValid = gps.date.isValid() && gps.time.isValid() &&
        gps.date.age() <= 5000UL && gps.time.age() <= 5000UL;
    if (snapshot.timeValid) {
      snprintf(snapshot.timestamp, sizeof(snapshot.timestamp),
          "%04u-%02u-%02uT%02u:%02u:%02uZ",
          static_cast<unsigned>(gps.date.year()),
          static_cast<unsigned>(gps.date.month()),
          static_cast<unsigned>(gps.date.day()),
          static_cast<unsigned>(gps.time.hour()),
          static_cast<unsigned>(gps.time.minute()),
          static_cast<unsigned>(gps.time.second()));
    }

    snapshot.satellitesValid = gps.satellites.isValid() &&
        gps.satellites.age() <= 5000UL;
    if (snapshot.satellitesValid) snapshot.satellites = gps.satellites.value();

    snapshot.hdopValid = gps.hdop.isValid() &&
        gps.hdop.age() <= 5000UL && isfinite(gps.hdop.hdop());
    if (snapshot.hdopValid) snapshot.hdop = gps.hdop.hdop();

    snapshot.speedValid = snapshot.fixValid && gps.speed.isValid() &&
        gps.speed.age() <= 5000UL && isfinite(gps.speed.kmph());
    if (snapshot.speedValid) snapshot.speedKmph = gps.speed.kmph();

    snapshot.nmeaChars = gps.charsProcessed();
    snapshot.sentencesWithFix = gps.sentencesWithFix();
    snapshot.failedChecksums = gps.failedChecksum();

    xQueueOverwrite(snapshotQueue, &snapshot);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

bool beginGps() {
  gpsSerial.setRxBufferSize(4096);
  gpsSerial.begin(TRACKER_GPS_BAUD, SERIAL_8N1, TRACKER_GPS_RX_PIN, TRACKER_GPS_TX_PIN);
  snapshotQueue = xQueueCreate(1, sizeof(GpsSnapshot));
  if (!snapshotQueue) return false;
  return xTaskCreate(gpsTask, "gps-task", 4096, nullptr, 1, nullptr) == pdPASS;
}

bool readGpsSnapshot(GpsSnapshot &snapshot) {
  return snapshotQueue && xQueuePeek(snapshotQueue, &snapshot, 0) == pdTRUE;
}

