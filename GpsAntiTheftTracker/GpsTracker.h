#pragma once

#include <Arduino.h>

struct GpsSnapshot {
  uint32_t capturedAtMs;
  bool fixValid;
  bool locationSeen;
  uint32_t locationAgeMs;
  double latitude;
  double longitude;
  bool timeValid;
  char timestamp[21]; // ISO 8601 UTC, e.g. 2026-10-20T12:34:56Z
  bool satellitesValid;
  uint32_t satellites;
  bool hdopValid;
  double hdop;
  bool speedValid;
  double speedKmph;
  uint32_t nmeaChars;
  uint32_t sentencesWithFix;
  uint32_t failedChecksums;
};

bool beginGps();
bool readGpsSnapshot(GpsSnapshot &snapshot);

