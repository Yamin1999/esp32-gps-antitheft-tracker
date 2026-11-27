#pragma once

#include <WiFi.h>
#include "Config.h"

// Wi-Fi station mode with periodic reconnects. Credentials come from Secrets.h.

static void beginWifi() {
  WiFi.setSleep(false);
  WiFi.mode(WIFI_STA);
  WiFi.begin(TRACKER_WIFI_SSID, TRACKER_WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi SSID: ");
  Serial.println(TRACKER_WIFI_SSID);
}

static void maintainWifi() {
  static uint32_t lastAttemptMs = 0;
  static bool wasConnected = false;
  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected) {
    if (!wasConnected) Serial.println("Wi-Fi connected");
    wasConnected = true;
    return;
  }
  wasConnected = false;
  const uint32_t now = millis();
  if (now - lastAttemptMs >= 10000UL) {
    lastAttemptMs = now;
    WiFi.reconnect();
  }
}

