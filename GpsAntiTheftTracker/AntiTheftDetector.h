#pragma once

#include <Arduino.h>

enum class AntiTheftState : uint8_t {
  INITIALIZING,
  CALIBRATING,
  ARMED,
  ALARM_PENDING,
  SENSOR_FAULT
};

struct TheftEvent {
  uint32_t detectedAtMs;
  float accelDeviationG;
  float gyroDeviationDps;
  float accelThresholdG;
  float gyroThresholdDps;
};

bool beginAntiTheft();
AntiTheftState antiTheftState();
uint32_t antiTheftAlarmAtMs();
bool peekTheftEvent(TheftEvent &event);
void acknowledgeTheftEvent();
