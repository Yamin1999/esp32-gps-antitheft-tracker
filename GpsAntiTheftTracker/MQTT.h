#pragma once

#include <mqtt_client.h>
#include "AmazonRootCA1Pem.h"
#include "Config.h"
#include "WifiClient.h"

// ESP-IDF's MQTT 3.1.1 client supports QoS 1 and handles MQTT PUBACKs.
// It runs its own task; only this tracker publishes on this connection.
static esp_mqtt_client_handle_t mqtt = nullptr;
static volatile bool mqttConnected = false;
static char trackerTopic[96];
static char mqttClientId[96];

static void mqttEvent(void *, esp_event_base_t, int32_t eventId,
                      void *eventData) {
  if (eventId == MQTT_EVENT_CONNECTED) {
    mqttConnected = true;
    Serial.println("MQTT connected");
  } else if (eventId == MQTT_EVENT_DISCONNECTED) {
    mqttConnected = false;
    Serial.println("MQTT disconnected");
  } else if (eventId == MQTT_EVENT_PUBLISHED) {
    const auto *event = static_cast<esp_mqtt_event_handle_t>(eventData);
    Serial.printf("MQTT QoS 1 PUBACK: messageId=%d\n", event->msg_id);
  }
}

static bool setupMqtt() {
  const char *suffix = TRACKER_DEVELOPMENT ? "/dev" : "";
  const int topicLen = snprintf(trackerTopic, sizeof(trackerTopic),
      "devices/%s/tracker%s", TRACKER_DEVICE_ID, suffix);
  const int idLen = snprintf(mqttClientId, sizeof(mqttClientId),
      "%s-tracker", TRACKER_DEVICE_ID);
  if (topicLen < 0 || topicLen >= static_cast<int>(sizeof(trackerTopic)) ||
      idLen < 0 || idLen >= static_cast<int>(sizeof(mqttClientId))) return false;

  Serial.printf("MQTT client ID: %s\n", mqttClientId);
  Serial.printf("MQTT tracker topic: %s\n", trackerTopic);

  esp_mqtt_client_config_t config = {};
  config.host = TRACKER_MQTT_BROKER;
  config.port = TRACKER_MQTT_PORT;
  config.transport = MQTT_TRANSPORT_OVER_SSL;
  config.protocol_ver = MQTT_PROTOCOL_V_3_1_1;
  config.client_id = mqttClientId;
  config.cert_pem = AMAZON_ROOT_CA_1_PEM;
  config.client_cert_pem = TRACKER_DEVICE_CERT;
  config.client_key_pem = TRACKER_DEVICE_PRIVATE_KEY;
  config.keepalive = 30;
  config.network_timeout_ms = 5000;
  config.message_retransmit_timeout = TRACKER_ALARM_MIN_INTERVAL_MS;
  // No Last Will, subscriptions, or application-level acknowledgement.
  mqtt = esp_mqtt_client_init(&config);
  if (!mqtt) return false;
  if (esp_mqtt_client_register_event(mqtt, MQTT_EVENT_ANY, mqttEvent, nullptr)
      != ESP_OK) return false;
  return esp_mqtt_client_start(mqtt) == ESP_OK;
}

static int publishTracker(const char *payload, int qos) {
  if (!mqtt || !mqttConnected || WiFi.status() != WL_CONNECTED) return -1;
  return esp_mqtt_client_publish(mqtt, trackerTopic, payload, 0, qos, 0);
}
