# MQTT protocol

The tracker connects to AWS IoT Core with MQTT 3.1.1 over mutual TLS on port 8883. Its client ID is `<deviceId>-tracker`, where `deviceId` is `TRACKER_DEVICE_ID` in `Config.h`.

## Topic

GPS and alarm messages both publish to one topic:

| `TRACKER_DEVELOPMENT` | Topic |
| --- | --- |
| `0` (production) | `devices/<deviceId>/tracker` |
| `1` (testing, default) | `devices/<deviceId>/tracker/dev` |

The tracker only publishes. It makes no subscriptions and sets no Last Will.

## GPS message (QoS 1)

The first valid fix after boot is published immediately. After that, the current fix state is published every 15 minutes. A no-fix sample may be sent right after connecting.

Valid fix:

```json
{"info":"gps","fixValid":true,"latitude":12.3456,"longitude":45.6789}
```

No fix:

```json
{"info":"gps","fixValid":false,"latitude":null,"longitude":null}
```

Coordinates are decimal degrees. A location is reported as a fix only if it is at most 3 s old, finite, within geographic bounds, and not `(0, 0)`. Otherwise `fixValid` is `false` and both coordinates are `null`. The payload carries no timestamp, so use the receive time on the backend.

## Alarm message (QoS 1)

In Active Mode (`TRACKER_MEASUREMENT_MODE 0`), a detected motion event sends:

```json
{"info":"alarm","type":"VANDALIZATION"}
```

The firmware tries at most one alarm publish per 60 s. Events that occur while the device is offline or rate-limited wait in an 8-entry RAM queue. There is no "alarm cleared" message. Measurement Mode never sends alarms.

## Delivery guarantees

- The ESP-MQTT client keeps QoS 1 packets in a RAM outbox until the broker sends a PUBACK, and retransmits them if needed. A PUBACK means the broker received the message, not that the backend processed it.
- QoS 1 can deliver duplicates, especially around reconnects. Consumers should deduplicate.
- Routine GPS samples are not queued while disconnected. All queues are in RAM and are lost on power failure.

## AWS IoT policy

The device certificate's policy needs:

- `iot:Connect` on `client/<deviceId>-tracker`
- `iot:Publish` on `topic/devices/<deviceId>/tracker` (or `.../tracker/dev`)

No `iot:Subscribe` or `iot:Receive` permission is required.
