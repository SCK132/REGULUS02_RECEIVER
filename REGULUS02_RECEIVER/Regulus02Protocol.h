#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace Regulus02 {
constexpr uint8_t Magic = 0x52;
constexpr uint8_t Version = 2;
enum Kind : uint8_t { CommandKind = 1, TelemetryKind = 0x81, GnssKind = 0x82, ReceiverKind = 0x83 };

#pragma pack(push, 1)
struct Header { uint8_t size, kind, magic, version; };
struct Telemetry {
    uint32_t time;
    uint16_t telemetrySequence;
    uint8_t state;
    uint8_t subState;
    uint8_t operationMode;
    uint8_t resetReason;
    uint8_t failsafeReason;
    uint8_t motorState;
    uint8_t separationStatus;
    uint8_t benchMode;
    uint8_t batteryWarning;
    uint8_t powerLocked;
    uint8_t powerRecoveryReady;
    uint8_t checkpointError;
    uint8_t bootCheckpointState;
    uint8_t lastLowState;
    uint8_t lastLowSubState;
    uint16_t lastLowMillivolts;
    float batteryVoltage;
    float altitude;
    float pressure;
    float temperature;
    float accelX;
    float accelY;
    float accelZ;
    float gyroX;
    float gyroY;
    float gyroZ;
    float magX;
    float magY;
    float magZ;
    float heading;
    float goalDistance;
    uint8_t imuValid;
    uint8_t magValid;
    uint8_t baroValid;
    uint8_t goalConfigured;
    double goalLatitude;
    double goalLongitude;
};
struct Gnss {
    double latitude;
    double longitude;
    uint8_t satellites;
    uint8_t gnssValid;
    uint8_t gnssFix;
};
struct Command { uint8_t action; double latitude, longitude; };
struct Receiver { uint8_t resetReason; double latitude, longitude; uint8_t satellites, valid, fix; };
template<class Payload> struct Frame { Header header; Payload payload; uint8_t crc; };
struct TelemetryWithGnss { Telemetry telemetry; Gnss gnss; };
#pragma pack(pop)

static_assert(sizeof(Frame<Telemetry>) == 108, "telemetry layout");
static_assert(sizeof(Frame<TelemetryWithGnss>) == 127, "GPS layout");
static_assert(sizeof(Frame<Command>) == 22, "command layout");
static_assert(sizeof(Frame<Receiver>) == 25, "receiver layout");

inline uint8_t crc8(const uint8_t *data, size_t length) {
    uint8_t crc = 0;
    while (length--) {
        crc ^= *data++;
        for (unsigned bit = 0; bit < 8; ++bit) crc = (crc << 1) ^ ((crc & 0x80) ? 7 : 0);
    }
    return crc;
}

template<class Payload>
Frame<Payload> frame(Kind kind, const Payload &payload) {
    Frame<Payload> out{{sizeof(Frame<Payload>), kind, Magic, Version}, payload, 0};
    out.crc = crc8(reinterpret_cast<const uint8_t *>(&out), sizeof(out) - 1);
    return out;
}

inline bool valid(const uint8_t *data, size_t size, Kind kind, size_t expected) {
    return data && size == expected && data[0] == size && data[1] == kind &&
           data[2] == Magic && data[3] == Version && data[size - 1] == crc8(data, size - 1);
}
}
