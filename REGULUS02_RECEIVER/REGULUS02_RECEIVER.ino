#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_arduino_version.h>
#include "Regulus02Protocol.h"

namespace {
constexpr uint8_t RadioChannel = 1;
constexpr int ReceiveLed = 2;  // Freenove ESP32-WROVER
constexpr uint8_t BroadcastAddress[] = {255, 255, 255, 255, 255, 255};
constexpr size_t TelemetrySize = sizeof(Regulus02::Frame<Regulus02::Telemetry>);
constexpr size_t GnssSize = sizeof(Regulus02::Frame<Regulus02::TelemetryWithGnss>);
constexpr size_t CommandSize = sizeof(Regulus02::Frame<Regulus02::Command>);

struct RadioPacket {
    uint8_t size;
    uint8_t bytes[GnssSize];
};

QueueHandle_t radioQueue = nullptr;
uint8_t commandBuffer[CommandSize]{};
size_t commandBytes = 0;
bool radioReady = false;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void receiveRadio(const esp_now_recv_info_t *, const uint8_t *bytes, int size) {
#else
void receiveRadio(const uint8_t *, const uint8_t *bytes, int size) {
#endif
    if (!radioQueue || size < 0) return;
    if (!Regulus02::valid(bytes, size, Regulus02::TelemetryKind, TelemetrySize) &&
        !Regulus02::valid(bytes, size, Regulus02::GnssKind, GnssSize)) return;

    RadioPacket packet{};
    packet.size = static_cast<uint8_t>(size);
    memcpy(packet.bytes, bytes, size);
    xQueueSend(radioQueue, &packet, 0);
}

bool startRadio() {
    if (!WiFi.mode(WIFI_STA) ||
        esp_wifi_set_channel(RadioChannel, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
        esp_now_init() != ESP_OK) return false;

    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, BroadcastAddress, sizeof(BroadcastAddress));
    peer.channel = RadioChannel;
    peer.ifidx = WIFI_IF_STA;
    return esp_now_add_peer(&peer) == ESP_OK &&
           esp_now_register_recv_cb(receiveRadio) == ESP_OK;
}

bool forwardTelemetry() {
    RadioPacket packet{};
    if (xQueueReceive(radioQueue, &packet, 0) != pdTRUE) return false;
    Serial.write(packet.bytes, packet.size);
    return true;
}

void forwardCommands() {
    while (Serial.available() > 0) {
        const auto byte = static_cast<uint8_t>(Serial.read());
        if (commandBytes == 0 && byte != CommandSize) continue;
        commandBuffer[commandBytes++] = byte;
        if (commandBytes < CommandSize) continue;

        if (Regulus02::valid(commandBuffer, CommandSize, Regulus02::CommandKind, CommandSize)) {
            esp_now_send(BroadcastAddress, commandBuffer, CommandSize);
            commandBytes = 0;
        } else {
            size_t next = 1;
            while (next < CommandSize && commandBuffer[next] != CommandSize) ++next;
            commandBytes = CommandSize - next;
            memmove(commandBuffer, commandBuffer + next, commandBytes);
        }
    }
}

void sendReceiverStatus() {
    const Regulus02::Receiver status{static_cast<uint8_t>(esp_reset_reason()), 0, 0, 0, 0, 0};
    const auto packet = Regulus02::frame(Regulus02::ReceiverKind, status);
    Serial.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}
}

void setup() {
    Serial.begin(115200);
    pinMode(ReceiveLed, OUTPUT);
    radioQueue = xQueueCreate(16, sizeof(RadioPacket));
    radioReady = radioQueue && startRadio();
}

void loop() {
    const uint32_t now = millis();
    static uint32_t lastStatusMs = 0;
    static uint32_t lastPacketMs = 0;
    if (now - lastStatusMs >= 1000) {
        lastStatusMs = now;
        sendReceiverStatus();
    }
    if (radioReady) {
        for (int i = 0; i < 8 && forwardTelemetry(); ++i) lastPacketMs = now;
        forwardCommands();
    }
    const bool ledOn = radioReady ? lastPacketMs != 0 && now - lastPacketMs < 50
                                  : (now / 250) % 2 != 0;
    digitalWrite(ReceiveLed, ledOn ? HIGH : LOW);
    delay(1);
}
