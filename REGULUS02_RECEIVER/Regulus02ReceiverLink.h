#pragma once

#include "Regulus02Protocol.h"
#include <atomic>
#include <esp_now.h>
#include <esp_wifi.h>

namespace Regulus02 {
class ReceiverLink {
public:
    bool acceptTelemetry(const uint8_t *bytes, size_t size) {
        received_.fetch_add(1, std::memory_order_relaxed);
        if (valid(bytes, size, TelemetryKind, sizeof(Frame<Telemetry>)) ||
            valid(bytes, size, GnssKind, sizeof(Frame<TelemetryWithGnss>))) return true;
        rejected_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    void recordQueueDrop() { queueDrops_.fetch_add(1, std::memory_order_relaxed); }
    void recordForward() { ++forwarded_; }

    void acknowledge(const uint8_t *vehicleMac, const uint8_t *bytes, uint32_t now) {
        if (ackAttempted_ && now - lastAckAttemptMs_ < 500) return;
        ackAttempted_ = true;
        lastAckAttemptMs_ = now;

        LinkAck ack{};
        const uint8_t *payload = bytes + sizeof(Header);
        memcpy(&ack.vehicleTimeMs, payload + offsetof(Telemetry, time), sizeof(ack.vehicleTimeMs));
        memcpy(&ack.telemetrySequence, payload + offsetof(Telemetry, telemetrySequence), sizeof(ack.telemetrySequence));
        memcpy(ack.vehicleMac, vehicleMac, sizeof(ack.vehicleMac));
        const auto packet = frame(LinkAckKind, ack);
        constexpr uint8_t broadcast[] = {255, 255, 255, 255, 255, 255};
        if (esp_now_send(broadcast, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet)) == ESP_OK) {
            ++ackQueued_;
        } else {
            ++ackFailed_;
        }
    }

    Frame<RadioStatus> status(esp_err_t initError) const {
        uint8_t channel = 0;
        wifi_second_chan_t secondary;
        esp_wifi_get_channel(&channel, &secondary);
        return frame(RadioStatusKind, RadioStatus{
            channel, initError,
            received_.load(std::memory_order_relaxed),
            rejected_.load(std::memory_order_relaxed),
            queueDrops_.load(std::memory_order_relaxed),
            forwarded_, ackQueued_, ackFailed_
        });
    }

private:
    std::atomic<uint32_t> received_{0};
    std::atomic<uint32_t> rejected_{0};
    std::atomic<uint32_t> queueDrops_{0};
    uint32_t forwarded_ = 0;
    uint32_t ackQueued_ = 0;
    uint32_t ackFailed_ = 0;
    uint32_t lastAckAttemptMs_ = 0;
    bool ackAttempted_ = false;
};
}
