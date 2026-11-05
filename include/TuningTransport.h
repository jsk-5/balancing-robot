#pragma once

#include <Arduino.h>
#include <TuningProtocol.h>
#include <esp_spp_api.h>

struct TuningCommand
{
    uint32_t session; // 0 = USB, otherwise the unique Bluetooth connection generation.
    uint32_t generation;
    uint32_t receivedMs;
    char line[80];
};

class TuningTransport
{
    struct Output
    {
        uint32_t session;
        char line[512];
    };
    QueueHandle_t commands = nullptr;
    QueueHandle_t serialOutput = nullptr;
    QueueHandle_t wirelessOutput = nullptr;
    std::atomic<uint32_t> stopGeneration{0};
    std::atomic<bool> stopRequested{false};
    struct Received
    {
        uint32_t session;
        uint16_t length;
        uint8_t bytes[512];
    };
    QueueHandle_t wirelessInput = nullptr;
    std::atomic<bool> bluetoothRequested{true};
    std::atomic<bool> startupComplete{false};
    std::atomic<bool> sppReady{false};
    std::atomic<int> bluetoothState{0}; // 0 off, 1 on, -1 startup failure.
    std::atomic<uint32_t> connectionHandle{0};
    std::atomic<uint32_t> sessionCounter{0};
    std::atomic<bool> congested{false};
    std::atomic<int> writeResult{0};
    static void sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *parameter);
    static void taskEntry(void *context);
    void run();
    void receive(tuning::LineParser &parser, char character, uint32_t session);

public:
    tuning::WirelessLease lease;
    bool begin();
    bool next(TuningCommand &command);
    bool takeStop() { return stopRequested.exchange(false); }
    bool valid(const TuningCommand &command, uint32_t nowMs) const;
    bool send(const char *line, uint32_t session);
    bool broadcast(const char *line);
    void setBluetooth(bool enabled) { bluetoothRequested.store(enabled); }
    int radioState() const { return bluetoothState.load(); }
};

extern TuningTransport tuningTransport;
