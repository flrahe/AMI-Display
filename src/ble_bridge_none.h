/*
 * Replacement for the BLE bridge library (ble-mqtt-bridge) on boards without
 * BLE_BRIDGE: same interface, but everything is a no-op.
 */
#pragma once

#include <Arduino.h>

class BleBridge
{
public:
    enum State : uint8_t
    {
        OFF,
        ADVERTISING,
        CONNECTED,
        READY
    };

    void begin(const char *, const char *) {}
    void loop() {}
    State state() const { return OFF; }
    bool ready() const { return false; }
    bool phoneMqttOk() const { return false; }
    bool publish(const char *, const char *, bool = false) { return false; }
    void openPairing(uint32_t = 60000) {}
    void closePairing() {}
    bool pairingOpen() const { return false; }
    uint32_t pairingSecondsLeft() const { return 0; }
    int32_t passkey() const { return -1; }
    const char *pairingResult() const { return nullptr; }
};

static BleBridge bleBridge;
