#include <Arduino.h>
#include "arc_bus.h"

#if defined(ARC_PLATFORM_ESP32)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 21;
static constexpr uint8_t SCL_PIN = 22;
#elif defined(ARC_PLATFORM_RP2040)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 4;
static constexpr uint8_t SCL_PIN = 5;
#elif defined(ARC_PLATFORM_ATTINY85)
ARCBus bus;
#endif

static const uint8_t MY_UDID[ARC_UDID_SIZE] = {
    0xA1, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x42, 0x9F
};

static volatile uint8_t lastAppByte = 0;

void handleAppReceive(int numBytes) {
    (void)numBytes;
    TwoWire* port = bus.getPort();
    while (port->available()) {
        uint8_t b = static_cast<uint8_t>(port->read());
        // Ignore ARP command bytes (0x01..0x06) if app shares bus callbacks
        if (b > ARC_CMD_UNDO_PERSISTENT) {
            lastAppByte = b;
        }
    }
}

void handleAppRequest() {
    TwoWire* port = bus.getPort();
    uint8_t payload[2] = { lastAppByte, 0x5A };
    port->write(payload, sizeof(payload));
}

void setup() {
    bus.setUDID(MY_UDID);
    bus.onReceive(handleAppReceive);
    bus.onRequest(handleAppRequest);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    bus.begin(SDA_PIN, SCL_PIN, ARC_ADDR_DEFAULT, false, 100000);
#elif defined(ARC_PLATFORM_ATTINY85)
    bus.setRetryAndTimingParameters(3, 15, 6, 1350);
    bus.beginSlave(ARC_ADDR_DEFAULT, false);
#endif
}

void loop() {
    bus.update();
}