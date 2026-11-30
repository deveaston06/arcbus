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

void setup() {
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    Serial.begin(115200);
    bus.begin(SDA_PIN, SCL_PIN, 100000);
#elif defined(ARC_PLATFORM_ATTINY85)
    bus.beginMaster();
#endif

    uint8_t found = bus.runEnumeration(0x20, 0x47, 150);
#if !defined(ARC_PLATFORM_ATTINY85)
    Serial.printf("Enumerated %u slave(s)\n", found);
#else
    (void)found;
#endif
}

void loop() {
    bus.update();

    for (uint8_t i = 0; i < bus.getDeviceCount(); i++) {
        ARCDeviceRecord dev;
        if (bus.getDevice(i, dev) && dev.active) {
            uint8_t pingCmd = 0x10;
            bus.transmit(dev.assignedAddr, &pingCmd, 1);

            uint8_t reply[2] = {0};
            if (bus.request(dev.assignedAddr, reply, sizeof(reply)) >= sizeof(reply)) {
#if !defined(ARC_PLATFORM_ATTINY85)
                Serial.printf("Addr 0x%02X -> %02X %02X\n", dev.assignedAddr, reply[0], reply[1]);
#endif
            }
        }
    }

    delay(1000);
}