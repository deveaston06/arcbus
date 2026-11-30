#include <Arduino.h>
#include "arc_bus.h"

#if defined(ARC_PLATFORM_ESP32)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 21;
static constexpr uint8_t SCL_PIN = 22;
static constexpr int8_t ALERT_PIN = 4;
#elif defined(ARC_PLATFORM_RP2040)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 4;
static constexpr uint8_t SCL_PIN = 5;
static constexpr int8_t ALERT_PIN = 2;
#elif defined(ARC_PLATFORM_ATTINY85)
ARCBus bus;
static constexpr int8_t ALERT_PIN = 1; // PB1
#endif

void setup() {
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    Serial.begin(115200);
    bus.begin(SDA_PIN, SCL_PIN, 100000);
    bus.setRetryParameters(3, 15);
#elif defined(ARC_PLATFORM_ATTINY85)
    bus.beginMaster();
    bus.setRetryAndTimingParameters(3, 15, 6, 1350);
#endif

    // Shared ALERT line used for retry pacing and debounced hot-plug enumeration
    bus.attachAlertPin(ALERT_PIN);
    bus.enableHotPlugAlert(ALERT_PIN, 20, 0x20, 0x47);

    // Initial bus scan (waits 150 ms in Round 2 for staggered non-arbitrating nodes)
    bus.runEnumeration(0x20, 0x47, 150);

    // Example: persist the first enumerated device's address in its EEPROM
    ARCDeviceRecord firstDev;
    if (bus.getDevice(0, firstDev) && firstDev.active) {
        bus.savePersistentSlave(firstDev.assignedAddr, firstDev.udid);
        // To clear later without rebinding: bus.undoPersistentSlave(firstDev.assignedAddr, firstDev.udid);
        // To reset a single node back to 0x55: bus.resetOneSlave(firstDev.assignedAddr, firstDev.udid);
    }
}

void loop() {
    // Automatically debounces ALERT LOW and calls enumerateUnassigned() on hot-plug
    bus.update();
}