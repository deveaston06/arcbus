#include <Arduino.h>
#include "arc_bus.h"

#if defined(ARC_PLATFORM_ESP32)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 21;
static constexpr uint8_t SCL_PIN = 22;
static constexpr int8_t ALERT_PIN = 4;
static constexpr int EEPROM_ADDR_OFFSET = 0;
static constexpr int EEPROM_UDID_OFFSET = 1; // 9 bytes: 1..9
#elif defined(ARC_PLATFORM_RP2040)
ARCBus bus(&Wire);
static constexpr uint8_t SDA_PIN = 4;
static constexpr uint8_t SCL_PIN = 5;
static constexpr int8_t ALERT_PIN = 2;
static constexpr int EEPROM_ADDR_OFFSET = 0;
static constexpr int EEPROM_UDID_OFFSET = 1;
#elif defined(ARC_PLATFORM_ATTINY85)
ARCBus bus;
static constexpr int8_t ALERT_PIN = 1; // PB1
static constexpr int EEPROM_ADDR_OFFSET = 0;
static constexpr int EEPROM_UDID_OFFSET = 1;
#endif

// Fallback UDID used only if EEPROM does not yet hold a valid UDID
static const uint8_t DEFAULT_UDID[ARC_UDID_SIZE] = {
    0xB2, 0x10, 0x00, 0x00, 0x00, 0x02, 0x00, 0x19, 0x7A
};

static volatile uint8_t counterByte = 0;

void onSlaveReceive(int numBytes) {
    (void)numBytes;
    TwoWire* port = bus.getPort();
    while (port->available()) {
        uint8_t b = static_cast<uint8_t>(port->read());
        if (b > ARC_CMD_UNDO_PERSISTENT) {
            counterByte = b;
        }
    }
}

void onSlaveRequest() {
    bus.getPort()->write(counterByte);
}

void setup() {
    bus.attachAlertPin(ALERT_PIN);
    bus.onReceive(onSlaveReceive);
    bus.onRequest(onSlaveRequest);

#if defined(ARC_PLATFORM_ATTINY85)
    bus.setRetryAndTimingParameters(3, 15, 6, 1350);
#endif

    // 1. Load or provision persistent UDID (non-overlapping EEPROM offsets)
    bus.enablePersistentUdid(EEPROM_UDID_OFFSET);
    uint8_t activeUdid[ARC_UDID_SIZE];
    if (!bus.loadPersistentUdid(activeUdid)) {
        bus.setUDID(DEFAULT_UDID);
        bus.savePersistentUdid(DEFAULT_UDID);
    }

    // 2. Load persistent slave address if previously saved via ARC_CMD_SAVE_PERSISTENT
    // Note: ARC_CMD_ASSIGN_ADDR does NOT auto-save to EEPROM; only ARC_CMD_SAVE_PERSISTENT does.
    bus.enablePersistentAddress(EEPROM_ADDR_OFFSET);
    uint8_t startAddr = bus.loadPersistentAddress(ARC_ADDR_DEFAULT);
    bool resolved = (startAddr != ARC_ADDR_DEFAULT);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    bus.begin(SDA_PIN, SCL_PIN, startAddr, resolved, 100000);
#elif defined(ARC_PLATFORM_ATTINY85)
    bus.beginSlave(startAddr, resolved);
#endif

    // Assert ALERT if unresolved so a hot-plug master can discover this node
    if (!resolved) {
        bus.assertAlert();
    }
}

void loop() {
    bus.update();
}