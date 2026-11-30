# ARCBus

A cross-platform Arduino I2C bus library with **UDID-based address resolution**, **two-round enumeration** (arbitrated Round 1 + gated stagger Round 2 for non-arbitrating nodes), **shared `ALERT` hot-plugging**, and **opt-in EEPROM persistence** for **ESP32**, **RP2040**, and **ATtiny85**.

---

## Features

* **Single-Codebase Multi-MCU Support:** Targets ESP32, RP2040, and ATtiny85 using compile-time architecture guards in `arc_bus.h` and `arc_bus.cpp`.
* **UDID-Based Address Resolution:** Assigns dynamic slave addresses (`0x08..0x77`, excluding default `0x55`) by matching each slave's 9-byte `ARC_UDID_SIZE` identifier.
* **Two-Round Enumeration:**
* **Round 1:** Polls `ARC_ADDR_DEFAULT` (`0x55`) immediately for slaves capable of standard bus contention/arbitration.
* **Round 2:** Broadcasts `ARC_CMD_ENABLE_STAGGER_ARP` (`0x01`) to `0x55` for non-arbitrating ATtiny85 slaves that wait a UDID-derived stagger delay before asserting `ALERT` and answering UDID requests.


* **Hot-Plug & Retry `ALERT` Line:** Open-drain `ALERT` signaling with debounced `LOW` detection, automatic `enumerateUnassigned()` scans, and retry backoff when the address pool is full or a device is still booting.
* **Opt-In EEPROM Persistence:** Independently persist a slave's 9-byte UDID and/or resolved I2C address, with explicit master commands (`ARC_CMD_SAVE_PERSISTENT` and `ARC_CMD_UNDO_PERSISTENT`) plus single-node or full-bus resets (`ARC_CMD_RESET_ONE`, `ARC_CMD_RESET_ALL`).

---

## Repository Layout

```text
arcbus/
├── include/
│   └── arc_bus.h
├── src/
│   └── arc_bus.cpp
├── examples/
│   ├── simple_master/
│   ├── simple_slave/
│   ├── full_master/
│   └── full_slave/
├── library.json
├── README.md
└── .gitignore

```

---

## Hardware & Wiring Notes

* **Default ARP Address:** `ARC_ADDR_DEFAULT` is `0x55`. Avoid assigning `0x55` as a dynamic address.
* **Open-Drain `ALERT` Line:** `ALERT` is driven `LOW` to assert and released to Hi-Z (`INPUT`) to deassert. Connect an external pull-up resistor to your logic rail (`3.3V` or `5V`, matching the lowest-voltage device on the bus).
* **ATtiny85 Pin Indexing:** `attachAlertPin()` and `enableHotPlugAlert()` manipulate `DDRB` and `PORTB` on ATtiny85—pass the `PORTB` bit number (`0..5`) corresponding to your physical pin.
* **EEPROM Offsets:** Keep `eepromAddrOffset` (1 byte) and `eepromUdidOffset` (9 bytes) in non-overlapping regions of EEPROM/flash emulation.

---

## Protocol Commands (`ARCArpCommand`)

| Command | Value | Payload | Behavior |
| --- | --- | --- | --- |
| `ARC_CMD_ENABLE_STAGGER_ARP` | `0x01` | `[0x01]` | Arms non-arbitrating ATtiny85 stagger timer for Round 2 |
| `ARC_CMD_ASSIGN_ADDR` | `0x02` | `[0x02][UDID 9B][addr 1B]` | Assigns `addr` to matching unresolved slave and releases `ALERT` |
| `ARC_CMD_RESET_ALL` | `0x03` | `[0x03]` | Resets slaves back to `0x55` (`_addressResolved = false`) and asserts `ALERT` |
| `ARC_CMD_RESET_ONE` | `0x04` | `[0x04][UDID 9B]` | Resets a single matching slave back to `0x55` and asserts `ALERT` |
| `ARC_CMD_SAVE_PERSISTENT` | `0x05` | `[0x05][UDID 9B]` | Saves the matching slave's current resolved address to EEPROM |
| `ARC_CMD_UNDO_PERSISTENT` | `0x06` | `[0x06][UDID 9B]` | Clears the stored address in EEPROM without rebinding the live address |

---

## Quick Start (PlatformIO)

Add `ARCBus` to your `platformio.ini` (via Git URL before publishing or Registry handle after `pio pkg publish`):

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
lib_deps =
    https://github.com/deveaston06/arcbus.git

[env:pico]
platform = raspberrypi
board = pico
framework = arduino
lib_deps =
    https://github.com/deveaston06/arcbus.git

[env:attiny85]
platform = atmelavr
board = attiny85
framework = arduino
lib_deps =
    https://github.com/deveaston06/arcbus.git

```

---

## Usage Examples

### 1. Simplest Master & Slave (No EEPROM, With User Callbacks)

#### Master

```cpp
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

    bus.runEnumeration(0x20, 0x47, 150);
}

void loop() {
    bus.update();

    for (uint8_t i = 0; i < bus.getDeviceCount(); i++) {
        ARCDeviceRecord dev;
        if (bus.getDevice(i, dev) && dev.active) {
            uint8_t cmd = 0x10;
            bus.transmit(dev.assignedAddr, &cmd, 1);

            uint8_t buf[2] = {0};
            if (bus.request(dev.assignedAddr, buf, sizeof(buf)) >= sizeof(buf)) {
#if !defined(ARC_PLATFORM_ATTINY85)
                Serial.printf("0x%02X -> %02X %02X\n", dev.assignedAddr, buf[0], buf[1]);
#endif
            }
        }
    }

    delay(1000);
}

```

#### Slave

```cpp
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

static volatile uint8_t lastValue = 0;

void onReceiveCb(int numBytes) {
    (void)numBytes;
    TwoWire* port = bus.getPort();
    while (port->available()) {
        uint8_t b = static_cast<uint8_t>(port->read());
        if (b > ARC_CMD_UNDO_PERSISTENT) {
            lastValue = b;
        }
    }
}

void onRequestCb() {
    bus.getPort()->write(lastValue);
}

void setup() {
    bus.setUDID(MY_UDID);
    bus.onReceive(onReceiveCb);
    bus.onRequest(onRequestCb);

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

```

---

### 2. Full-Featured Master & Slave (Hot-Plug, Callbacks, Persistent UDID & Persistent Address)

#### Master

```cpp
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

    bus.attachAlertPin(ALERT_PIN);
    bus.enableHotPlugAlert(ALERT_PIN, 20, 0x20, 0x47);
    bus.runEnumeration(0x20, 0x47, 150);

    ARCDeviceRecord dev0;
    if (bus.getDevice(0, dev0) && dev0.active) {
        bus.savePersistentSlave(dev0.assignedAddr, dev0.udid);
    }
}

void loop() {
    bus.update();
}

```

#### Slave

```cpp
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

static constexpr int EEPROM_ADDR_OFFSET = 0;
static constexpr int EEPROM_UDID_OFFSET = 1; // 9 bytes: offsets 1..9

static const uint8_t FALLBACK_UDID[ARC_UDID_SIZE] = {
    0xB2, 0x10, 0x00, 0x00, 0x00, 0x02, 0x00, 0x19, 0x7A
};

static volatile uint8_t stateByte = 0;

void onSlaveReceive(int numBytes) {
    (void)numBytes;
    TwoWire* port = bus.getPort();
    while (port->available()) {
        uint8_t b = static_cast<uint8_t>(port->read());
        if (b > ARC_CMD_UNDO_PERSISTENT) {
            stateByte = b;
        }
    }
}

void onSlaveRequest() {
    bus.getPort()->write(stateByte);
}

void setup() {
    bus.attachAlertPin(ALERT_PIN);
    bus.onReceive(onSlaveReceive);
    bus.onRequest(onSlaveRequest);

#if defined(ARC_PLATFORM_ATTINY85)
    bus.setRetryAndTimingParameters(3, 15, 6, 1350);
#endif

    // Persistent UDID
    bus.enablePersistentUdid(EEPROM_UDID_OFFSET);
    uint8_t udid[ARC_UDID_SIZE];
    if (!bus.loadPersistentUdid(udid)) {
        bus.setUDID(FALLBACK_UDID);
        bus.savePersistentUdid(FALLBACK_UDID);
    }

    // Persistent Slave Address (opt-in via ARC_CMD_SAVE_PERSISTENT)
    bus.enablePersistentAddress(EEPROM_ADDR_OFFSET);
    uint8_t addr = bus.loadPersistentAddress(ARC_ADDR_DEFAULT);
    bool resolved = (addr != ARC_ADDR_DEFAULT);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    bus.begin(SDA_PIN, SCL_PIN, addr, resolved, 100000);
#elif defined(ARC_PLATFORM_ATTINY85)
    bus.beginSlave(addr, resolved);
#endif

    if (!resolved) {
        bus.assertAlert();
    }
}

void loop() {
    bus.update();
}

```

---

## License

MIT License. See `LICENSE` for details.