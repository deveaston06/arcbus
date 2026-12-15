#ifndef ARC_BUS_H
#define ARC_BUS_H

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>

#define ARC_UDID_SIZE        9
#define ARC_ADDR_DEFAULT     0x55
#define ARC_PROBE_GAP_MS     5
#define ARC_ENUM_WINDOW_MS 800   // must exceed the slaves' MAX_STAGGER_MS
#define ARC_ENUM_MIN_MS 30       // settle time, runEnumeration() only
#define ARC_RELAY_MS 100
#define ARC_NEWROUND_SETTLE_MS 2
#define ARC_CONFIRM_US 500
#define ARC_VERIFY_TIMEOUT_MS 30
#define ARC_MAX_COLLISION_ROUNDS 4

typedef void (*ARCIdleHook)();

enum ARCAssignResult : uint8_t {
    ARC_ASSIGN_OK,
    ARC_ASSIGN_IDLE,    // nobody answered
    ARC_ASSIGN_FAILED,  // collision, or the new address never answered
    ARC_ASSIGN_FULL
};

#if defined(__AVR_ATtiny85__)
  #define ARC_PLATFORM_ATTINY85 1
  #define ARC_MAX_ARP_DEVICES  4
  #define ARC_RX_BUF_SIZE      12
#elif defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  #define ARC_PLATFORM_ESP32    1
  #define ARC_MAX_ARP_DEVICES  16
  #define ARC_RX_BUF_SIZE      32
  #define ARC_EEPROM_SIZE      64
#elif defined(ARDUINO_ARCH_RP2040) || defined(TARGET_RP2040) || defined(PICO_RP2040)
  #define ARC_PLATFORM_RP2040   1
  #define ARC_MAX_ARP_DEVICES  16
  #define ARC_RX_BUF_SIZE      32
  #define ARC_EEPROM_SIZE      64
#else
  #error "ARCBus: Unsupported target MCU. Supported targets: ATtiny85, ESP32, RP2040."
#endif

#if defined(ARC_PLATFORM_ATTINY85)
  #define ARC_MAX_RESERVATIONS 1
#else
  #define ARC_MAX_RESERVATIONS 16
#endif

struct ARCReservation {
    uint8_t udid[ARC_UDID_SIZE];
    uint8_t addr;
    bool active;
};

enum ARCArpCommand : uint8_t {
    ARC_CMD_ENABLE_STAGGER_ARP  = 0x01,
    ARC_CMD_ASSIGN_ADDR         = 0x02,
    ARC_CMD_RESET_ALL           = 0x03,
    ARC_CMD_RESET_ONE           = 0x04,
    ARC_CMD_SAVE_PERSISTENT     = 0x05,
    ARC_CMD_UNDO_PERSISTENT     = 0x06,
};

struct ARCDeviceRecord {
    uint8_t udid[ARC_UDID_SIZE];
    uint8_t assignedAddr;
    bool active;
};

class ARCBus {
private:
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    TwoWire* _wirePort;
    uint8_t _sdaPin;
    uint8_t _sclPin;
    uint32_t _frequency;
#elif defined(ARC_PLATFORM_ATTINY85)
    // ATtiny85 uses Wire directly and keeps RAM usage minimal
#endif

    int8_t _alertPin;
    uint8_t _retryCount;
    uint32_t _debounceMs;
    bool _isSlave;
#if defined(ARC_PLATFORM_ATTINY85)
    uint8_t _slotMs;
    uint16_t _slotPoolMs;
#endif

    uint8_t _localUdid[ARC_UDID_SIZE];

    // Optional EEPROM persistence state
    bool _eepromUdidEnabled;
    int _eepromUdidOffset;

    bool _eepromAddrEnabled;
    int _eepromAddrOffset;

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    bool _eepromBegun;
    bool ensureEepromBegun(size_t eepromSize);
#endif 

    uint8_t _slaveAddr;
    bool _addressResolved;

#if defined(ARC_PLATFORM_ATTINY85)
    // Gated stagger state (armed only after ARC_CMD_ENABLE_STAGGER_ARP)
    bool _staggerArmed;
    bool _staggerReady;
    uint16_t _nodeStaggerTargetMs;
    uint32_t _staggerStartMs;
    uint8_t _staggerRound;
#endif

    // Optional hot-plug ALERT state
    int8_t _hotPlugAlertPin;
    uint32_t _hotPlugDebounceMs;
    uint32_t _alertLowSinceMs;
    bool _alertTimingActive;
    bool _hotPlugTriggeredForLow;
    uint8_t _hotPlugAddrStart;
    uint8_t _hotPlugAddrEnd;
    uint16_t _hotPlugRetryIntervalMs;

    ARCDeviceRecord _devices[ARC_MAX_ARP_DEVICES];
    uint8_t _deviceCount;

    static volatile uint8_t _rxBuf[ARC_RX_BUF_SIZE];
    static volatile size_t _rxLen;
    static volatile bool _rxFlag;

    void (*_userOnReceive)(int);
    void (*_userOnRequest)();

    static void onReceiveISR(int numBytes);
    static void onRequestISR();


#if defined(ARC_PLATFORM_ATTINY85)
    uint16_t computeStaggerDelayMs(uint8_t round) const;
#endif
    void rebindSlaveAddress(uint8_t addr);
    uint8_t allocateAddress(uint8_t startAddr, uint8_t endAddr);
    void saveSlaveAddrToEEPROM(uint8_t addr);
    ARCAssignResult assignNextUnassignedSlave(uint8_t addrStart, uint8_t addrEnd);
    bool isValidUdid(const uint8_t candidate[ARC_UDID_SIZE]) const;

    ARCReservation _reservations[ARC_MAX_RESERVATIONS];
    bool isAddrInUse(uint8_t addr) const;
    bool isAddrReserved(uint8_t addr) const;

    ARCIdleHook _idleHook;
    void runHook();
    void waitMs(uint16_t ms);
    bool probeOnce(uint8_t address);
    bool waitForAddress(uint8_t address, uint16_t timeoutMs);
    bool readUdidOnce(uint8_t out[ARC_UDID_SIZE]);
    void sendEnableStagger(uint8_t round);
    bool alertReleased() const;
    uint8_t enumerateCore(uint8_t addrStart, uint8_t addrEnd, uint16_t windowMs, uint16_t minMs);

public:
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    explicit ARCBus(TwoWire* wirePort = &Wire);

    void begin(uint8_t sdaPin, uint8_t sclPin, uint32_t frequency = 100000);
    void begin(uint8_t sdaPin, uint8_t sclPin, uint8_t slaveAddress = ARC_ADDR_DEFAULT, bool alreadyResolved = false, uint32_t frequency = 100000);
#elif defined(ARC_PLATFORM_ATTINY85)
    ARCBus();

    void beginMaster();
    void beginSlave(uint8_t slaveAddress = ARC_ADDR_DEFAULT, bool alreadyResolved = false);
#endif

    void attachAlertPin(int8_t pin);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    void setRetryParameters(uint8_t retries, uint32_t debounceMs);
    void enableHotPlugAlert(int8_t pin, uint32_t debounceMs = 20,
                            uint8_t addrStart = 0x10, uint8_t addrEnd = 0x70);
#elif defined(ARC_PLATFORM_ATTINY85)
    void setRetryAndTimingParameters(uint8_t retries, uint32_t debounceMs, uint8_t slotMs = 6, uint16_t slotPoolMs = 1350);
    void enableHotPlugAlert(int8_t pin, uint32_t debounceMs = 20,
                        uint8_t addrStart = 0x20, uint8_t addrEnd = 0x47);
#endif

    void assertAlert();
    void releaseAlert();

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    void enablePersistentUdid(int udidOffset, size_t eepromSize = ARC_EEPROM_SIZE);
    bool loadPersistentUdid(uint8_t outUdid[ARC_UDID_SIZE]);
    void savePersistentUdid(const uint8_t udid[ARC_UDID_SIZE]);

    // Opt-in persistent slave address storage
    void enablePersistentAddress(int eepromOffset = 0, size_t eepromSize = ARC_EEPROM_SIZE);
    uint8_t loadPersistentAddress(uint8_t fallbackAddr = ARC_ADDR_DEFAULT);
    void clearPersistentAddressInEEPROM();
#elif defined(ARC_PLATFORM_ATTINY85)
    void enablePersistentUdid(int udidOffset);
    bool loadPersistentUdid(uint8_t outUdid[ARC_UDID_SIZE]);
    void savePersistentUdid(const uint8_t udid[ARC_UDID_SIZE]);

    void enablePersistentAddress(int eepromOffset = 0);
    uint8_t loadPersistentAddress(uint8_t fallbackAddr = ARC_ADDR_DEFAULT);
    void clearPersistentAddressInEEPROM();
#endif

    void setUDID(const uint8_t udid[ARC_UDID_SIZE]);

    bool forgetDevice(uint8_t assignedAddr);
    bool reserveAddress(const uint8_t udid[ARC_UDID_SIZE], uint8_t addr);
    void releaseReservation(const uint8_t udid[ARC_UDID_SIZE]);
    void clearReservations();
    uint8_t getReservedAddress(const uint8_t udid[ARC_UDID_SIZE]) const; // 0x00 if none
    uint8_t applyReservations();

    uint8_t resetAllSlave();
    uint8_t resetOneSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]);
    uint8_t savePersistentSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]);
    uint8_t undoPersistentSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    uint8_t runEnumeration(uint8_t addrStart = 0x10, uint8_t addrEnd = 0x70, uint16_t windowMs = ARC_ENUM_WINDOW_MS);
    uint8_t enumerateUnassigned(uint8_t addrStart = 0x10, uint8_t addrEnd = 0x70, uint16_t windowMs = ARC_ENUM_WINDOW_MS);
#elif defined(ARC_PLATFORM_ATTINY85)
    uint8_t runEnumeration(uint8_t addrStart = 0x20, uint8_t addrEnd = 0x47, uint16_t windowMs = ARC_ENUM_WINDOW_MS);
    uint8_t enumerateUnassigned(uint8_t addrStart = 0x20, uint8_t addrEnd = 0x47, uint16_t windowMs = ARC_ENUM_WINDOW_MS);
#endif

    uint8_t getDeviceCount() const { return _deviceCount; }
    bool getDevice(uint8_t index, ARCDeviceRecord& out) const;

    uint8_t transmit(uint8_t address, const uint8_t* data, size_t len);
    uint8_t request(uint8_t address, uint8_t* buffer, size_t len);

    bool probe(uint8_t address, uint8_t attempts = 0); // 0 uses the retry count
    uint8_t refreshDevices(); // returns how many were removed

    void update();
    void onReceive(void (*handler)(int));
    void onRequest(void (*handler)());
    void setIdleHook(ARCIdleHook hook);

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    TwoWire* getPort() { return _wirePort; }
#elif defined(ARC_PLATFORM_ATTINY85)
    TwoWire* getPort() { return &Wire; }
#endif

    bool isResolved() const { return _addressResolved; }
    uint8_t getSlaveAddress() const { return _slaveAddr; }
    static size_t copyLastRx(uint8_t* dst, size_t maxLen);
};

#endif // ARC_BUS_H