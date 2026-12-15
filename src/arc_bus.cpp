#include "arc_bus.h"
#include <string.h>

volatile uint8_t ARCBus::_rxBuf[ARC_RX_BUF_SIZE];
volatile size_t ARCBus::_rxLen = 0;
volatile bool ARCBus::_rxFlag = false;

static ARCBus* activeInstance = nullptr;

#if defined(ARC_PLATFORM_ESP32)
ARCBus::ARCBus(TwoWire* wirePort)
    :   _wirePort(wirePort),
        _sdaPin(21),
        _sclPin(22),
        _frequency(100000),
        _alertPin(-1),
        _retryCount(3),
        _debounceMs(20),
        _isSlave(false),
        _eepromUdidEnabled(false),
        _eepromUdidOffset(0),
        _eepromAddrEnabled(false),
        _eepromAddrOffset(0),
        _eepromBegun(false),
        _slaveAddr(ARC_ADDR_DEFAULT),
        _addressResolved(false),
        _hotPlugAlertPin(-1),
        _hotPlugDebounceMs(20),
        _alertLowSinceMs(0),
        _alertTimingActive(false),
        _hotPlugTriggeredForLow(false),
        _hotPlugAddrStart(0x10),
        _hotPlugAddrEnd(0x70),
        _hotPlugRetryIntervalMs(2000),
        _deviceCount(0),
        _userOnReceive(nullptr),
        _userOnRequest(nullptr)
#elif defined(ARC_PLATFORM_RP2040)
ARCBus::ARCBus(TwoWire* wirePort)
    :   _wirePort(wirePort),
        _sdaPin(0),
        _sclPin(1),
        _frequency(100000),
        _alertPin(-1),
        _retryCount(3),
        _debounceMs(20),
        _isSlave(false),
        _eepromUdidEnabled(false),
        _eepromUdidOffset(0),
        _eepromAddrEnabled(false),
        _eepromAddrOffset(0),
        _eepromBegun(false),
        _slaveAddr(ARC_ADDR_DEFAULT),
        _addressResolved(false),
        _hotPlugAlertPin(-1),
        _hotPlugDebounceMs(20),
        _alertLowSinceMs(0),
        _alertTimingActive(false),
        _hotPlugTriggeredForLow(false),
        _hotPlugAddrStart(0x10),
        _hotPlugAddrEnd(0x70),
        _hotPlugRetryIntervalMs(2000),
        _deviceCount(0),
        _userOnReceive(nullptr),
        _userOnRequest(nullptr)
#elif defined(ARC_PLATFORM_ATTINY85)
ARCBus::ARCBus()
    :   _alertPin(-1),
        _retryCount(3),
        _debounceMs(20),
        _isSlave(false),
        _slotMs(6),
        _slotPoolMs(600),
        _eepromUdidEnabled(false),
        _eepromUdidOffset(0),
        _eepromAddrEnabled(false),
        _eepromAddrOffset(0),
        _slaveAddr(ARC_ADDR_DEFAULT),
        _addressResolved(false),
        _staggerArmed(false),
        _staggerReady(false),
        _nodeStaggerTargetMs(0),
        _staggerStartMs(0),
        _hotPlugAlertPin(-1),
        _hotPlugDebounceMs(20),
        _alertLowSinceMs(0),
        _alertTimingActive(false),
        _hotPlugTriggeredForLow(false),
        _hotPlugAddrStart(0x20),
        _hotPlugAddrEnd(0x47),
        _hotPlugRetryIntervalMs(2000),
        _deviceCount(0),
        _userOnReceive(nullptr),
        _userOnRequest(nullptr)
#endif
{
    memset(_localUdid, 0, sizeof(_localUdid));
    memset(_devices, 0, sizeof(_devices));
    memset(_reservations, 0, sizeof(_reservations));
    _idleHook = nullptr;
    activeInstance = this;
}

#if defined(ARC_PLATFORM_ESP32) 
void ARCBus::begin(uint8_t sdaPin, uint8_t sclPin, uint32_t frequency) {
    _isSlave = false;
    _sdaPin = sdaPin;
    _sclPin = sclPin;
    _frequency = frequency;
    activeInstance = this;

    _wirePort->end();
    _wirePort->begin((int)_sdaPin, (int)_sclPin, _frequency);
}

void ARCBus::begin(uint8_t sdaPin, uint8_t sclPin, uint8_t slaveAddress, bool alreadyResolved, uint32_t frequency) {
    _isSlave = true;
    _sdaPin = sdaPin;
    _sclPin = sclPin;
    _frequency = frequency;
    _slaveAddr = slaveAddress;
    _addressResolved = alreadyResolved;
    activeInstance = this;

    _wirePort->end();
    _wirePort->begin(_slaveAddr, (int)_sdaPin, (int)_sclPin, _frequency);
    _wirePort->onReceive(onReceiveISR);
    _wirePort->onRequest(onRequestISR);
}
#elif defined(ARC_PLATFORM_RP2040)
void ARCBus::begin(uint8_t sdaPin, uint8_t sclPin, uint32_t frequency) {
    _isSlave = false;
    _sdaPin = sdaPin;
    _sclPin = sclPin;
    _frequency = frequency;
    activeInstance = this;

    _wirePort->end();
    _wirePort->setSDA(_sdaPin);
    _wirePort->setSCL(_sclPin);
    _wirePort->begin();
    _wirePort->setClock(_frequency);
}

void ARCBus::begin(uint8_t sdaPin, uint8_t sclPin, uint8_t slaveAddress, bool alreadyResolved, uint32_t frequency) {
    _isSlave = true;
    _sdaPin = sdaPin;
    _sclPin = sclPin;
    _frequency = frequency;
    _slaveAddr = slaveAddress;
    _addressResolved = alreadyResolved;
    activeInstance = this;

    _wirePort->end();
    _wirePort->setSDA(_sdaPin);
    _wirePort->setSCL(_sclPin);
    _wirePort->begin(_slaveAddr);
    _wirePort->setClock(_frequency);
    _wirePort->onReceive(onReceiveISR);
    _wirePort->onRequest(onRequestISR);
}
#elif defined(ARC_PLATFORM_ATTINY85)
void ARCBus::beginMaster() {
    _isSlave = false;
    activeInstance = this;
    Wire.begin();
}

void ARCBus::beginSlave(uint8_t slaveAddress, bool alreadyResolved) {
    _isSlave = true;
    _slaveAddr = slaveAddress;
    _addressResolved = alreadyResolved;
    _staggerArmed = false;
    _staggerReady = alreadyResolved;
    _staggerRound = 0xFF;
    activeInstance = this;

    Wire.begin(_slaveAddr);
    Wire.onReceive(onReceiveISR);
    Wire.onRequest(onRequestISR);
}
#endif

void ARCBus::rebindSlaveAddress(uint8_t addr) {
    _slaveAddr = addr;
    activeInstance = this;
#if defined(ARC_PLATFORM_ESP32)
    _wirePort->end();
    _wirePort->begin(_slaveAddr, (int)_sdaPin, (int)_sclPin, _frequency);
    _wirePort->onReceive(onReceiveISR);
    _wirePort->onRequest(onRequestISR);
#elif defined(ARC_PLATFORM_RP2040)
    _wirePort->end();
    _wirePort->setSDA(_sdaPin);
    _wirePort->setSCL(_sclPin);
    _wirePort->begin(_slaveAddr);
    _wirePort->setClock(_frequency);
    _wirePort->onReceive(onReceiveISR);
    _wirePort->onRequest(onRequestISR);
#elif defined(ARC_PLATFORM_ATTINY85)
    Wire.end();
    Wire.begin(_slaveAddr);
    Wire.onReceive(onReceiveISR);
    Wire.onRequest(onRequestISR);
#endif
}

void ARCBus::attachAlertPin(int8_t pin) {
    _alertPin = pin;
    if (_alertPin >= 0) {
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        pinMode(_alertPin, INPUT);
#elif defined(ARC_PLATFORM_ATTINY85)
        DDRB &= ~(1 << _alertPin);
        PORTB &= ~(1 << _alertPin);
#endif
    }
}

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
void ARCBus::setRetryParameters(uint8_t retries, uint32_t debounceMs) {
    _retryCount = retries;
    _debounceMs = debounceMs;
}
#elif defined(ARC_PLATFORM_ATTINY85)
void ARCBus::setRetryAndTimingParameters(uint8_t retries, uint32_t debounceMs, uint8_t slotMs, uint16_t slotPoolMs) {
    _retryCount = retries;
    _debounceMs = debounceMs;
    _slotMs = (slotMs == 0) ? 1 : slotMs;
    _slotPoolMs = (slotPoolMs < _slotMs) ? _slotMs : slotPoolMs;
}
#endif

#if defined(ARC_PLATFORM_ATTINY85)
uint16_t ARCBus::computeStaggerDelayMs(uint8_t round) const {
    uint16_t slotCount = _slotPoolMs / _slotMs;
    if (slotCount == 0) slotCount = 1;
    uint16_t serialLow = ((uint16_t)_localUdid[6] << 8) | _localUdid[7];
    if (round != 0) {
        serialLow ^= ((uint16_t)_localUdid[4] << 8) | _localUdid[5];
        serialLow += (uint16_t)round * 0x9E37u;
        serialLow ^= serialLow >> 7;
        serialLow *= 0x2F6Bu;
        serialLow ^= serialLow >> 9;
    }
    return ((serialLow % slotCount) + 1) * _slotMs;
}
#endif

void ARCBus::enableHotPlugAlert(int8_t pin, uint32_t debounceMs,
                                uint8_t addrStart, uint8_t addrEnd) {
    _hotPlugAlertPin = pin;
    _hotPlugDebounceMs = debounceMs;
    _hotPlugAddrStart = addrStart;
    _hotPlugAddrEnd = addrEnd;
    _alertTimingActive = false;
    _hotPlugTriggeredForLow = false;
    if (_hotPlugAlertPin >= 0) {
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        pinMode(_hotPlugAlertPin, INPUT);
#elif defined(ARC_PLATFORM_ATTINY85)
        DDRB &= ~(1 << _hotPlugAlertPin);
        PORTB &= ~(1 << _hotPlugAlertPin);
#endif
    }
}

void ARCBus::assertAlert() {
    if (_alertPin < 0) return;
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    digitalWrite(_alertPin, LOW);
    pinMode(_alertPin, OUTPUT);
#elif defined(ARC_PLATFORM_ATTINY85)
    PORTB &= ~(1 << _alertPin);
    DDRB |= (1 << _alertPin);
#endif
}

void ARCBus::releaseAlert() {
    if (_alertPin < 0) return;
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    pinMode(_alertPin, INPUT); // Hi-Z; relies on external pull-up
#elif defined(ARC_PLATFORM_ATTINY85)
    DDRB &= ~(1 << _alertPin);
    PORTB &= ~(1 << _alertPin);
#endif
}

bool ARCBus::isValidUdid(const uint8_t candidate[ARC_UDID_SIZE]) const {
    bool allFF = true;
    bool all00 = true;
    for (size_t i = 0; i < ARC_UDID_SIZE; i++) {
        if (candidate[i] != 0xFF) allFF = false;
        if (candidate[i] != 0x00) all00 = false;
    }
    return (!allFF && !all00);
}

#if defined(ARC_PLATFORM_ESP32)
bool ARCBus::ensureEepromBegun(size_t eepromSize) {
    if (!_eepromBegun) {
        _eepromBegun = EEPROM.begin((eepromSize < ARC_EEPROM_SIZE) ? ARC_EEPROM_SIZE : eepromSize);
    }
    return _eepromBegun;
}
#elif defined(ARC_PLATFORM_RP2040)
bool ARCBus::ensureEepromBegun(size_t eepromSize) {
    if (!_eepromBegun) {
        _eepromBegun = true;
        EEPROM.begin((eepromSize < ARC_EEPROM_SIZE) ? ARC_EEPROM_SIZE : eepromSize);
    }
    return _eepromBegun;
}
#endif

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
void ARCBus::enablePersistentUdid(int udidOffset, size_t eepromSize) {
    _eepromUdidOffset = udidOffset;
    _eepromUdidEnabled = ensureEepromBegun(eepromSize);
}
#elif defined(ARC_PLATFORM_ATTINY85)
void ARCBus::enablePersistentUdid(int udidOffset) {
    _eepromUdidOffset = udidOffset;
    _eepromUdidEnabled = true;
}
#endif

bool ARCBus::loadPersistentUdid(uint8_t outUdid[ARC_UDID_SIZE]) {
    if (!_eepromUdidEnabled) {
        return false;
    }

    uint8_t buf[ARC_UDID_SIZE];
    for (size_t i = 0; i < ARC_UDID_SIZE; i++) {
        buf[i] = EEPROM.read(_eepromUdidOffset + static_cast<int>(i));
    }

    if (!isValidUdid(buf)) {
        return false;
    }

    memcpy(_localUdid, buf, ARC_UDID_SIZE);
    if (outUdid != nullptr) {
        memcpy(outUdid, buf, ARC_UDID_SIZE);
    }

    return true;
}

void ARCBus::savePersistentUdid(const uint8_t udid[ARC_UDID_SIZE]) {
    if (!_eepromUdidEnabled || !isValidUdid(udid)) {
        return;
    }
    
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    bool changed = false;
    for (size_t i = 0; i < ARC_UDID_SIZE; i++) {
        if (EEPROM.read(_eepromUdidOffset + static_cast<int>(i)) != udid[i]) {
            EEPROM.write(_eepromUdidOffset + static_cast<int>(i), udid[i]);
            changed = true;
        }
    }

    if (changed) {
        EEPROM.commit();
    }
#elif defined(ARC_PLATFORM_ATTINY85)
    for (size_t i = 0; i < ARC_UDID_SIZE; i++) {
        if (EEPROM.read(_eepromUdidOffset + static_cast<int>(i)) != udid[i]) {
            EEPROM.write(_eepromUdidOffset + static_cast<int>(i), udid[i]);
        }
    }
#endif

    memcpy(_localUdid, udid, ARC_UDID_SIZE);
}

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
void ARCBus::enablePersistentAddress(int eepromOffset, size_t eepromSize) {
    _eepromAddrOffset = eepromOffset;
    _eepromAddrEnabled = ensureEepromBegun(eepromSize);
}
#elif defined(ARC_PLATFORM_ATTINY85)
void ARCBus::enablePersistentAddress(int eepromOffset) {
    _eepromAddrOffset = eepromOffset;
    _eepromAddrEnabled = true;
}
#endif

uint8_t ARCBus::loadPersistentAddress(uint8_t fallbackAddr) {
    if (!_eepromAddrEnabled) {
        return fallbackAddr;
    }
    uint8_t stored = EEPROM.read(_eepromAddrOffset);
    if (stored >= 0x08 && stored <= 0x77 && stored != ARC_ADDR_DEFAULT) {
        _slaveAddr = stored;
        _addressResolved = true;
#if defined(ARC_PLATFORM_ATTINY85)
        _staggerReady = true;
#endif
        return stored;
    }
    return fallbackAddr;
}

void ARCBus::saveSlaveAddrToEEPROM(uint8_t addr) {
    if (!_eepromAddrEnabled) {
        return;
    }

    if (addr < 0x08 || addr > 0x77 || addr == ARC_ADDR_DEFAULT) {
        return;
    }

    if (EEPROM.read(_eepromAddrOffset) != addr) {
        EEPROM.write(_eepromAddrOffset, addr);
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        EEPROM.commit();
#endif
    }
}

void ARCBus::clearPersistentAddressInEEPROM() {
    if (!_eepromAddrEnabled) {
        return;
    }
    
    if (EEPROM.read(_eepromAddrOffset) != 0xFF) {
        EEPROM.write(_eepromAddrOffset, 0xFF);
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        EEPROM.commit();
#endif
    }
}

void ARCBus::setUDID(const uint8_t udid[ARC_UDID_SIZE]) {
    memcpy(_localUdid, udid, ARC_UDID_SIZE);
}

bool ARCBus::isAddrInUse(uint8_t addr) const {
    for (uint8_t i = 0; i < _deviceCount; i++) {
        if (_devices[i].active && _devices[i].assignedAddr == addr) return true;
    }
    return false;
}

bool ARCBus::isAddrReserved(uint8_t addr) const {
    for (uint8_t i = 0; i < ARC_MAX_RESERVATIONS; i++) {
        if (_reservations[i].active && _reservations[i].addr == addr) return true;
    }
    return false;
}

uint8_t ARCBus::allocateAddress(uint8_t startAddr, uint8_t endAddr) {
    for (uint8_t candidate = startAddr; candidate <= endAddr; candidate++) {
        if (candidate == ARC_ADDR_DEFAULT) continue;
        if (isAddrInUse(candidate) || isAddrReserved(candidate)) continue;
        return candidate;
    }
    return 0x00;
}

static uint8_t sendUdidCommand(ARCBus* bus, uint8_t targetAddr, ARCArpCommand cmd,
                              const uint8_t udid[ARC_UDID_SIZE]) {
    if (!bus || !udid) return 1;
    uint8_t pkt[1 + ARC_UDID_SIZE];
    pkt[0] = static_cast<uint8_t>(cmd);
    memcpy(&pkt[1], udid, ARC_UDID_SIZE);
    return bus->transmit(targetAddr, pkt, sizeof(pkt));
}

uint8_t ARCBus::resetAllSlave() {
    uint8_t cmd = ARC_CMD_RESET_ALL;
    uint8_t status = 0;
    for (uint8_t i = 0; i < _deviceCount; i++) {
        if (_devices[i].active) {
            if (transmit(_devices[i].assignedAddr, &cmd, 1) != 0) {
                status = 1;
            }
        }
    }
    _deviceCount = 0;
    transmit(ARC_ADDR_DEFAULT, &cmd, 1); // Best-effort for any unrecorded nodes on 0x55
    return status;
}

bool ARCBus::forgetDevice(uint8_t assignedAddr) {
    for (uint8_t i = 0; i < _deviceCount; i++) {
        if (_devices[i].active && _devices[i].assignedAddr == assignedAddr) {
            for (uint8_t j = i; j + 1 < _deviceCount; j++) {
                _devices[j] = _devices[j + 1];
            }
            _deviceCount--;
            memset(&_devices[_deviceCount], 0, sizeof(ARCDeviceRecord));
            return true;
        }
    }
    return false;
}

bool ARCBus::reserveAddress(const uint8_t udid[ARC_UDID_SIZE], uint8_t addr) {
    if (addr < 0x08 || addr > 0x77 || addr == ARC_ADDR_DEFAULT) return false;

    for (uint8_t i = 0; i < ARC_MAX_RESERVATIONS; i++) {
        if (_reservations[i].active && memcmp(_reservations[i].udid, udid, ARC_UDID_SIZE) == 0) {
            if (_reservations[i].addr != addr && isAddrReserved(addr)) return false;
            _reservations[i].addr = addr;
            return true;
        }
    }

    if (isAddrReserved(addr)) return false; // another UDID owns it

    for (uint8_t i = 0; i < ARC_MAX_RESERVATIONS; i++) {
        if (!_reservations[i].active) {
            memcpy(_reservations[i].udid, udid, ARC_UDID_SIZE);
            _reservations[i].addr = addr;
            _reservations[i].active = true;
            return true;
        }
    }
    return false;
}

void ARCBus::releaseReservation(const uint8_t udid[ARC_UDID_SIZE]) {
    for (uint8_t i = 0; i < ARC_MAX_RESERVATIONS; i++) {
        if (_reservations[i].active && memcmp(_reservations[i].udid, udid, ARC_UDID_SIZE) == 0) {
            _reservations[i].active = false;
            return;
        }
    }
}

void ARCBus::clearReservations() {
    memset(_reservations, 0, sizeof(_reservations));
}

uint8_t ARCBus::getReservedAddress(const uint8_t udid[ARC_UDID_SIZE]) const {
    for (uint8_t i = 0; i < ARC_MAX_RESERVATIONS; i++) {
        if (_reservations[i].active && memcmp(_reservations[i].udid, udid, ARC_UDID_SIZE) == 0) {
            return _reservations[i].addr;
        }
    }
    return 0x00;
}

uint8_t ARCBus::applyReservations() {
    uint8_t evicted = 0;
    for (uint8_t r = 0; r < ARC_MAX_RESERVATIONS; r++) {
        if (!_reservations[r].active) continue;

        uint8_t i = 0;
        while (i < _deviceCount) {
            bool sameUdid = memcmp(_devices[i].udid, _reservations[r].udid, ARC_UDID_SIZE) == 0;
            bool wrongAddr = sameUdid && _devices[i].assignedAddr != _reservations[r].addr;
            bool squatter = !sameUdid && _devices[i].assignedAddr == _reservations[r].addr;

            if (_devices[i].active && (wrongAddr || squatter)) {
                resetOneSlave(_devices[i].assignedAddr, _devices[i].udid);
                forgetDevice(_devices[i].assignedAddr); // compacts, so do not advance i
                evicted++;
            } else {
                i++;
            }
        }
    }
    return evicted;
}

uint8_t ARCBus::resetOneSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]) {
    return sendUdidCommand(this, targetAddr, ARC_CMD_RESET_ONE, udid);
}

uint8_t ARCBus::savePersistentSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]) {
    return sendUdidCommand(this, targetAddr, ARC_CMD_SAVE_PERSISTENT, udid);
}

uint8_t ARCBus::undoPersistentSlave(uint8_t targetAddr, const uint8_t udid[ARC_UDID_SIZE]) {
    return sendUdidCommand(this, targetAddr, ARC_CMD_UNDO_PERSISTENT, udid);
}

ARCAssignResult ARCBus::assignNextUnassignedSlave(uint8_t addrStart, uint8_t addrEnd) {
    if (_deviceCount >= ARC_MAX_ARP_DEVICES) return ARC_ASSIGN_FULL;

    uint8_t udid[ARC_UDID_SIZE];
    if (!readUdidOnce(udid)) return ARC_ASSIGN_IDLE;

    uint8_t newAddr = getReservedAddress(udid);
    if (newAddr != 0x00 && isAddrInUse(newAddr)) newAddr = 0x00;
    if (newAddr == 0x00) {
        newAddr = allocateAddress(addrStart, addrEnd);
        if (newAddr == 0x00) return ARC_ASSIGN_FULL;
    }

    uint8_t pkt[1 + ARC_UDID_SIZE + 1];
    pkt[0] = ARC_CMD_ASSIGN_ADDR;
    memcpy(&pkt[1], udid, ARC_UDID_SIZE);
    pkt[1 + ARC_UDID_SIZE] = newAddr;
    if (transmit(ARC_ADDR_DEFAULT, pkt, sizeof(pkt)) != 0) return ARC_ASSIGN_FAILED;

#ifndef ARC_NO_VERIFY
    // A colliding read matches nobody, so nobody ever answers the new address
    if (!waitForAddress(newAddr, ARC_VERIFY_TIMEOUT_MS)) {
        resetOneSlave(newAddr, udid); // best effort cleanup
        return ARC_ASSIGN_FAILED;
    }
#endif

    ARCDeviceRecord &rec = _devices[_deviceCount++];
    memcpy(rec.udid, udid, ARC_UDID_SIZE);
    rec.assignedAddr = newAddr;
    rec.active = true;
    return ARC_ASSIGN_OK;
}

uint8_t ARCBus::enumerateCore(uint8_t addrStart, uint8_t addrEnd, uint16_t windowMs, uint16_t minMs) {
    uint8_t round = 0;
    uint8_t collisions = 0;
    uint32_t t0 = millis();
    uint32_t deadline = t0 + windowMs;
    // Phase A: devices that arbitrate in hardware answer at once, stagger devices stay silent
    uint8_t idleReads = 0;
    while (idleReads < 2 && (int32_t)(millis() - deadline) < 0) {
        runHook();
        ARCAssignResult r = assignNextUnassignedSlave(addrStart, addrEnd);
        if (r == ARC_ASSIGN_IDLE)
            idleReads++;
        else if (r == ARC_ASSIGN_OK)
            idleReads = 0;
        else if (r == ARC_ASSIGN_FULL)
            return _deviceCount;
        else
            break; // collision: phase B re-arms and retries
    }

    // Phase B: stagger devices count down their slots
    uint32_t lastArm = millis();
    sendEnableStagger(round);

    while ((int32_t)(millis() - deadline) < 0) {
        runHook();
        ARCAssignResult r = assignNextUnassignedSlave(addrStart, addrEnd);

        if (r == ARC_ASSIGN_OK) continue;
        if (r == ARC_ASSIGN_FULL) break;

        if (r == ARC_ASSIGN_FAILED) {
            if (++collisions > ARC_MAX_COLLISION_ROUNDS) break;
            sendEnableStagger(++round);             // NEW ROUND: every device re-rolls its slot
            waitMs(ARC_NEWROUND_SETTLE_MS);  // let the slaves process it before the next read
            lastArm = millis();
            deadline = lastArm + windowMs;
            continue;
        }

        // Idle: stop when nobody is pulling ALERT, otherwise keep polling
        if (alertReleased() && (uint32_t)(millis() - t0) >= minMs) break;

        // Late devices (second hot-plug, slow boot) still hear the arm command
        if ((uint32_t)(millis() - lastArm) >= ARC_RELAY_MS) {
            sendEnableStagger(round);               // RELAY: same round, only late devices react
            lastArm = millis();
        }
    }
    return _deviceCount;
}

uint8_t ARCBus::runEnumeration(uint8_t addrStart, uint8_t addrEnd, uint16_t windowMs) {
    resetAllSlave();
    _deviceCount = 0;
    return enumerateCore(addrStart, addrEnd, windowMs, ARC_ENUM_MIN_MS);
}

uint8_t ARCBus::enumerateUnassigned(uint8_t addrStart, uint8_t addrEnd, uint16_t windowMs) {
    if (alertReleased()) return _deviceCount; // nobody is asking for an address
    return enumerateCore(addrStart, addrEnd, windowMs, 0);
}

bool ARCBus::getDevice(uint8_t index, ARCDeviceRecord& out) const {
    if (index >= _deviceCount || !_devices[index].active) {
        return false;
    }
    out = _devices[index];
    return true;
}

uint8_t ARCBus::transmit(uint8_t address, const uint8_t* data, size_t len) {
    for (uint8_t attempt = 0; attempt < _retryCount; attempt++) {
        if (_alertPin >= 0 && digitalRead(_alertPin) == LOW) {
            delay(_debounceMs);
            continue;
        }

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        _wirePort->beginTransmission(address);
        _wirePort->write(data, len);
        if (_wirePort->endTransmission() == 0) {
            return 0;
        }
#elif defined(ARC_PLATFORM_ATTINY85)
        Wire.beginTransmission(address);
        Wire.write(const_cast<uint8_t*>(data), len);
        if (Wire.endTransmission() == 0) {
            return 0;
        }
#endif
        delayMicroseconds(500);
    }
    return 1;
}


uint8_t ARCBus::request(uint8_t address, uint8_t* buffer, size_t len) {
    for (uint8_t attempt = 0; attempt < _retryCount; attempt++) {
        if (_alertPin >= 0 && digitalRead(_alertPin) == LOW) {
            delay(_debounceMs);
            continue;
        }

#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
        size_t received = _wirePort->requestFrom(address, len);
        if (received >= len) {
            for (size_t i = 0; i < len; i++) {
                buffer[i] = _wirePort->read();
            }
            return static_cast<uint8_t>(received);
        }

        while (_wirePort->available()) {
            _wirePort->read();
        }
#elif defined(ARC_PLATFORM_ATTINY85)
        uint8_t received = Wire.requestFrom(address, len);
        if (received >= len) {
            for (uint8_t i = 0; i < len; i++) {
                buffer[i] = Wire.read();
            }
            return received;
        }
        while (Wire.available()) {
            Wire.read();
        }
#endif
        delayMicroseconds(500);
    }
    return 0;
}

void ARCBus::setIdleHook(ARCIdleHook hook) { _idleHook = hook; }

void ARCBus::runHook() {
    if (_idleHook) _idleHook();
}

void ARCBus::waitMs(uint16_t ms) {
    uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < ms) {
        runHook();
        delay(1);
    }
}


bool ARCBus::probeOnce(uint8_t address) {
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    _wirePort->beginTransmission(address);
    return _wirePort->endTransmission() == 0;
#elif defined(ARC_PLATFORM_ATTINY85)
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
#endif
}

bool ARCBus::probe(uint8_t address, uint8_t attempts) {
    if (attempts == 0) attempts = _retryCount;
    if (attempts == 0) attempts = 1;
    for (uint8_t a = 0; a < attempts; a++) {
        if (probeOnce(address)) return true;
        if (a + 1 < attempts) waitMs(ARC_PROBE_GAP_MS);
    }
    return false;
}

bool ARCBus::waitForAddress(uint8_t address, uint16_t timeoutMs) {
    uint32_t t0 = millis();
    do {
        if (probeOnce(address)) {
            delayMicroseconds(ARC_CONFIRM_US);
            if (probeOnce(address)) return true; // a glitch ACK does not repeat
        }
        runHook();
        delayMicroseconds(300);
    } while ((uint32_t)(millis() - t0) < timeoutMs);
    return false;
}

// One read, no retries: a failed poll must stay cheap
bool ARCBus::readUdidOnce(uint8_t out[ARC_UDID_SIZE]) {
    uint8_t addr = ARC_ADDR_DEFAULT;
    size_t len = ARC_UDID_SIZE;
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    size_t got = _wirePort->requestFrom(addr, len);
    if (got < len) {
        while (_wirePort->available()) _wirePort->read();
        return false;
    }
    for (size_t i = 0; i < len; i++) out[i] = _wirePort->read();
#elif defined(ARC_PLATFORM_ATTINY85)
    uint8_t got = Wire.requestFrom(addr, len);
    if (got < len) {
        while (Wire.available()) Wire.read();
        return false;
    }
    for (size_t i = 0; i < len; i++) out[i] = Wire.read();
#endif
    return isValidUdid(out);
}

void ARCBus::sendEnableStagger(uint8_t round) {
    uint8_t pkt[2] = {ARC_CMD_ENABLE_STAGGER_ARP, round};
    transmit(ARC_ADDR_DEFAULT, pkt, sizeof(pkt));
}

bool ARCBus::alertReleased() const {
    return _hotPlugAlertPin >= 0 && digitalRead(_hotPlugAlertPin) == HIGH;
}

uint8_t ARCBus::refreshDevices() {
    uint8_t removed = 0;
    for (uint8_t i = _deviceCount; i-- > 0;) {
        if (!_devices[i].active) continue;
        if (!probe(_devices[i].assignedAddr)) {
            forgetDevice(_devices[i].assignedAddr); // compacts entries above i only
            removed++;
        }
    }
    return removed;
}

void ARCBus::update() {
    if (_hotPlugAlertPin >= 0 && !_isSlave) {
        if (digitalRead(_hotPlugAlertPin) == LOW) {
            uint32_t now = millis();
            if (!_hotPlugTriggeredForLow) {
                if (!_alertTimingActive) {
                    _alertTimingActive = true;
                    _alertLowSinceMs = now;
                } else if ((uint32_t)(now - _alertLowSinceMs) >= _hotPlugDebounceMs) {
                    _alertTimingActive = false;
                    _hotPlugTriggeredForLow = true;

                    uint8_t beforeCount = _deviceCount;
                    uint8_t afterCount = enumerateUnassigned(_hotPlugAddrStart, _hotPlugAddrEnd);
                    if (afterCount == beforeCount) {
                        _hotPlugTriggeredForLow = false;
                        _alertTimingActive = true;
                        _alertLowSinceMs = now + _hotPlugRetryIntervalMs - _hotPlugDebounceMs;
                    }
                }
            }
        } else {
            _alertTimingActive = false;
            _hotPlugTriggeredForLow = false;
        }
    }

    if (_isSlave) {
#if defined(ARC_PLATFORM_ATTINY85)
        // Non-blocking stagger timer check
        if (!_addressResolved && _staggerArmed && !_staggerReady) {
            if ((uint16_t)(millis() - _staggerStartMs) >= _nodeStaggerTargetMs) {
                _staggerArmed = false;
                _staggerReady = true;
                assertAlert(); // Ready for master ARP poll
            }
        }
#endif
        if (_rxFlag) {
            noInterrupts();
            uint8_t cmd = _rxBuf[0];
            uint8_t len = _rxLen;
#if defined(ARC_PLATFORM_ATTINY85)
            uint8_t arg1 = (len >= 2) ? _rxBuf[1] : 0;
#endif
            bool isAssign = (len >= (1 + ARC_UDID_SIZE + 1));
            uint8_t assignedAddr = isAssign ? _rxBuf[1 + ARC_UDID_SIZE] : 0;
            bool hasUdid = (len >= (1 + ARC_UDID_SIZE));
            bool udidMatch = hasUdid &&
                            (memcmp((const void*)&_rxBuf[1], _localUdid, ARC_UDID_SIZE) == 0);
            _rxFlag = false;
            interrupts();

            if (cmd == ARC_CMD_RESET_ALL) {
                _addressResolved = false;
#if defined(ARC_PLATFORM_ATTINY85)
                _staggerArmed = false;
                _staggerReady = false;
                _staggerRound = 0xFF;
#endif
                rebindSlaveAddress(ARC_ADDR_DEFAULT);
                assertAlert();
            } else if (cmd == ARC_CMD_RESET_ONE && udidMatch) {
                _addressResolved = false;
#if defined(ARC_PLATFORM_ATTINY85)
                _staggerArmed = false;
                _staggerReady = false;
                _staggerRound = 0xFF;
#endif
                rebindSlaveAddress(ARC_ADDR_DEFAULT);
                assertAlert();
            } else if (cmd == ARC_CMD_ASSIGN_ADDR && !_addressResolved && isAssign && udidMatch) {
                _addressResolved = true;
#if defined(ARC_PLATFORM_ATTINY85)
                _staggerArmed = false;
                _staggerReady = true;
#endif
                rebindSlaveAddress(assignedAddr);
                releaseAlert();
            } else if (cmd == ARC_CMD_SAVE_PERSISTENT && udidMatch) {
                if (_addressResolved && _slaveAddr != ARC_ADDR_DEFAULT) {
                    saveSlaveAddrToEEPROM(_slaveAddr);
                }
            } else if (cmd == ARC_CMD_UNDO_PERSISTENT && udidMatch) {
                clearPersistentAddressInEEPROM();
            }
#if defined(ARC_PLATFORM_ATTINY85)
            else if (cmd == ARC_CMD_ENABLE_STAGGER_ARP) {
                if (!_addressResolved && arg1 != _staggerRound) {
                    _staggerRound = arg1;
                    _nodeStaggerTargetMs = computeStaggerDelayMs(arg1);
                    _staggerStartMs = millis();
                    _staggerArmed = true;
                    _staggerReady = false;
                }
            }
#endif
        }
    }
}

void ARCBus::onReceive(void (*handler)(int)) {
    _userOnReceive = handler;
}

void ARCBus::onRequest(void (*handler)()) {
    _userOnRequest = handler;
}

void ARCBus::onReceiveISR(int numBytes) {
    if (!activeInstance) return;
    size_t n = 0;
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    while (activeInstance->_wirePort->available() && n < sizeof(_rxBuf)) {
        _rxBuf[n++] = activeInstance->_wirePort->read();
    }
#elif defined(ARC_PLATFORM_ATTINY85)
    while (Wire.available() && n < sizeof(_rxBuf)) {
        _rxBuf[n++] = Wire.read();
    }
#endif
    _rxLen = n;
    _rxFlag = true;
#if defined(ARC_PLATFORM_ATTINY85)
    // New round: go quiet now, the main loop only re-arms later
    if (n >= 2 && _rxBuf[0] == ARC_CMD_ENABLE_STAGGER_ARP &&
        _rxBuf[1] != activeInstance->_staggerRound) {
        activeInstance->_staggerReady = false;
    }
#endif

    if (activeInstance->_userOnReceive) {
        activeInstance->_userOnReceive(numBytes);
    }
}

void ARCBus::onRequestISR() {
    if (!activeInstance) return;
    
#if defined(ARC_PLATFORM_ESP32) || defined(ARC_PLATFORM_RP2040)
    if (activeInstance->_slaveAddr == ARC_ADDR_DEFAULT && !activeInstance->_addressResolved) {
        activeInstance->_wirePort->write(activeInstance->_localUdid, ARC_UDID_SIZE);
        return;
    }
#elif defined(ARC_PLATFORM_ATTINY85)
    if (activeInstance->_slaveAddr == ARC_ADDR_DEFAULT && !activeInstance->_addressResolved && activeInstance->_staggerReady) {
        Wire.write(activeInstance->_localUdid, ARC_UDID_SIZE);
        return;
    }
#endif

    if (activeInstance->_userOnRequest) {
        activeInstance->_userOnRequest();
    }
}

size_t ARCBus::copyLastRx(uint8_t* dst, size_t maxLen) {
    size_t n = _rxLen;
    if (n > maxLen) n = maxLen;
    for (size_t i = 0; i < n; i++) dst[i] = _rxBuf[i];
    return n;
}