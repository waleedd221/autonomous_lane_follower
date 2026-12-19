
#include "HiwonderMotorDriver.h"

HiwonderMotorDriver::HiwonderMotorDriver(
    TwoWire &wire,
    uint8_t address
) : _wire(wire), _address(address) {}


bool HiwonderMotorDriver::begin(
    int sda,
    int scl,
    uint32_t frequency
) {
    _wire.begin(sda, scl, frequency);
    return isConnected();
}


bool HiwonderMotorDriver::isConnected() {
    _wire.beginTransmission(_address);
    return _wire.endTransmission() == 0;
}


bool HiwonderMotorDriver::setMotorType(MotorType type) {
    return writeRegister(20, static_cast<uint8_t>(type));
}


bool HiwonderMotorDriver::setEncoderPolarity(uint8_t polarity) {
    return writeRegister(21, polarity ? 1 : 0);
}


bool HiwonderMotorDriver::setMotorSpeed(
    uint8_t motor,
    int8_t speed
) {
    if (motor < 1 || motor > 4) return false;

    return writeRegister(
        50 + motor,
        static_cast<uint8_t>(speed)
    );
}


bool HiwonderMotorDriver::setAllMotorSpeeds(
    int8_t m1, int8_t m2,
    int8_t m3, int8_t m4
) {
    uint8_t values[4] = {
        static_cast<uint8_t>(m1),
        static_cast<uint8_t>(m2),
        static_cast<uint8_t>(m3),
        static_cast<uint8_t>(m4)
    };

    return writeRegisters(51, values, 4);
}


bool HiwonderMotorDriver::validPWM(int8_t value) {
    return value >= -100 && value <= 100;
}


bool HiwonderMotorDriver::setAllMotorPWM(
    int8_t m1, int8_t m2,
    int8_t m3, int8_t m4
) {
    if (!validPWM(m1) || !validPWM(m2) ||
        !validPWM(m3) || !validPWM(m4)) {
        return false;
    }

    uint8_t values[4] = {
        static_cast<uint8_t>(m1),
        static_cast<uint8_t>(m2),
        static_cast<uint8_t>(m3),
        static_cast<uint8_t>(m4)
    };

    return writeRegisters(31, values, 4);
}


bool HiwonderMotorDriver::stopAll() {
    return setAllMotorSpeeds(0, 0, 0, 0);
}


bool HiwonderMotorDriver::readEncoders(int32_t counts[4]) {
    if (counts == nullptr) return false;

    uint8_t data[16];

    if (!readRegisters(60, data, 16)) {
        return false;
    }

    for (int i = 0; i < 4; i++) {
        uint32_t raw =
            (uint32_t)data[i * 4] |
            ((uint32_t)data[i * 4 + 1] << 8) |
            ((uint32_t)data[i * 4 + 2] << 16) |
            ((uint32_t)data[i * 4 + 3] << 24);

        memcpy(&counts[i], &raw, sizeof(raw));
    }

    return true;
}


bool HiwonderMotorDriver::readBatteryADC(uint16_t &adc) {
    uint8_t data[2];

    if (!readRegisters(0, data, 2)) {
        return false;
    }

    adc = (uint16_t)data[0] |
          ((uint16_t)data[1] << 8);

    return true;
}


bool HiwonderMotorDriver::writeRegister(
    uint8_t reg,
    uint8_t value
) {
    return writeRegisters(reg, &value, 1);
}


bool HiwonderMotorDriver::writeRegisters(
    uint8_t reg,
    const uint8_t *data,
    size_t length
) {
    _wire.beginTransmission(_address);
    _wire.write(reg);
    _wire.write(data, length);

    return _wire.endTransmission() == 0;
}


bool HiwonderMotorDriver::readRegisters(
    uint8_t reg,
    uint8_t *data,
    size_t length
) {
    _wire.beginTransmission(_address);
    _wire.write(reg);

    if (_wire.endTransmission(false) != 0) {
        return false;
    }

    size_t received =
        _wire.requestFrom(
            static_cast<uint8_t>(_address),
            static_cast<size_t>(length),
            true
        );

    if (received != length) {
        while (_wire.available()) _wire.read();
        return false;
    }

    for (size_t i = 0; i < length; i++) {
        data[i] = _wire.read();
    }

    return true;
}
