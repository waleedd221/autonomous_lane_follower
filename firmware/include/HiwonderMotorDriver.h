#pragma once

#include <Arduino.h>
#include <Wire.h>

class HiwonderMotorDriver {
public:
    static constexpr uint8_t DEFAULT_ADDRESS = 0x34;

    enum MotorType : uint8_t {
        WITHOUT_ENCODER = 0,
        TT_MOTOR        = 1,
        N20_MOTOR       = 2,
        JGB_MOTOR       = 3
    };

    explicit HiwonderMotorDriver(
        TwoWire &wire = Wire,
        uint8_t address = DEFAULT_ADDRESS
    );

    bool begin(int sda = 26, int scl = 25,
               uint32_t frequency = 100000);

    bool isConnected();

    bool setMotorType(MotorType type);
    bool setEncoderPolarity(uint8_t polarity);

    bool setMotorSpeed(uint8_t motor, int8_t speed);

    bool setAllMotorSpeeds(
        int8_t m1, int8_t m2,
        int8_t m3, int8_t m4
    );

    bool setAllMotorPWM(
        int8_t m1, int8_t m2,
        int8_t m3, int8_t m4
    );

    bool stopAll();

    bool readEncoders(int32_t counts[4]);
    bool readBatteryADC(uint16_t &adc);

private:
    TwoWire &_wire;
    uint8_t _address;

    bool validPWM(int8_t value);

    bool writeRegister(uint8_t reg, uint8_t value);

    bool writeRegisters(
        uint8_t reg,
        const uint8_t *data,
        size_t length
    );

    bool readRegisters(
        uint8_t reg,
        uint8_t *data,
        size_t length
    );
};
