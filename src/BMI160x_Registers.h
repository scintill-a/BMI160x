#pragma once

#include <stdint.h>

/**
 * @file BMI160x_Registers.h
 * @brief Register addresses, configuration bitfields, and command opcodes for the Bosch BMI160 IMU.
 */

namespace BMI160xRegisters {

    // I2C 7-bit Slave Addresses & Silicon Identification
    static constexpr uint8_t I2C_ADDR_LOW      = 0x68; ///< SDO / SA0 connected to GND
    static constexpr uint8_t I2C_ADDR_HIGH     = 0x69; ///< SDO / SA0 connected to VDDIO (3.3V)
    static constexpr uint8_t CHIP_ID_EXPECTED  = 0xD1; ///< Expected value of REG_CHIP_ID

    // Primary Data & Status Registers
    static constexpr uint8_t REG_CHIP_ID       = 0x00; ///< Chip identification (0xD1)
    static constexpr uint8_t REG_ERR_REG       = 0x02; ///< Sensor error flags
    static constexpr uint8_t REG_PMU_STATUS    = 0x03; ///< Current power mode status
    static constexpr uint8_t REG_DATA_GYRO     = 0x0C; ///< 6-byte gyro data (X_L, X_H, Y_L, Y_H, Z_L, Z_H)
    static constexpr uint8_t REG_DATA_ACCEL    = 0x12; ///< 6-byte accel data (X_L, X_H, Y_L, Y_H, Z_L, Z_H)
    static constexpr uint8_t REG_STATUS        = 0x1B; ///< Data-ready & status flags
    static constexpr uint8_t REG_TEMP_L        = 0x20; ///< Temperature LSB (signed 16-bit LE)
    static constexpr uint8_t REG_TEMP_H        = 0x21; ///< Temperature MSB

    // Sensor Configuration Registers
    static constexpr uint8_t REG_ACC_CONF      = 0x40; ///< Accel ODR [3:0] & DLPF bandwidth [6:4]
    static constexpr uint8_t REG_ACC_RANGE     = 0x41; ///< Accel full-scale g-range
    static constexpr uint8_t REG_GYR_CONF      = 0x42; ///< Gyro ODR [3:0] & DLPF bandwidth [5:4]
    static constexpr uint8_t REG_GYR_RANGE     = 0x43; ///< Gyro full-scale deg/s range

    // Accelerometer Range Codes (REG_ACC_RANGE)
    static constexpr uint8_t ACC_RANGE_2G      = 0x03; ///< ±2g  (16384 LSB/g)
    static constexpr uint8_t ACC_RANGE_4G      = 0x05; ///< ±4g  (8192 LSB/g)
    static constexpr uint8_t ACC_RANGE_8G      = 0x08; ///< ±8g  (4096 LSB/g)
    static constexpr uint8_t ACC_RANGE_16G     = 0x0C; ///< ±16g (2048 LSB/g)

    // Gyroscope Range Codes (REG_GYR_RANGE)
    static constexpr uint8_t GYR_RANGE_2000    = 0x00; ///< ±2000 deg/s (16.4 LSB/(deg/s))
    static constexpr uint8_t GYR_RANGE_1000    = 0x01; ///< ±1000 deg/s (32.8 LSB/(deg/s))
    static constexpr uint8_t GYR_RANGE_500     = 0x02; ///< ±500 deg/s  (65.6 LSB/(deg/s))
    static constexpr uint8_t GYR_RANGE_250     = 0x03; ///< ±250 deg/s  (131.2 LSB/(deg/s))
    static constexpr uint8_t GYR_RANGE_125     = 0x04; ///< ±125 deg/s  (262.4 LSB/(deg/s))

    // Output Data Rate Codes (shared by REG_ACC_CONF & REG_GYR_CONF bits [3:0])
    static constexpr uint8_t ODR_25HZ          = 0x06;
    static constexpr uint8_t ODR_50HZ          = 0x07;
    static constexpr uint8_t ODR_100HZ         = 0x08;
    static constexpr uint8_t ODR_200HZ         = 0x09;
    static constexpr uint8_t ODR_400HZ         = 0x0A;
    static constexpr uint8_t ODR_800HZ         = 0x0B;
    static constexpr uint8_t ODR_1600HZ        = 0x0C;

    // Command Register & Opcodes
    static constexpr uint8_t REG_CMD            = 0x7E; ///< Command register
    static constexpr uint8_t REG_SPI_WAKE_DUMMY = 0x7F; ///< Dummy read register to activate SPI interface
    static constexpr uint8_t CMD_ACC_PM_SUSPEND = 0x10; ///< Put accelerometer into suspend mode
    static constexpr uint8_t CMD_ACC_PM_NORMAL  = 0x11; ///< Wake accelerometer to normal mode
    static constexpr uint8_t CMD_GYR_PM_SUSPEND = 0x14; ///< Put gyroscope into suspend mode
    static constexpr uint8_t CMD_GYR_PM_NORMAL  = 0x15; ///< Wake gyroscope to normal mode
    static constexpr uint8_t CMD_SOFT_RESET     = 0xB6; ///< Trigger full device software reset

    // SPI Frame Bit Masks
    static constexpr uint8_t SPI_READ_BIT       = 0x80; ///< Bit 7 = 1 indicates SPI read
    static constexpr uint8_t SPI_WRITE_MASK     = 0x7F; ///< Bit 7 = 0 indicates SPI write

    // Die Temperature Conversion Constants
    static constexpr int16_t TEMP_INVALID_RAW  = static_cast<int16_t>(0x8000);
    static constexpr float   TEMP_OFFSET_C     = 23.0f;
    static constexpr float   TEMP_LSB_TO_C     = 0.001953125f; ///< 1 / 512 °C per LSB

} // namespace BMI160xRegisters
