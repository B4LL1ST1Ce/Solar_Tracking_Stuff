#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "INA219.h"

// pretty much all of this is a modified version of Pico examples for INA219 - https://github.com/raspberrypi/pico-examples/blob/master/i2c/ina219_i2c/ina219_i2c.c
// adapted so it can be used as its own file instead and general cleanup for my use
// INA219 register addresses
#define REG_CONFIG      0x00
#define REG_SHUNTVOLT   0x01
#define REG_BUSVOLT     0x02
#define REG_POWER       0x03
#define REG_CURRENT     0x04
#define REG_CALIBRATION 0x05

// CONFIG: 16V bus range, ÷8, ±320 mV, bits[12:11]=11, ~3.2 A maximum, 12-bit 32-sample averaging, continuous bus+shunt
#define CONFIG_VALUE 0x1EEF

// Calibration for 0.1 Ω shunt resistor (Adafruit INA219 breakout default), 400 mA maximum current
// CAL = 0.04096 / (current_lsb_A × rshunt) = 0.04096 / (0.0001 × 0.1) = 4096
#define CALIBRATION_VALUE 4096u
#define CURRENT_LSB_MA    0.1f   // 0.04096 / (4096 × 0.1 Ω) × 1000 mA/LSB
#define POWER_LSB_MW      2.0f   // 20 × CURRENT_LSB_MA mW/LSB

// Shunt voltage: signed 16-bit, 10 µV/LSB = 0.01 mV/LSB
// Bus voltage: bits [15:3], 4 mV/LSB; bit 1 = conversion ready, bit 0 = math overflow
#define VSHUNT_LSB_MV  0.01f
#define VBUS_LSB_MV    4.0f
#define BUSVOLT_OVF    0x01u

static i2c_inst_t *INA_I2C = NULL;

static bool write_reg(uint8_t reg, uint16_t value, uint8_t addr) {
    uint8_t buf[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return i2c_write_blocking(INA_I2C, addr, buf, 3, false) == 3;
}

static bool read_reg(uint8_t reg, uint8_t addr, uint16_t *value) {
    uint8_t buf[2];
    if (i2c_write_blocking(INA_I2C, addr, &reg, 1, true) != 1) return false;
    if (i2c_read_blocking(INA_I2C, addr, buf, 2, false) != 2) return false;
    *value = ((uint16_t)buf[0] << 8) | buf[1];
    return true;
}

bool INA_init(i2c_inst_t *I2C, uint8_t i2c_address) {
    INA_I2C = I2C;
    return write_reg(REG_CONFIG, CONFIG_VALUE, i2c_address) && write_reg(REG_CALIBRATION, CALIBRATION_VALUE, i2c_address);
}

// need to calibrate after each interation, "sharp transient load can reset the INA219."
// void INA_calibrate(uint8_t i2C_address) {
//     write_reg(REG_CALIBRATION, CALIBRATION_VALUE, i2C_address);
// }

bool read_INA(INA_data *data, uint8_t i2c_address) {
    // issue of voltage spikes resetting config, which leads to bad data for that run, good catch
    uint16_t cal;
    if (!read_reg(REG_CALIBRATION, i2c_address, &cal)) return false;

    if (cal != CALIBRATION_VALUE) { // if true, chip was reset, so skip that data
        write_reg(REG_CONFIG, CONFIG_VALUE, i2c_address);
        write_reg(REG_CALIBRATION, CALIBRATION_VALUE, i2c_address);
        return false;
    }

    uint16_t raw_shunt, raw_bus, raw_current, raw_power;
    if (!read_reg(REG_SHUNTVOLT, i2c_address, &raw_shunt))   return false;
    if (!read_reg(REG_BUSVOLT, i2c_address, &raw_bus))     return false;
    if (!read_reg(REG_CURRENT, i2c_address, &raw_current)) return false;
    if (!read_reg(REG_POWER, i2c_address, &raw_power))   return false;

    // Shunt voltage: 10 µV/LSB, signed
    float vshunt_mv = (int16_t)raw_shunt * VSHUNT_LSB_MV;

    // Bus voltage: bits [15:3] at 4 mV/LSB; bit 0 is the math overflow flag
    float vbus_v = (raw_bus >> 3) * VBUS_LSB_MV / 1000.0f;

    // Current: signed, CURRENT_LSB_MA mA/LSB
    float ma = (int16_t)raw_current * CURRENT_LSB_MA;

    // Power: unsigned, POWER_LSB_MW mW/LSB
    float mw = raw_power * POWER_LSB_MW;

    // INA219 measures on the high side: VIN+ is the supply, VIN- is the load
    float vin_v = vbus_v + vshunt_mv / 1000.0f;

    data->vshunt_mv = vshunt_mv;
    data->vbus_v = vbus_v;
    data->vin_v = vin_v;
    data->ma = ma;
    data->mw = mw;

    // printf("VIN+: %.3f V  VIN-: %.3f V  shunt: %.3f mV  current: %.2f mA  power: %.2f mW\n",
    //         vin_v, vbus_v, vshunt_mv, ma, mw);

    return true;
}