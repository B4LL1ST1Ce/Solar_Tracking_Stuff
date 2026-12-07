#ifndef INA219_H
#define INA219_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// #define INA_TRACKER_IN 0x40
// #define INA_TRACKER_OUT 0x41
// #define INA_FIXED_IN 0x44

typedef struct {
    float vshunt_mv;
    float vbus_v;
    float vin_v;
    float ma;
    float mw;
} INA_data;

bool INA_init(i2c_inst_t *I2C, uint8_t i2c_address);

bool read_INA(INA_data *data, uint8_t i2c_address);

#endif