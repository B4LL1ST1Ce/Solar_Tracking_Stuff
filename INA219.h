typedef struct {
    float vshunt_mv;
    float vbus_v;
    float vin_v;
    float ma;
    float mw;
} INA_data;

bool INA_init(i2c_inst_t *I2C, uint8_t i2c_address);

bool read_INA(INA_data *data, uint8_t i2c_address);