#include "IMU.h"
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"

#define RAD2DEG(x) ((x) * (180.0 / M_PI))

// taken from Akionu's repo - https://github.com/akionu/pico-icm20948
// and used this datasheet too - https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000189-icm-20948-v1.5.pdf
#define REG_BANK_SEL 0x7F // selects register bank: value = bank << 4
#define WHO_AM_I     0x00 // reads 0xEA 
#define USER_CTRL    0x03 // bit 5 = I2C master enable (must be 0)
#define PWR_MGMT_1   0x06 // bit 7 = reset, bit 6 = sleep
#define PWR_MGMT_2   0x07 // 0x00 = accel + gyro all on
#define INT_PIN_CFG  0x0F // bit 1 = I2C bypass enable
#define ACCEL_XOUT_H 0x2D // 6 bytes: XH XL YH YL ZH ZL
#define ICM20948_ID  0xEA

// magnetommeter valeus from Akionu thx
#define MAG_WIA2  0x01 // reads 0x09                             
#define MAG_ST1   0x10 // bit 0 = new data ready                 
#define MAG_HXL   0x11 // 6 bytes: XL XH YL YH ZL ZH, then 0x17, 
#define MAG_ST2   0x18 // ST2 - MUST be read to finish each sample
#define MAG_CNTL2 0x31 // measurement mode                       
#define MAG_CNTL3 0x32 // bit 0 = soft reset                     

#define AK09916_ID      0x09
#define MAG_MODE_OFF    0x00
#define MAG_MODE_100HZ  0x08 // this is a continuous measurement mode - not rlly used 

static i2c_inst_t *imu_i2c = NULL;

// THESE CAN BE REMOVED AFTER CALIBRATION, BUT NEEDED CAUSE FRAME MAY change values.
static int16_t mag_off_x = MAG_OFFSET_X;
static int16_t mag_off_y = MAG_OFFSET_Y;
static int16_t mag_off_z = MAG_OFFSET_Z;

static double roll_deg  = 0.0;
static double pitch_deg = 0.0;
static double yaw_deg   = 0.0;

static bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return i2c_write_blocking(imu_i2c, addr, buf, 2, false) == 2;
}

static bool read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
    if (i2c_write_blocking(imu_i2c, addr, &reg, 1, true) != 1) return false;
    return i2c_read_blocking(imu_i2c, addr, buf, len, false) == (int)len;
}

static bool select_bank(uint8_t bank) {
    return write_reg(IMU_ADDR, REG_BANK_SEL, (uint8_t)(bank << 4));
}

static double wrap_360(double deg) {
    deg = fmod(deg, 360.0);
    if (deg < 0.0) deg += 360.0;
    return deg;
}

// again largely taken from akionu
bool imu_init(i2c_inst_t *i2c) {
    imu_i2c = i2c;
    uint8_t value;

    if (!select_bank(0)) return false;
    if (!read_regs(IMU_ADDR, WHO_AM_I, &value, 1) || value != ICM20948_ID) {
        printf("IMU: WHO_AM_I failed (got 0x%02X)\n", value);
        return false;
    }

    if (!write_reg(IMU_ADDR, PWR_MGMT_1, 0x80)) return false; // reset IMU
    sleep_ms(100);
    if (!select_bank(0)) return false;
    if (!write_reg(IMU_ADDR, PWR_MGMT_1, 0x01)) return false; // wake it up
    if (!write_reg(IMU_ADDR, PWR_MGMT_2, 0x00)) return false; // enable sensors
    sleep_ms(50);

    // connect magenetometer
    if (!read_regs(IMU_ADDR, USER_CTRL, &value, 1)) return false;
    if (!write_reg(IMU_ADDR, USER_CTRL, value & (uint8_t)~0x20)) return false;

    if (!read_regs(IMU_ADDR, INT_PIN_CFG, &value, 1)) return false;
    if (!write_reg(IMU_ADDR, INT_PIN_CFG, value | 0x02)) return false;
    sleep_ms(10);

    // does magnetometer exist
    if (!read_regs(MAG_ADDR, MAG_WIA2, &value, 1) || value != AK09916_ID) {
        printf("IMU: magnetometer not found (got 0x%02X)\n", value);
        return false;
    }

    if (!write_reg(MAG_ADDR, MAG_CNTL3, 0x01)) return false;
    sleep_ms(10);
    if (!write_reg(MAG_ADDR, MAG_CNTL2, MAG_MODE_OFF)) return false;
    sleep_ms(1);
    if (!write_reg(MAG_ADDR, MAG_CNTL2, MAG_MODE_100HZ)) return false; // mag should be read every 10ms
    sleep_ms(20);

    return true;
}


bool imu_read_accel(int16_t *ax, int16_t *ay, int16_t *az) {
    uint8_t buf[6];
    if (!read_regs(IMU_ADDR, ACCEL_XOUT_H, buf, 6)) return false;

    *ax = (int16_t)((buf[0] << 8) | buf[1]);
    *ay = (int16_t)((buf[2] << 8) | buf[3]);
    *az = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
}

bool imu_read_mag(int16_t *mx, int16_t *my, int16_t *mz) {
    uint8_t st1;
    uint8_t buf[8];

    for (int tries = 0; ; tries++) {
        if (!read_regs(MAG_ADDR, MAG_ST1, &st1, 1)) return false;
        if (st1 & 0x01) break;
        if (tries >= 25) return false;
        sleep_ms(1);
    }

    if (!read_regs(MAG_ADDR, MAG_HXL, buf, 8)) return false;

    if (buf[7] & 0x08) return false;

    // mag sends low bit first- not high like accel
    int16_t raw_x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t raw_y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t raw_z = (int16_t)((buf[5] << 8) | buf[4]);

    // Y and Z oriented different to accelerometer because ??????
    *mx =  raw_x;
    *my = (int16_t)-raw_y;
    *mz = (int16_t)-raw_z;
    return true;
}

// this is all from Talat - https://www.mikrocontroller.net/attachment/292888/AN4248.pdf
bool imu_update(void) {
    // need to keep prev values to know change
    double sax = 0, say = 0, saz = 0;
    double smx = 0, smy = 0, smz = 0;

    for (int i = 0; i < IMU_AVG_SAMPLES; i++) {
        int16_t ax, ay, az, mx, my, mz;
        if (!imu_read_accel(&ax, &ay, &az)) return false;
        if (!imu_read_mag(&mx, &my, &mz))   return false;
        sax += ax;  say += ay;  saz += az;
        smx += mx;  smy += my;  smz += mz;
    }
    double ax = sax / IMU_AVG_SAMPLES;
    double ay = say / IMU_AVG_SAMPLES;
    double az = saz / IMU_AVG_SAMPLES;

    double mx = smx / IMU_AVG_SAMPLES - mag_off_x;
    double my = smy / IMU_AVG_SAMPLES - mag_off_y;
    double mz = smz / IMU_AVG_SAMPLES - mag_off_z;

    double roll  = atan2(ay, az);
    double pitch = atan2(-ax, sqrt(ay * ay + az * az));

    double sr = sin(roll),  cr = cos(roll);
    double sp = sin(pitch), cp = cos(pitch);

    double Xh = mx * cp + my * sr * sp + mz * cr * sp;
    double Yh = my * cr - mz * sr;

    double heading = RAD2DEG(atan2(Yh, Xh));
    heading += MAG_DECLINATION_DEG + IMU_YAW_OFFSET_DEG;

    roll_deg  = RAD2DEG(roll);
    pitch_deg = RAD2DEG(pitch);
    yaw_deg   = wrap_360(heading);
    return true;
}

double get_roll_angle(void) {return roll_deg;}
double get_pitch_angle(void) { return pitch_deg;}
double get_yaw_angle(void) {return yaw_deg;}

// want panel angle to be 90 to match sun elevation angle, works well with 0-180 servo then
double get_panel_elevation(void) {
    return 90.0 - fabs(roll_deg);
}

// !!!TO-DO: mag needs calibration when put in it's final pos on the frame, as interference affects readings
// it's off w my phone by like 30ish degrees consistenly but this may change so i won't had calibrate just yet - roll/pitch is gucci
void imu_calibrate_mag(uint32_t seconds)
{
    int16_t min_x = INT16_MAX, min_y = INT16_MAX, min_z = INT16_MAX;
    int16_t max_x = INT16_MIN, max_y = INT16_MIN, max_z = INT16_MIN;

    printf("Mag calibration: rotate the tracker slowly in all directions "
           "for %lu s...\n", (unsigned long)seconds);

    uint32_t end = to_ms_since_boot(get_absolute_time()) + seconds * 1000u;
    while (to_ms_since_boot(get_absolute_time()) < end) {
        int16_t x, y, z;
        if (!imu_read_mag(&x, &y, &z)) continue;
        if (x < min_x) min_x = x;
        if (x > max_x) max_x = x;
        if (y < min_y) min_y = y;
        if (y > max_y) max_y = y;
        if (z < min_z) min_z = z;
        if (z > max_z) max_z = z;
    }

    mag_off_x = (int16_t)((max_x + min_x) / 2);
    mag_off_y = (int16_t)((max_y + min_y) / 2);
    mag_off_z = (int16_t)((max_z + min_z) / 2);

    printf("Done. Copy into IMU.h:\n");
    printf("#define MAG_OFFSET_X   %d\n", mag_off_x);
    printf("#define MAG_OFFSET_Y   %d\n", mag_off_y);
    printf("#define MAG_OFFSET_Z   %d\n", mag_off_z);
}