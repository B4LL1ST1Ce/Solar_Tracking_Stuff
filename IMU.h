#ifndef IMU_H // doing this cause it seems to break when trying to create multiple header files
#define IMU_H
 
#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"
 
#define IMU_ADDR 0x69
#define MAG_ADDR 0x0C

#define MAG_DECLINATION_DEG 0.0
#define IMU_YAW_OFFSET_DEG 0.0
 
// was really noisy data so now takes 16 samples and avgs them
#define IMU_AVG_SAMPLES 16

// TO-DO: add these offset values after attaching IMU to frame
#define MAG_OFFSET_X 0
#define MAG_OFFSET_Y 0
#define MAG_OFFSET_Z 0

bool imu_init(i2c_inst_t *i2c);

bool imu_read_accel(int16_t *ax, int16_t *ay, int16_t *az);
 
bool imu_read_mag(int16_t *mx, int16_t *my, int16_t *mz);

bool imu_update();

double get_roll_angle();

double get_pitch_angle(); 

double get_yaw_angle();  

double get_panel_elevation();
 
void imu_calibrate_mag(uint32_t seconds);
 
#endif