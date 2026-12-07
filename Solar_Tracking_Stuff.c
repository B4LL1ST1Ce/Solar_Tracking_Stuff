#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "rtc_timer.h"
#include "sun_position.h"
#include "IMU.h"
#include "servo.h"
#include "INA219.h"

#define I2C_CHANNEL i2c0
#define INA_TRACKER_IN 0x40
#define INA_TRACKER_OUT 0x41
#define INA_FIXED_IN 0x44

#define SDA_PIN 4
#define SCL_PIN 5
#define YAW_MOTOR_PIN 16
#define ELEV_MOTOR_PIN 17

#define LATITUDE 52.0565
#define LONGITUDE -2.7160
#define SECOND_MS 1000
#define FIVE_MINUTE_MS 5 * 60 * 1000

float yaw_error = 0.0f;
float elev_error = 0.0f;
float yaw_angle = 0.0f;
float last_yaw_angle = 0.0f;
float elev_angle = 0.0f;
float last_elev_angle = 0.0f;

void initilise_I2C() {
    i2c_init(I2C_CHANNEL, 100 * 1000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);
}

// calibrates servo offset with 160 readings -> 16 from each sample and then 10 times in the loop. done as this runs once so more is better... maybe
// TO-DO: NEED TO ACTUALLY CALIBRATE IMU MAGNETOMETER ON FRAME
void calibrate_servo_offset() {
    // move servos to 0 angle
    servo_set_angle(YAW_MOTOR_PIN, 0);
    servo_set_angle(ELEV_MOTOR_PIN, 0);
    sleep_ms(1000);
    disable_servo(YAW_MOTOR_PIN);
    disable_servo(ELEV_MOTOR_PIN);

    float yaw_sum = 0.0f;
    float elev_sum = 0.0f;
    int imu_read = 0;

    for (int x = 0; x < 10; x++) {
        if (imu_update()) {
            yaw_sum += get_yaw_angle();
            elev_sum += get_panel_elevation();
            imu_read++; // imu might not read so divide by the times it was ACTUALLY read
        }
    }
    if (imu_read == 0) {
        printf("IMU failed to read.\n"); // assume 0 degree offset - bad i know
        return;
    }
    yaw_error = yaw_error / imu_read;
    elev_error = elev_error / imu_read;
}

// TO-DO: NEED THE READ INA HERE - NEEDS TO GO WITH LOGGING FUNCTIONS TO PICO
// need to research into writing to pico... turns out managing flash storage isn't just open file, write to file, save file.
// im regretting using C now

void move_servos(float new_yaw_angle, float new_elev_angle) {
    servo_set_angle(YAW_MOTOR_PIN, last_yaw_angle);
    // read INA here
    sleep_ms(100);
    servo_set_angle(YAW_MOTOR_PIN, new_yaw_angle);
    // read INA here again
    sleep_ms(500);
    disable_servo(YAW_MOTOR_PIN);
    servo_set_angle(ELEV_MOTOR_PIN, last_elev_angle);
    // read INA here again
    sleep_ms(100);
    servo_set_angle(ELEV_MOTOR_PIN, new_elev_angle);
    // read INA here again
    sleep_ms(500);
    disable_servo(ELEV_MOTOR_PIN);

    last_yaw_angle = new_yaw_angle;
    last_elev_angle = new_elev_angle;
}

int main(void) {
    stdio_init_all();
    
    // #define SET_RTC   // comment this out after the first successful run

    // #ifdef SET_RTC
    // // this is a really stupid way of doing this
    //     rtc_date_time now = { .seconds = 0, .minutes = 56, .hours = 2, .day = 6, .date = 28, .month = 11, .year = 2026 };
    //     if (!rtc_set_time(&now, i2c0)) printf("RTC set failed\n");
    // #endif

    // all of this can go afterwards with the USB menu implemented, but keep for now
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    while (!stdio_usb_connected()) {
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        sleep_ms(100);
    }
    printf("Connected\n");
    gpio_put(PICO_DEFAULT_LED_PIN, 1);

    // init all I2C components, RTC timer excluded
    initilise_I2C();
    if (!imu_init(I2C_CHANNEL)) printf("IMU init failed.\n");
    if (!INA_init(I2C_CHANNEL, INA_TRACKER_IN)) printf("Tracker panel power input INA219 failed.\n");
    if (!INA_init(I2C_CHANNEL, INA_TRACKER_OUT)) printf("Tracker panel power out INA219 failed.\n");
    if (!INA_init(I2C_CHANNEL, INA_FIXED_IN)) printf("Fixed panel input INA219 failed.\n");
    bi_decl(bi_2pins_with_func(SDA_PIN, SCL_PIN, GPIO_FUNC_I2C));

    // init relevant gpio/pwm pins for servo motors
    servo_init(YAW_MOTOR_PIN);
    servo_init(ELEV_MOTOR_PIN);
    pwm_set_gpio_level(YAW_MOTOR_PIN, 0); // disable servo motors during startup
    pwm_set_gpio_level(ELEV_MOTOR_PIN, 0); 

    // all struct data for various things
    rtc_date_time UTC; // stores all UTC time
    sun_pos sun_position; // stores sun azimuth and elevation
    INA_data tracker_in; // stores input power/current/voltage for tracking solar panel
    INA_data tracker_out; // stores output/board power/current/voltage for tracking solar panel
    INA_data fixed_in; // stores input power/current/voltage for fixed solar panel

    calibrate_servo_offset();

    absolute_time_t one_second = get_absolute_time();
    absolute_time_t five_minutes = get_absolute_time();

    while (true) {
        // run loop with 5 minute and 1 sec intervals
        // every 5 mins calculate sun's pos, read imu, input last servo motor angle, move to new angle, set servos off
        // every 1 sec, read all INA values and store in the structs. Write the data to a file on pico
        // MAYBE: include read for USB connect to put the menu up to allow extraction of data, etc using keyboard interrupt. 
        //        As part of the above, include multiple modes. One allows for manual input of servo angles for the simulation testing.
        //        Another will allow for normal use, ie. reset file and continue.
        
        if (time_reached(one_second)) {
            one_second = delayed_by_ms(one_second, SECOND_MS);

        }

        if (time_reached(five_minutes)) {
            five_minutes = delayed_by_ms(five_minutes, FIVE_MINUTE_MS);

            rtc_get_current_time(&UTC, I2C_CHANNEL);
            sun_position = get_sun_position(&UTC, LATITUDE, LONGITUDE);
            printf("Azimuth%f  :  Elevation%f\n", sun_position.azimuth, sun_position.elevation);

            if (imu_update()) {
                yaw_angle = get_yaw_angle();
                elev_angle = get_panel_elevation();
                printf("Current Yaw: %.1f   |   Current Panel Elev: %.1f\n", yaw_angle, elev_angle);
            }

            float new_yaw_angle = (sun_position.azimuth - 90.0f) + yaw_error;
            float new_elev_angle = sun_position.elevation + elev_error;

            move_servos(new_yaw_angle, new_elev_angle);
        }

        sleep_ms(10);
    }
}