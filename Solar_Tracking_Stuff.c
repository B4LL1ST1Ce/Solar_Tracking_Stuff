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
#define SDA_PIN 4
#define SCL_PIN 5
#define YAW_MOTOR_PIN 16
#define ELEV_MOTOR_PIN 17
#define latitude 52.0565
#define longitude -2.7160

#define INA_TRACKER_IN 0x40
#define INA_TRACKER_OUT 0x40
#define INA_FIXED_IN 0x40

void initilise_I2C() {
    i2c_init(I2C_CHANNEL, 100 * 1000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);
}

int main(void) {
    stdio_init_all();

    initilise_I2C();
    if (!imu_init(i2c0)) printf("IMU init failed\n");

    bi_decl(bi_2pins_with_func(PICO_DEFAULT_I2C_SDA_PIN, PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C)); // needs to go in main
    bi_decl(bi_program_description("INA219 I2C example for the Raspberry Pi Pico")); // needs to go in main

    // #define SET_RTC   // comment this out after the first successful run

    // #ifdef SET_RTC
    // // this is a really stupid way of doing this
    //     rtc_date_time now = { .seconds = 0, .minutes = 56, .hours = 2, .day = 6, .date = 28, .month = 11, .year = 2026 };
    //     if (!rtc_set_time(&now, i2c0)) printf("RTC set failed\n");
    // #endif

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    while (!stdio_usb_connected()) {
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        sleep_ms(100);
    }
    printf("Connected\n");
    gpio_put(PICO_DEFAULT_LED_PIN, 1);

    servo_init(YAW_MOTOR_PIN);
    
    rtc_date_time UTC;
    sun_pos sun_position;

    int pulse = 1500;
    pwm_set_gpio_level(YAW_MOTOR_PIN, pulse);

    while (true) {
        // rtc_get_current_time(&UTC, I2C_CHANNEL);
        // sun_position = get_sun_position(&UTC, latitude, longitude);
        
        // printf("%04d-%02d-%02d %02d:%02d:%02d\n", UTC.year, UTC.month, UTC.date, UTC.hours, UTC.minutes, UTC.seconds);
        // printf("%f  :  %f\n", sun_position.azimuth, sun_position.elevation);

        // if (imu_update()) {
        //     printf("Yaw %.1f  Roll %.1f  Panel elev %.1f\n",get_yaw_angle(), get_roll_angle(), get_panel_elevation());
        // }

        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) { sleep_ms(10); continue; }

        switch (c) {
            case 'd': pulse += 10; break;
            case 'a': pulse -= 10; break;
            case 'w': pulse += 50; break;
            case 's': pulse -= 50; break;
            case 'c': pulse = 1500; break;
        }

        // clamp jic
        if (pulse > 2600) pulse = 2600;
        if (pulse < 400) pulse = 400;

        pwm_set_gpio_level(YAW_MOTOR_PIN, pulse);
        printf("pulse = %d us\n", pulse);

        // sleep_ms(2000);
    }
}