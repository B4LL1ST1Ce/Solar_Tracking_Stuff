#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "rtc_timer.h"

#define I2C_CHANNEL i2c0
#define SDA_PIN  4   // GP4 = physical pin 6
#define SCL_PIN  5   // GP5 = physical pin 7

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
    
    rtc_date_time UTC;

    while (true) {
        rtc_get_current_time(&UTC, I2C_CHANNEL);
        printf("%04d-%02d-%02d %02d:%02d:%02d\n", UTC.year, UTC.month, UTC.date, UTC.hours, UTC.minutes, UTC.seconds);

        sleep_ms(2000);
    }
}