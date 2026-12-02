#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include"servo.h"

#define SERVO_PIN 15
#define MIN_PULSE_US 550 // at 490 it does complete 180 so added buffer
#define MAX_PULSE_US 2450 // calibrated values

static float last_angle = 0.0f;

void servo_init(uint gpio) {
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    uint slice_num = pwm_gpio_to_slice_num(gpio);

    pwm_config config = pwm_get_default_config();
    
    // 150e6/1e6 = 150. Pico at 150MHz, so 150/150 gives 1MHz per PWM clock
    pwm_config_set_clkdiv(&config, (float)clock_get_hz(clk_sys) / 1000000.0f);
    
    // wrapping clock to 20,000 = 1MHz/20k = 50Hz = 0.2ms, shit needed for servo control
    pwm_config_set_wrap(&config, 20000 - 1);
    
    pwm_init(slice_num, &config, true);

    // setting to 0 in case pin is held high or smth
    pwm_set_gpio_level(gpio, 0);
}

void servo_set_angle(uint gpio, float angle, float min_angle, float max_angle) {
    // servos limited to 180, just realised i could use continuous servos and use PID for full rotation... Too bad!
    if (angle < min_angle) angle = min_angle;
    if (angle > max_angle) angle = max_angle;
    last_angle = angle;

    uint16_t pulse_length_us = (uint16_t)((angle / 180.0f) * (MAX_PULSE_US - MIN_PULSE_US)) + MIN_PULSE_US;
    pwm_set_gpio_level(gpio, pulse_length_us);
}

void disable_servo(uint gpio) {
    pwm_set_gpio_level(gpio, 0);
}