#include "pico/stdlib.h"
#include "hardware/pwm.h"

void servo_init(uint gpio);

void servo_set_angle(uint gpio, float angle);

void disable_servo(uint gpio);