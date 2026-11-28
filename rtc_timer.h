#ifndef RTC_TIMER_H
#define RTC_TIMER_H

#include <stdint.h>
#include <hardware/i2c.h>

typedef struct {
    int16_t year;
    int16_t month;
    int16_t day;
    int16_t hours;
    int16_t minutes;
    int16_t seconds;
    int16_t date;
} rtc_date_time;

void rtc_get_current_time(rtc_date_time *time, i2c_inst_t *I2C);

// temp func needed to set RTC UTC time correctly
bool rtc_set_time(const rtc_date_time *time, i2c_inst_t *I2C);

#endif