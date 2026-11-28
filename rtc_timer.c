#include "rtc_timer.h"
#include "pico/stdlib.h"

#define RTC_ADDRESS 0x68

static i2c_inst_t *rtc_I2C;

static uint8_t binary_to_decimal(uint8_t value) {
    return (value / 16 * 10) + (value % 16);
}

void rtc_get_current_time(rtc_date_time *time, i2c_inst_t *I2C) {
    rtc_I2C = I2C;
    uint8_t reg = 0x00;
    uint8_t buf[7];

    i2c_write_blocking(rtc_I2C, RTC_ADDRESS, &reg, 1, true);
    i2c_read_blocking(rtc_I2C, RTC_ADDRESS, buf, 7, false);

    // for some reason day is day of the week not day of the month which makes sense when i think about it but that still annoys me
    time->seconds = binary_to_decimal(buf[0] & 0x7F);
    time->minutes = binary_to_decimal(buf[1] & 0x7F);
    time->hours = binary_to_decimal(buf[2] & 0x3F);
    time->day = binary_to_decimal(buf[3] & 0x07);
    time->date = binary_to_decimal(buf[4] & 0x3F);
    time->month = binary_to_decimal(buf[5] & 0x1F);
    time->year = binary_to_decimal(buf[6]) + 2000;
}

// It is almost 3am and this part was written by AI, it's literally just the reverse of the get time func, I just cba to rewrite it all out when ai can do it in 2 secs
// Decimal (0-99) -> BCD, e.g. 45 -> 0x45
static uint8_t decimal_to_bcd(uint8_t val) {
    return (uint8_t)(((val / 10) << 4) | (val % 10));
}

// Set the RTC. Pass the time in UTC. Returns false if the I2C write fails.
bool rtc_set_time(const rtc_date_time *time, i2c_inst_t *I2C) {
    rtc_I2C = I2C;

    uint8_t buf[8];
    buf[0] = 0x00;                                    // start at the seconds register
    buf[1] = decimal_to_bcd(time->seconds) & 0x7F;    // bit 7 = 0 (also starts a DS1307)
    buf[2] = decimal_to_bcd(time->minutes);
    buf[3] = decimal_to_bcd(time->hours) & 0x3F;      // bit 6 = 0 -> 24-hour mode
    buf[4] = decimal_to_bcd(time->day);               // day of week, 1-7
    buf[5] = decimal_to_bcd(time->date);
    buf[6] = decimal_to_bcd(time->month);
    buf[7] = decimal_to_bcd((uint8_t)(time->year - 2000));

    if (i2c_write_blocking(rtc_I2C, RTC_ADDRESS, buf, 8, false) != 8) {
        return false;
    }

    // DS3231 only: clear the Oscillator Stop Flag (bit 7 of status reg 0x0F)
    // so it can later be used to detect a power loss. On a DS1307 0x0F is
    // spare RAM, so this is harmless.
    uint8_t reg = 0x0F, status;
    if (i2c_write_blocking(rtc_I2C, RTC_ADDRESS, &reg, 1, true) != 1) return false;
    if (i2c_read_blocking(rtc_I2C, RTC_ADDRESS, &status, 1, false) != 1) return false;
    uint8_t clr[2] = { 0x0F, (uint8_t)(status & 0x7F) };
    return i2c_write_blocking(rtc_I2C, RTC_ADDRESS, clr, 2, false) == 2;
}
