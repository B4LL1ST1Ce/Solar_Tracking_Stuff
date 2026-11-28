#include <stdbool.h>
#include <stdint.h>
#include "rtc_timer.h"

typedef struct {
    double azimuth;
    double elevation;
} sun_pos;

double get_julian_time(const rtc_date_time *time);

sun_pos get_sun_position(const rtc_date_time *time, double latitude, double longitude);