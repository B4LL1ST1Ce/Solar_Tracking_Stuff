#include "rtc_timer.h"
#include "sun_position.h"
#include <math.h>
#include <stdio.h>
#include <stddef.h>

#define DEG2RAD(x) ((x) * (M_PI / 180.0))
#define RAD2DEG(x) ((x) * (180.0 / M_PI))

double longitude;
double latitude;

double wrap_360(double angle)
{
    angle = fmod(angle, 360.0);
    if (angle < 0.0) angle += 360.0;
    return angle;
}

double get_julian_time(const rtc_date_time *time) {
    // julian first month is march, rather than jan due to leap years
    int year = time->year;
    int month = time->month;
    if (month <= 2) {
        year -= 1;
        month += 12;
    }
    
    int X = year/100;
    int Y = 2-X+X/4;

    // turns gregorian date into julian days (days from 4713BC) - this is horrible and idk how to explain what it even is either, i just copied equation from jean meeus
    double julian_day = floor(365.25*(year+4716)) + floor(30.6001*(month+1))+ time->date+Y-1524.5 + (time->hours + time->minutes / 60.0 + time->seconds / 3600.0) / 24.0;

    double julian_century = (julian_day - 2451545) / 36525;

    return julian_century;
}

// Need to get the azimuth and elevation to compare with IMU to know where to move to. 
sun_pos get_sun_position(const rtc_date_time *time, double latitude, double longitude) {

    sun_pos result;
    double julian_time = get_julian_time(time);

    // I won't even pretend to fully understand all of this, literally copied from pages 165 onwards of https://auass.com/wp-content/uploads/2021/01/Astronomical-Algorithms.pdf.
    // L0: mean longitude of sun (where it WOULD be if Earth's orbit were perfect circle), in degrees.
    // M: mean anomaly of sun and earth (in degrees).
    // e: how elliptical earth's orbit is (0 = circle).
     
    double L0 = wrap_360(280.46646 + julian_time * (36000.76983 + julian_time * 0.0003032));
    double M = 357.52911 + (35999.05029 - 0.0001537 * julian_time) * julian_time;
    double e = 0.016708634 - julian_time * (0.000042037 + 0.0000001267 * julian_time);

    // Need to find Sun's equation of center (C) to get true longitude. 
    double M_rad = DEG2RAD(M); // C works in rads so need to convert
    double C  = (1.914602 - julian_time * (0.004817 + 0.000014 * julian_time)) * sin(M_rad) 
                + (0.019993 - 0.000101 * julian_time) * sin(2.0*M_rad) 
                + 0.000289 * sin(3.0 * M_rad);

    double true_long = L0 + C;

    // need to get apparent longitude to correct for nutation and abberation
    // notation = earth's wobble, abberation = earth is moving so sunglight arrives from a shifted direction
    double omega = DEG2RAD(125.04 - 1934.136 * julian_time);
    double app_long = true_long - 0.00569 - 0.00478 * sin(omega);

    // epsilon: earth's axial tilt
    // declination: latitude on earth where sun is overhead (changes w date)
    double eps0 = 23.0 + (26.0 + (21.448 - julian_time * (46.815 + julian_time * (0.00059 - julian_time * 0.001813))) / 60.0) / 60.0;
    double eps  = DEG2RAD(eps0 + 0.00256 * cos(omega));
    double decl = asin(sin(eps) * sin(DEG2RAD(app_long)));

    // need to account for difference in minutes (equation of time) due to orbit and tilt
    double y = tan(eps / 2.0);
    y *= y;
    double L0_rad = DEG2RAD(L0);
    double eot = 4.0 * RAD2DEG(y * sin(2.0 * L0_rad)
                               - 2.0 * e * sin(M_rad)
                               + 4.0 * e * y * sin(M_rad) * cos(2.0 * L0_rad)
                               - 0.5 * y * y * sin(4.0 * L0_rad)
                               - 1.25 * e * e * sin(2.0 * M_rad));
    
    // need to caulculte hour angle, how far past "sun noon" - don't really get it, but it's 
    double utc_min = time->hours * 60.0 + time->minutes + time->seconds / 60.0;
    double solar_min = fmod(utc_min + eot + 4.0 * longitude, 1440.0);
    if (solar_min < 0.0) solar_min += 1440.0;
    double hour_angle = DEG2RAD(solar_min / 4.0 - 180.0);
    
    // take declination, hour angle and latitude to find zenith and then elevation
    double lat_rad = DEG2RAD(latitude);
    double cos_zen = sin(lat_rad) * sin(decl) + cos(lat_rad) * cos(decl) * cos(hour_angle);
    if (cos_zen >  1.0) cos_zen =  1.0; // rounding guard thx claude
    if (cos_zen < -1.0) cos_zen = -1.0;

    double elevation = 90.0 - RAD2DEG(acos(cos_zen));

    double azimuth = RAD2DEG(atan2(sin(hour_angle), cos(hour_angle) * sin(lat_rad) - tan(decl) * cos(lat_rad))) + 180.0;

    // because air bends sunlight, "atmospheric refraction" needs to be accounted for
    // below equations are taken from pages 105 of https://auass.com/wp-content/uploads/2021/01/Astronomical-Algorithms.pdf
    double refraction = 0.0;
    if (elevation <= 85.0) {
        double te = tan(DEG2RAD(elevation));
        if (elevation > 5.0) {
            refraction = 58.1 / te - 0.07 / (te * te * te) + 0.000086 / pow(te, 5);
        } else if (elevation > -0.575) {
            refraction = 1735.0 + elevation * (-518.2 + elevation * (103.4 + elevation * (-12.79 + elevation * 0.711)));
        } else {
            refraction = -20.774 / te;
        }
    }
    elevation += refraction / 3600.0; // needs to be in arc-seconds thx claude

    result.azimuth = wrap_360(azimuth);
    result.elevation = elevation;
    return result;
}