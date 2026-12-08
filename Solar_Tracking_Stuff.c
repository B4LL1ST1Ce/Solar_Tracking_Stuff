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
#include "logger.h"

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
#define SIMULATED_MINUTES_PASSED 10

float yaw_error = 0.0f;
float elev_error = 0.0f;
float yaw_angle = 0.0f;
float last_yaw_angle = 0.0f;
float elev_angle = 0.0f;
float last_elev_angle = 0.0f;

uint8_t sim_hour = 8; // set to start at 8:00am like the actual test :(
uint8_t sim_minute = 0;

const uint8_t ina_addr[3] = {INA_TRACKER_IN, INA_TRACKER_OUT, INA_FIXED_IN };
double minute_mwh[3] = {0};
double minute_mw_sum[3] = {0};
int minute_samples = 0;
uint8_t minute_flags = 0;      // e.g. set LOG_FLAG_MOVED when servos move
absolute_time_t last_sample;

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
    yaw_error = (yaw_sum / imu_read) - 90.0f; // servo is 90 deg off, so 0 on servo is actually 90 on imu
    elev_error = elev_sum / imu_read;
}

// manually samples the the INA during sim testing cause weather is unsuitable for actual testing
void sample_manual() {
    printf("Logging at %02u:%02u ... ", sim_hour, sim_minute);

    double mw_sum[3] = {0};
    int good[3] = {0};

    // average 20 samples over 2 seconds 
    for (int s = 0; s < 20; s++) {
        for (int i = 0; i < 3; i++) {
            INA_data d;
            if (read_INA(&d, ina_addr[i])) {
                mw_sum[i] += d.mw;
                good[i]++;
            }
        }
        sleep_ms(100);
    }

    rtc_date_time UTC;
    rtc_get_current_time(&UTC, I2C_CHANNEL);

    log_record_t r = {0};
    r.year = UTC.year;
    r.month = UTC.month;
    r.day = UTC.date;
    r.hour = sim_hour; 
    r.minute = sim_minute;
    r.second = 0;
    r.flags = LOG_FLAG_MANUAL;

    for (int i = 0; i < 3; i++) {
        float avg = good[i] ? (float)(mw_sum[i] / good[i]) : 0.0f;
        r.avg_mw[i] = avg;
        r.energy_mwh[i] = avg * (SIMULATED_MINUTES_PASSED / 60.0f);   // assuming simulated movements every 10 mins 
    }

    if (logger_add(&r)) {
        printf("tracker %.1f mW, board %.1f mW, fixed %.1f mW  (yaw %.0f, elev %.0f)\n",
               r.avg_mw[0], r.avg_mw[1], r.avg_mw[2], last_yaw_angle, last_elev_angle);
    } else {
        printf("LOG WRITE FAILED\n");
    }

    // Move the simulated clock on by one step
    sim_minute += SIMULATED_MINUTES_PASSED;
    while (sim_minute >= 60) { sim_minute -= 60; sim_hour++; }
}

void sample_energy() {
    absolute_time_t now = get_absolute_time();
    double dt_h = absolute_time_diff_us(last_sample, now) / 3.6e9;   // µs -> hours
    last_sample = now;

    for (int i = 0; i < 3; i++) {
        INA_data d;
        if (read_INA(&d, ina_addr[i])) {
            minute_mwh[i] += d.mw * dt_h;
            minute_mw_sum[i] += d.mw;
        }
    }
    minute_samples++;
}

void sleep_and_sample(int wait_ms) {
    for (int x = 0; x < wait_ms; x += 50) {
        sample_energy();
        sleep_ms(50);
    }

}

void move_servos(float new_yaw_angle, float new_elev_angle) {
    // clamp it
    if (new_yaw_angle < 0.0f) new_yaw_angle = 0.0f;
    if (new_yaw_angle > 180.0f) new_yaw_angle = 180.0f;
    if (new_elev_angle < 0.0f) new_elev_angle = 0.0f;
    if (new_elev_angle > 180.0f) new_elev_angle = 180.0f;

    // move it to last angle (shouldnt have moved hopefully) and then move it to new angle
    // servos are disabled after so they're not constantly pulling current
    servo_set_angle(YAW_MOTOR_PIN, last_yaw_angle);
    sleep_and_sample(100);
    servo_set_angle(YAW_MOTOR_PIN, new_yaw_angle);
    sleep_and_sample(1000);
    disable_servo(YAW_MOTOR_PIN);

    servo_set_angle(ELEV_MOTOR_PIN, last_elev_angle);
    sleep_and_sample(100);
    servo_set_angle(ELEV_MOTOR_PIN, new_elev_angle);
    sleep_and_sample(1000);
    disable_servo(ELEV_MOTOR_PIN);

    last_yaw_angle  = new_yaw_angle;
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
    logger_init();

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
    absolute_time_t one_minute = make_timeout_time_ms(60 * 1000);

    bool manual_mode = false;
    last_sample = get_absolute_time();

    while (true) {
        // record INA data every second - KEEP FOR MANUAL MODE
        if (time_reached(one_second)) {
            one_second = delayed_by_ms(one_second, SECOND_MS);
            sample_energy();
        }

        // log the INA data to flash every minute
        if (!manual_mode && time_reached(one_minute)) {
            one_minute = delayed_by_ms(one_minute, 60 * 1000);

            rtc_get_current_time(&UTC, I2C_CHANNEL);

            log_record_t r = {0};
            r.year = UTC.year;
            r.month = UTC.month;
            r.day = UTC.date;
            r.hour = UTC.hours;
            r.minute = UTC.minutes; 
            r.second = UTC.seconds;
            r.flags = minute_flags;
            if (sun_position.elevation > 2.0f) r.flags |= LOG_FLAG_SUN_UP;

            for (int i = 0; i < 3; i++) {
                r.energy_mwh[i] = (float)minute_mwh[i];
                r.avg_mw[i] = minute_samples ? (float)(minute_mw_sum[i] / minute_samples) : 0.0f;
            }

            if (!logger_add(&r)) printf("Failed to add log\n");

            // reset for the next minute
            for (int i = 0; i < 3; i++) { minute_mwh[i] = 0; minute_mw_sum[i] = 0; }
            minute_samples = 0;
            minute_flags = 0;
        }

        if (!manual_mode && time_reached(five_minutes)) {
            five_minutes = delayed_by_ms(five_minutes, FIVE_MINUTE_MS);

            rtc_get_current_time(&UTC, I2C_CHANNEL);
            sun_position = get_sun_position(&UTC, LATITUDE, LONGITUDE);
            printf("Azimuth%f  :  Elevation%f\n", sun_position.azimuth, sun_position.elevation);

            // just realised this is basically useless outside of verifying if it's close which i no longer am
            if (imu_update()) {
                yaw_angle = get_yaw_angle();
                elev_angle = get_panel_elevation();
                printf("Current Yaw: %.1f   |   Current Panel Elev: %.1f\n", yaw_angle, elev_angle);
            }

            float new_yaw_angle = (sun_position.azimuth - 90.0f) - yaw_error;
            float new_elev_angle = sun_position.elevation - elev_error;

            // dont want it to move if the sun isn't up, just wasting energy atp
            if (sun_position.elevation > 2.0f) {
                move_servos(new_yaw_angle, new_elev_angle);
                minute_flags |= LOG_FLAG_MOVED;
            }
        }

        // ew, but it gets stuck in manual the other way :(
        int k = getchar_timeout_us(0);
        if (k == 'm') {
            manual_mode = !manual_mode;
            // misreads the samples per min, messing up the thing 
            for (int i = 0; i < 3; i++) { minute_mwh[i] = 0; minute_mw_sum[i] = 0; }
            minute_samples = 0;
            last_sample = get_absolute_time();
            printf(manual_mode ? "Manual Mode\n" : "Tracker Mode\n");
        } else if (manual_mode) {
            switch (k) {
                case 'd': move_servos(last_yaw_angle + 1, last_elev_angle); break;
                case 'D': move_servos(last_yaw_angle + 10, last_elev_angle); break;
                case 'a': move_servos(last_yaw_angle - 1, last_elev_angle); break;
                case 'A': move_servos(last_yaw_angle - 10, last_elev_angle); break;
                case 'w': move_servos(last_yaw_angle, last_elev_angle + 1); break;
                case 'W': move_servos(last_yaw_angle, last_elev_angle + 10); break;
                case 's': move_servos(last_yaw_angle, last_elev_angle - 1); break;
                case 'S': move_servos(last_yaw_angle, last_elev_angle - 10); break;
                case 't': sim_hour = 8; sim_minute = 0; break;
                case 'r': sample_manual(); break;
            }
        } else {
            switch (k) {
                case 'q': printf("Dumping records...\n"); logger_dump_csv(); break;
                case 'e':
                printf("Erase all %lu records? Press Y to confirm\n", (unsigned long)logger_count());
                if (getchar_timeout_us(10 * 1000000) == 'Y') { 
                    printf(logger_erase() ? "Log erased\n" : "Erase FAILED\n");
                } else {
                    printf("Cancelled\n");
                }  
                break;
            }
        } 
        sleep_ms(10);
    }
}