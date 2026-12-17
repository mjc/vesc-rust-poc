// Host bridge for the pinned Refloat running loop. Both controllers receive
// the same sensor definitions. The simulated motor returns actual interval Iq.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "data.h"
#include "lib/utils.h"
#include "pid_control.inc"

static float rpm, iq, duty, volts;
static systime_t host_ticks;
static bool wheelslip_enabled;
static bool wheelslip_trace;
static systime_t read_time_ticks(void) { return host_ticks; }
static float read_rpm(void) { return rpm; }
static float read_speed(void) { return rpm * (2 * M_PI * 0.1325 / (60 * 15)); }
static float read_current(void) { return iq * sign(rpm); }
static float read_iq(void) { return iq; }
static float read_duty(void) { return duty; }
static float read_volts(void) { return volts; }
static float read_pack(void) { return duty * iq; }
static float zero(void) { return 0; }
static float temperature(void) { return 30; }

vesc_c_if host_api = {
    .malloc = malloc, .free = free, .mc_get_rpm = read_rpm,
    .mc_get_speed = read_speed, .mc_get_distance = zero,
    .mc_get_tot_current_filtered = read_current,
    .mc_get_tot_current_directional_filtered = read_iq,
    .mc_get_duty_cycle_now = read_duty,
    .mc_get_tot_current_in_filtered = read_pack,
    .mc_get_input_voltage_filtered = read_volts,
    .mc_temp_fet_filtered = temperature, .mc_temp_motor_filtered = temperature,
    .system_time_ticks = read_time_ticks,
};

static void update_wheelslip(Data *d) {
    bool previous = d->state.wheelslip;
#include "wheelslip.inc"
    if (wheelslip_trace && previous != d->state.wheelslip) {
        fprintf(
            stderr,
            "wheelslip=%d tick=%u\n",
            d->state.wheelslip,
            (unsigned)(host_ticks * 500 / SYSTEM_TICK_RATE_HZ)
        );
    }
}

// The mount is level and the base reference stays at zero. Wheelslip detection
// runs only for the support-contact experiment.
static void update(Data *d, float dt) {
    motor_data_update(&d->motor, dt);
    if (wheelslip_enabled) {
        host_ticks += (systime_t)(dt * SYSTEM_TICK_RATE_HZ);
        time_update(&d->time, d->state.state);
        update_wheelslip(d);
    }
    float setpoint = 0;
#include "adjustments.inc"
    pid_control(d, dt);
}

int main(int argc, char **argv) {
    Data d = {0};
    bool symmetric_35 = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--symmetric-35") == 0) {
            symmetric_35 = true;
        } else {
            fprintf(stderr, "usage: rolling [--symmetric-35]\n");
            return 2;
        }
    }
    d.float_conf = (RefloatConfig){
#include "defaults.inc"
    };
    // Explicit diagnostic variant. Leave the upstream PID function intact.
    if (getenv("KEEL_COMPARE_ZERO_KI")) {
        d.float_conf.ki = 0;
    }
    d.state.mode = MODE_NORMAL;
    d.state.state = STATE_RUNNING;
    wheelslip_enabled = getenv("KEEL_COMPARE_WHEELSLIP") != NULL;
    wheelslip_trace = getenv("KEEL_COMPARE_WHEELSLIP_TRACE") != NULL;
    motor_data_init(&d.motor);
    d.motor.speed_constant = 1.0 / 0.62775;
    d.motor.current_max = 55;
    d.motor.current_min = 35;
    if (symmetric_35) {
        d.motor.current_max = 35;
        d.motor.current_min = 35;
    }
    d.motor.battery_current_max = 22;
    d.motor.battery_current_min = 6;
    motor_data_configure(&d.motor, d.float_conf.atr_filter, 500);
    if (wheelslip_enabled) {
        // SMA configuration resets before assigning its window length.
        // Reset again now that its backing memory and length are initialized.
        sma_reset(&d.motor.acceleration);
        d.motor.duty_max_with_margin = 0.90f; // fixture max duty 0.95 minus upstream 0.05
        time_init(&d.time);
    }
    motor_control_init(&d.motor_control);
    pid_init(&d.pid);
    pid_configure(&d.pid, 500);
    booster_init(&d.booster);
    booster_configure(&d.booster, 500);
    ema_init(&d.balance_current);
    ema_configure(&d.balance_current, 25, 500);
    torque_tilt_init(&d.torque_tilt);
    torque_tilt_configure(&d.torque_tilt, &d.float_conf, 500);
    atr_init(&d.atr);
    atr_configure(&d.atr, &d.float_conf, 500);
    brake_tilt_init(&d.brake_tilt);
    brake_tilt_configure(&d.brake_tilt, &d.float_conf, 500);
    turn_tilt_init(&d.turn_tilt);
    turn_tilt_configure(&d.turn_tilt, &d.float_conf, 500);
    float pitch, rate;
    while (scanf("%f%f%f%f%f%f", &pitch, &rate, &rpm, &iq, &duty, &volts) == 6) {
        d.imu.balance_pitch = d.imu.pitch = -pitch * 180 / M_PI;
        d.imu.pitch_rate = -rate * 180 / M_PI;
        update(&d, 0.002f);
        printf("%.9g %.9g %.9g %.9g\n", d.motor_control.requested_current,
               d.atr.setpoint.value, d.torque_tilt.setpoint.value,
               motor_data_torque_to_current(&d.motor, d.pid.i));
        fflush(stdout);
    }
    motor_data_destroy(&d.motor);
    return ferror(stdin) ? 1 : 0;
}
