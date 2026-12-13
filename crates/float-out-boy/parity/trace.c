// Drive unmodified lukash/refloat modules. See generate.sh for the pinned revision.
#include <stdio.h>
#include "pid.h"
#include "booster.h"
#include "brake_tilt.h"
#include "torque_tilt.h"
#include "turn_tilt.h"
#include "lib/utils.h"

static const RefloatConfig cfg = {
    .kp = 1.25f, .kp2 = .35f, .ki = .05f, .ki_limit = 12,
    .kp_brake = 1.8f, .kp2_brake = .65f,
    .booster_angle = 4, .booster_ramp = 3, .booster_current = 12,
    .brkbooster_angle = 5, .brkbooster_ramp = 2, .brkbooster_current = 8,
    .atr = { .filter = {.1f, .05f, .08f, 18, 6}, .transition_boost = 2 },
    .atr_strength_up = 2, .atr_strength_down = 1, .atr_angle_limit = 8,
    .atr_amps_accel_ratio = 6, .atr_amps_decel_ratio = 8, .atr_speed_boost = .5f,
    .braketilt_strength = 10, .braketilt_lingering = 2,
    .torque_tilt.filter = {.1f, .05f, .08f, 18, 6},
    .torquetilt_strength = .2f, .torquetilt_strength_regen = .1f,
    .torquetilt_start_current = 3, .torquetilt_angle_limit = 5,
    .turn_tilt.filter.time_constant = .1f, .turntilt_strength = 10,
    .turntilt_angle_limit = 4, .turntilt_start_angle = 2,
    .turntilt_start_erpm = 500, .turntilt_erpm_boost = 100,
    .turntilt_erpm_boost_end = 5000, .turntilt_yaw_aggregate = 30,
};

static void ride(int hz) {
    PID pid;
    Booster booster;
    TorqueTilt torque;
    ATR atr;
    BrakeTilt brake;
    TurnTilt turn;
    pid_init(&pid);
    pid_configure(&pid, hz);
    booster_init(&booster);
    booster_configure(&booster, hz);
    torque_tilt_init(&torque);
    torque_tilt_configure(&torque, &cfg, hz);
    atr_init(&atr);
    atr_configure(&atr, &cfg, hz);
    brake_tilt_init(&brake);
    brake_tilt_configure(&brake, &cfg, hz);
    turn_tilt_init(&turn);
    turn_tilt_configure(&turn, &cfg, hz);
    const float dt = 1.f / hz;
    // Each row continues the previous state. Signed current selects drive or regen.
    const struct { int ticks, rpm, amps, accel, pitch, rate, slip; } phases[] = {
        {1, 500, 8, 360, 2, 10, 0}, {1, 501, 8, 720, 2, 10, 0},
        {60, 1500, 32, 1800, -8, -14, 0}, {120, 6500, 18, 0, -5, 15, 0},
        {80, 4000, -12, -3600, 6, 8, 0}, {80, 4000, 4, 0, 0, 0, 0},
        {32, 250, 2, 0, 1, -5, 0}, {1, -500, 8, -720, -2, -10, 0},
        {1, -501, 8, -720, -2, -10, 0}, {140, -6000, 32, -720, 8, -18, 0},
        {24, -6000, 32, -5400, 6, -9, 1}, {130, -3000, -12, 3600, -6, 3, 0},
        {160, -1000, 0, 0, 0, 0, 0},
    };
    IMU imu = {0};
    for (size_t i = 0; i < array_size(phases); ++i) {
        const typeof(*phases) p = phases[i];
        MotorData m = {.erpm = p.rpm, .abs_erpm = fabsf((float)p.rpm), .erpm_sign = sign(p.rpm),
                       .forward = p.rpm >= 0, .braking = p.amps < 0,
                       .torque = p.amps * sign(p.rpm) * TORQUE_CONSTANT_COMPAT,
                       .acceleration.value = p.accel};
        imu.balance_pitch = p.pitch;
        imu.pitch_rate = p.rate;
        for (int tick = 0; tick < p.ticks; ++tick) {
            imu.yaw += 60 * dt;
            pid_update(&pid, 0, &m, &imu, &cfg, dt);
            booster_update(&booster, &m, &cfg, -p.pitch);
            turn_tilt_aggregate(&turn, &imu, dt);
            torque_tilt_update(&torque, &m, &cfg, p.slip, dt);
            atr_update(&atr, &m, &cfg, p.slip, dt);
            brake_tilt_update(&brake, &m, &atr, p.slip, -p.pitch, dt);
            turn_tilt_update(&turn, &m, &cfg, p.slip, dt);
        }
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
               hz, p.ticks, p.rpm, p.amps, p.accel, p.pitch, p.rate, p.slip,
               pid.p, pid.i, pid.rate_p, booster.torque.value, atr.accel_diff,
               atr.setpoint.value, atr.transition_boost, brake.setpoint.value,
               torque.setpoint.value, turn.setpoint.value);
    }
}

int main(void) {
    puts("Hz,ticks,erpm,amps,erpm/s,pitch,deg/s,slip,P,I,rateP,booster,diff,atr,boost,brake,torque,turn");
    ride(500);
    ride(720);
    ride(1000);
}
