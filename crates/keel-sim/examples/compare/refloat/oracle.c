// Generate reference vectors using the pinned C sources documented in refloat.rs.
// Level riding with setpoint zero, soft start complete and booster disabled.
#include <stdio.h>
#include <math.h>
#include "pid.h"

int main(void) {
    PID pid;
    EMA current;
    MotorData md = {.speed_constant = 1.0 / 0.62775};
    RefloatConfig cfg = {.kp=20, .kp2=0.6f, .ki=0.005f, .ki_limit=0, .kp_brake=1, .kp2_brake=1};
    pid_init(&pid);
    pid_configure(&pid, 500);
    ema_init(&current);
    ema_configure(&current, 25, 500);
    // External angles and rates are nose-down positive. IMU fields are nose-up.
    double angle, rate, erpm, dt;
    while (scanf("%lf %lf %lf %lf", &angle, &rate, &erpm, &dt) == 4) {
        IMU imu = {.balance_pitch = -angle * 180 / M_PI, .pitch_rate = -rate * 180 / M_PI};
        md.erpm = erpm;
        pid_update(&pid, 0, &md, &imu, &cfg, dt);
        float amps = motor_data_torque_to_current(&md, pid.p + pid.i)
                     + motor_data_torque_to_current(&md, pid.rate_p);
        ema_update(&current, fminf(60, fmaxf(-60, amps)));
        printf("%.9g\n", current.value);
    }
}
