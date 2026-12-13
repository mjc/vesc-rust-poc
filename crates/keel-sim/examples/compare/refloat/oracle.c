// Compile with the exact pid_control function extracted from upstream main.c.
#include <stdio.h>
#include <math.h>
#include "data.h"
#include "lib/utils.h"
#include "pid_control.inc"

int main(void) {
    Data d = {0};
    d.float_conf = (RefloatConfig){.kp=20, .kp2=0.6f, .ki=0.005f, .ki_limit=30,
                                   .kp_brake=1, .kp2_brake=1};
    d.motor.speed_constant = 1.0 / 0.62775;
    d.motor.current_max = d.motor.current_min = d.softstart_pid_limit = 60;
    d.state.mode = MODE_NORMAL;
    pid_init(&d.pid);
    pid_configure(&d.pid, 500);
    booster_init(&d.booster);
    booster_configure(&d.booster, 500);
    ema_init(&d.balance_current);
    ema_configure(&d.balance_current, 25, 500);
    double angle, rate, erpm, dt;
    while (scanf("%lf %lf %lf %lf", &angle, &rate, &erpm, &dt) == 4) {
        d.imu.balance_pitch = d.imu.pitch = -angle * 180 / M_PI;
        d.imu.pitch_rate = -rate * 180 / M_PI;
        d.motor.erpm = erpm;
        d.motor.abs_erpm = fabsf(d.motor.erpm);
        pid_control(&d, dt);
        printf("%.9g\n", d.motor_control.requested_current);
    }
}
