// FlyChip flight core. Plain C, no hardware access: the same file runs on the chip and in the simulator.
// Axes: x forward, y left, z up. Angles in radians, SI units.
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Motor order as printed on the board. Quad: 1 front-left, 2 front-right, 3 rear-left, 4 rear-right.
// Tri: 1 front-left, 2 front-right, 3 rear, plus tail servo.
// Propeller direction seen from above. Quad: 1 CW, 2 CCW, 3 CCW, 4 CW.

typedef enum { FC_CALIBRATING, FC_NOT_READY, FC_READY, FC_TAKEOFF, FC_FLYING, FC_LANDING, FC_STOPPED } fc_phase_t;
typedef enum { FC_OK, FC_E_SENSOR, FC_E_MOTOR1, FC_E_MOTOR2, FC_E_MOTOR3, FC_E_MOTOR4, FC_E_TAIL_CABLE, FC_E_USB, FC_E_BATTERY,
               FC_E_NOT_LEVEL, FC_E_MOVING, FC_E_NO_REMOTE, FC_E_CRASH, FC_E_STOP_PRESSED, FC_E_NO_LIFT } fc_reason_t;
enum { FC_BTN_TAKEOFF = 1, FC_BTN_LAND = 2, FC_BTN_STOP = 4 };

typedef struct {
    float dt;                 // seconds since last call (nominal 0.001)
    float gyro[3], acc[3];    // rad/s, m/s^2
    float baro_alt; bool baro_new, sensors_ok;
    float range; bool range_new, range_ok;   // laser height above floor, m
    float flow[2]; bool flow_new, flow_ok;   // floor motion seen below, rad/s: forward = vx/h - w_y, left = vy/h + w_x
    float vbat; bool motor_present[4], tail_cable, usb_power;
    float roll, pitch, yaw, climb;   // sticks -1..1: right, forward, turn right, up
    uint8_t buttons; float link_age; // seconds since last valid remote packet
} fc_in_t;
typedef struct { float motor[4]; float servo; } fc_out_t;   // motor duty 0..1, servo -1..1

typedef struct {
    fc_phase_t phase; fc_reason_t reason; bool tri;
    float q[4], gbias[3], w[3], wprev[3];
    float cal_t, cal_g[3], cal_a[3], cal_gmin[3], cal_gmax[3]; int cal_n;
    float baro0, baro_lp; float cal_b; int cal_bn;
    float z, vz, az_bias, az;  // height estimate
    float hover, thr_fly, thr, vint, z_sp, vz_sp, yaw_sp_rate, yaw_e;   // yaw_e: how far the nose has been pushed off its heading, rad
   
    float vx, vy, px, py, ix, iy, t_noflow, floor, t_step;   // sideways speed, distance from hold point, learned trim
    float sp_roll, sp_pitch, rint[3], u[3];
    float b[3];                // learned: angular acceleration per unit of command, per axis
    float ulag[3], dw[3];      // learning: motor-lag model, then the same band-pass on wiggle (2 phases), command and response
    float wig[3], bp[3][4][3], zx[3][2], zy[3][2], xx[3];
    float t_phase, t_air, t_low, t_ground, t_stuck, t_flip, vfilt; bool airborne, u_sat; uint8_t prev_btn; bool low_batt, link_lost;
} fc_t;

void fc_init(fc_t *f);
void fc_step(fc_t *f, const fc_in_t *in, fc_out_t *out);
float fc_tilt(const fc_t *f);
const char *fc_reason_text(fc_reason_t r);
const char *fc_status_text(const fc_t *f);   // the line shown on the phone
