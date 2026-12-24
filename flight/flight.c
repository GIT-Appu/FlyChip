#include "flight.h"
#include <math.h>
#include <string.h>

#define G 9.80665f
#define DEG 0.01745329f
// Feel. Gentle on purpose: this is what a beginner gets out of the box.
#define MAX_TILT (22*DEG)
#define MAX_YAW  (120*DEG)
#define MAX_CLIMB 1.0f
#define MAX_SPEED 1.5f        // m/s when the floor sensor is guiding
#define LAND_SPEED 0.35f
#define TAKEOFF_ALT 1.0f
#define SOFT_CEILING 25.0f
// Safety
#define LINK_HOLD 0.5f        // no remote for this long: level out and hold height
#define LINK_LAND 2.0f        // ... and for this long: land
#define V_START 3.60f         // refuse to start below this (motors off)
#define V_LAND  3.30f         // land when the filtered in-flight voltage stays below this ...
#define V_PER_M 0.012f        // ... plus this for every metre of height, to keep enough for the way down
#define CRASH_TILT (75*DEG)
// Lift-off and hold-position tuning (chosen by the sweep in sim/)
#ifndef LIFT_K
#define LIFT_K 0.78f   // hover power guessed from the power at lift-off ...
#define VI_LIFT 8.0f   // ... and how fast that guess is corrected in the first 1.5 s
#endif
#ifndef KIT
#define KIT 0.3f      // how fast a steady sideways push is learned
#endif
#ifndef KYAW
#define KYAW 2.5f     // heading hold
#define TAIL0 0.33f   // 3 motors: tail lean before lift-off, a middle guess ...
#define KI_TAIL 4.0f  // ... and how much faster than normal it is corrected in the first 1.5 s
#endif
#ifndef B0
#define B0 600.0f
#define KI_LIFT 7.0f
#define KP_LIFT 1.2f
#define RAMP 1.0f
#define KV 1.1f
#define KPR 21.0f
#define ATT 6.0f
#endif

static float cl(float x, float a, float b) { return x < a ? a : x > b ? b : x; }
static float lp(float dt, float tau) { return dt / (dt + tau); }

void fc_init(fc_t *f) {
    memset(f, 0, sizeof *f);
    f->q[0] = 1; f->phase = FC_CALIBRATING; f->hover = 0.45f; f->vfilt = 4.0f;
    f->b[0] = f->b[1] = B0; f->b[2] = 150;   // start high = start gentle, then learn
}
static void third_row(const float q[4], float r[3]) {  // world "up" seen from the drone
    r[0] = 2*(q[1]*q[3]-q[0]*q[2]); r[1] = 2*(q[0]*q[1]+q[2]*q[3]); r[2] = q[0]*q[0]-q[1]*q[1]-q[2]*q[2]+q[3]*q[3];
}
float fc_tilt(const fc_t *f) { float r[3]; third_row(f->q, r); return acosf(cl(r[2], -1, 1)); }

static void level_from_acc(fc_t *f, const float a[3]) {
    float roll = atan2f(a[1], a[2]), pitch = atan2f(-a[0], sqrtf(a[1]*a[1]+a[2]*a[2]));
    float cr = cosf(roll/2), sr = sinf(roll/2), cp = cosf(pitch/2), sp = sinf(pitch/2);
    f->q[0] = cr*cp; f->q[1] = sr*cp; f->q[2] = cr*sp; f->q[3] = -sr*sp;
}
static void attitude(fc_t *f, const fc_in_t *in) {
    float up[3], w[3], dt = in->dt; const float *a = in->acc;
    for (int i = 0; i < 3; i++) w[i] = in->gyro[i] - f->gbias[i];
    third_row(f->q, up);
    float n = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    if (n > 0.6f*G && n < 1.4f*G) {   // trust "down" only when not being thrown about
        float e[3] = { a[1]/n*up[2]-a[2]/n*up[1], a[2]/n*up[0]-a[0]/n*up[2], a[0]/n*up[1]-a[1]/n*up[0] };
        float kp = f->airborne ? 0.06f : 2.0f, ki = f->airborne ? 0.0015f : 0.0f;
        for (int i = 0; i < 3; i++) { w[i] += kp*e[i]; f->gbias[i] = cl(f->gbias[i] - ki*e[i]*dt, -0.35f, 0.35f); }
    }
    float *q = f->q, h = dt/2, q0=q[0], q1=q[1], q2=q[2], q3=q[3];
    q[0] += h*(-q1*w[0]-q2*w[1]-q3*w[2]); q[1] += h*(q0*w[0]+q2*w[2]-q3*w[1]);
    q[2] += h*(q0*w[1]-q1*w[2]+q3*w[0]);  q[3] += h*(q0*w[2]+q1*w[1]-q2*w[0]);
    float m = 1/sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    for (int i = 0; i < 4; i++) q[i] *= m;
    float k = lp(dt, 1/(2*3.14159f*90));     // 90 Hz smoothing for control
    for (int i = 0; i < 3; i++) f->w[i] += k*((in->gyro[i]-f->gbias[i]) - f->w[i]);
}
static void height(fc_t *f, const fc_in_t *in) {
    float up[3]; third_row(f->q, up);
    float az = up[0]*in->acc[0]+up[1]*in->acc[1]+up[2]*in->acc[2] - G - f->az_bias, dt = in->dt;
    f->az += lp(dt, 0.02f)*(az - f->az);
    f->z += f->vz*dt + 0.5f*az*dt*dt; f->vz += az*dt;
    if (in->baro_new) f->baro_lp += 0.10f*(in->baro_alt - f->baro_lp);
    if (f->phase == FC_TAKEOFF && !f->airborne) {   // propeller wash fools the barometer on the ground: use motion only
        f->vz -= f->vz*dt/0.35f; f->z -= f->z*dt/0.35f; return;
    }
    bool laser = false;
    if (in->range_ok && in->range > 0.02f && in->range < 3.5f && up[2] > 0.7f) {
        laser = true;
        if (in->range_new) {
            float e = in->range*up[2] + f->floor - f->z;
            if (fabsf(e) > 0.18f) {              // flew over a table edge: the floor moved, not the drone
                f->t_step += 0.033f; if (f->t_step > 0.09f) { f->floor -= e; f->t_step = 0; } e = 0;
            } else f->t_step = 0;
            f->z += 0.22f*e; f->vz += 0.80f*e; f->az_bias = cl(f->az_bias - 0.05f*e, -0.8f, 0.8f);
        }
        if (in->baro_new) f->baro0 += 0.02f*((in->baro_alt - f->z) - f->baro0);   // keep the backup lined up
    }
    if (in->baro_new && !laser) {                // barometer at 50 Hz corrects slow drift
        float e = cl((in->baro_alt - f->baro0) - f->z, -1, 1), T = 0.02f;
        f->z += 1.8f*e*T; f->vz += 1.1f*e*T; f->az_bias = cl(f->az_bias - 0.12f*e*T, -0.8f, 0.8f);
    }
}
// Sideways speed: tilt predicts it, the floor sensor corrects it.
static void sideways(fc_t *f, const fc_in_t *in) {
    float up[3], dt = in->dt; third_row(f->q, up); float c = cl(up[2], 0.5f, 1), wz = f->w[2];
    float ax = -G*up[0]/c + wz*f->vy, ay = -G*up[1]/c - wz*f->vx;
    // the learned trim is tilt that only cancels a steady push (tail servo, wind), so it is not acceleration
    f->vx += (ax - f->ix - 0.25f*f->vx)*dt; f->vy += (ay - f->iy - 0.25f*f->vy)*dt;
    float h = (f->z - f->floor)/c; bool ok = in->flow_ok && h > 0.06f && h < 6 && c > 0.8f;
    f->t_noflow = ok ? 0 : f->t_noflow + dt;
    if (ok && in->flow_new) {
        float mx = h*(in->flow[0]+f->w[1]), my = h*(in->flow[1]-f->w[0]);
        f->vx += 0.10f*cl(mx-f->vx, -1.5f, 1.5f); f->vy += 0.10f*cl(my-f->vy, -1.5f, 1.5f);
    }
}
// Learn how strongly this particular drone turns when told to. Just after lift-off the drone makes a tiny known
// wiggle; only the part of command and response that follows that wiggle is compared, so wind cannot fool it.
// This is what replaces manual PID tuning.
#define WIG_START 0.30f
#define WIG_END   1.50f
static float bandpass(float s[3], float x, float kf, float kh) { s[0] += kf*(x-s[0]); s[1] += kf*(s[0]-s[1]); s[2] += kh*(s[1]-s[2]); return s[1]-s[2]; }
static void learn(fc_t *f, float dt) {
    static const float HZ[3] = {4.0f, 3.0f, 2.0f};
    float kl = lp(dt, 0.045f), kf = lp(dt, 1/(2*3.14159f*12)), kh = lp(dt, 0.25f);
    bool on = f->airborne && f->t_air > WIG_START && f->t_air < WIG_END;
    for (int i = 0; i < 3; i++) {
        float ph = 2*3.14159f*HZ[i]*(f->t_air-WIG_START), dw = (f->w[i]-f->wprev[i])/dt; f->wprev[i] = f->w[i];
        f->wig[i] = on ? 0.5f*sinf(ph) : 0;
        f->ulag[i] += kl*(f->u[i]-f->ulag[i]); f->dw[i] += lp(dt, 0.004f)*(dw - f->dw[i]);
        float z1 = bandpass(f->bp[i][0], f->wig[i], kf, kh), z2 = bandpass(f->bp[i][1], on ? 0.5f*cosf(ph) : 0, kf, kh);
        float x = bandpass(f->bp[i][2], f->ulag[i], kf, kh), y = bandpass(f->bp[i][3], dw, kf, kh);
        if (!on || f->u_sat) { if (!f->airborne) { memset(f->zx[i], 0, 8); memset(f->zy[i], 0, 8); f->xx[i] = 0; } continue; }
        f->zx[i][0] += z1*x*dt; f->zx[i][1] += z2*x*dt; f->zy[i][0] += z1*y*dt; f->zy[i][1] += z2*y*dt; f->xx[i] += x*x*dt;
        if (f->t_air < WIG_START + 1.5f/HZ[i]) continue;
        float den = f->zx[i][0]*f->zx[i][0]+f->zx[i][1]*f->zx[i][1], num = f->zx[i][0]*f->zy[i][0]+f->zx[i][1]*f->zy[i][1];
        float lo = i == 2 ? 15 : 200, hi = i == 2 ? 900 : 5000;
        if (i < 2) { float o = f->b[1-i]; lo = fmaxf(lo, o*0.45f); hi = fminf(hi, o*2.2f); }   // roll and pitch are never wildly different
        if (den > 1e-13f) { float g = 1 + cl(cl(num/den, lo, hi)/f->b[i]-1, -0.5f, 1.0f)*dt*8; f->b[i] *= g; f->rint[i] *= g; }   // keep the balance trim unchanged
    }
}
static float duty(float t, float vbat) {   // wanted thrust fraction -> motor duty, corrected for battery voltage
    t = cl(t, 0, 1);
    float d = (-0.4f + sqrtf(0.16f + 2.4f*t))/1.2f;         // inverse of t = 0.6 d^2 + 0.4 d
    return cl(d*3.9f/cl(vbat, 3.0f, 4.3f), 0, 1);
}
static void go(fc_t *f, fc_phase_t p, fc_reason_t r) { f->phase = p; f->reason = r; f->t_phase = 0; }

static fc_reason_t preflight(fc_t *f, const fc_in_t *in) {
    if (!in->sensors_ok) return FC_E_SENSOR;
    if (in->usb_power) return FC_E_USB;
    for (int i = 0; i < 3; i++) if (!in->motor_present[i]) return (fc_reason_t)(FC_E_MOTOR1+i);
    if (!in->motor_present[3] && !in->tail_cable) return FC_E_MOTOR4;   // a loose 4th plug must never look like a tricopter
    if (in->motor_present[3] && in->tail_cable) return FC_E_TAIL_CABLE;
    if (f->vfilt < V_START) return FC_E_BATTERY;
    if (fc_tilt(f) > 15*DEG) return FC_E_NOT_LEVEL;
    if (in->link_age > LINK_HOLD) return FC_E_NO_REMOTE;
    return FC_OK;
}
void fc_step(fc_t *f, const fc_in_t *in, fc_out_t *out) {
    float dt = in->dt; memset(out, 0, sizeof *out);
    f->t_phase += dt; f->vfilt += lp(dt, 0.8f)*(in->vbat - f->vfilt);
    uint8_t press = in->link_age < LINK_HOLD ? (in->buttons & ~f->prev_btn) : 0;
    if (in->link_age < LINK_HOLD) f->prev_btn = in->buttons;

    if (f->phase == FC_CALIBRATING) {            // needs ~1.5 s lying still; restarts itself if moved
        if (!in->sensors_ok) { f->reason = FC_E_SENSOR; f->cal_n = 0; return; }
        if (f->cal_n == 0) { memset(f->cal_g, 0, 12); memset(f->cal_a, 0, 12); f->cal_b = 0; f->cal_bn = 0;
            for (int i = 0; i < 3; i++) { f->cal_gmin[i] = 99; f->cal_gmax[i] = -99; } }
        bool still = true;
        for (int i = 0; i < 3; i++) { f->cal_g[i] += in->gyro[i]; f->cal_a[i] += in->acc[i];
            f->cal_gmin[i] = fminf(f->cal_gmin[i], in->gyro[i]); f->cal_gmax[i] = fmaxf(f->cal_gmax[i], in->gyro[i]);
            if (f->cal_gmax[i]-f->cal_gmin[i] > 0.12f) still = false; }
        if (in->baro_new) { f->cal_b += in->baro_alt; f->cal_bn++; }
        f->cal_n++;
        if (!still) { f->cal_n = 0; f->reason = FC_E_MOVING; return; }
        if (f->cal_n >= 1500 && f->cal_bn >= 20) {
            float n = (float)f->cal_n, a[3];
            for (int i = 0; i < 3; i++) { f->gbias[i] = f->cal_g[i]/n; a[i] = f->cal_a[i]/n; }
            level_from_acc(f, a); f->baro0 = f->baro_lp = f->cal_b/f->cal_bn;
            f->az_bias = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]) - G; go(f, FC_NOT_READY, FC_OK);
        }
        return;
    }
    bool active = f->phase == FC_TAKEOFF || f->phase == FC_FLYING || f->phase == FC_LANDING;
    attitude(f, in); height(f, in); sideways(f, in);

    if (!active) {
        f->airborne = false; f->tri = in->tail_cable;
        if (in->baro_new) f->baro0 += 0.02f*(in->baro_alt - f->baro0);     // weather drifts while waiting
        f->z = f->vz = 0; f->floor = in->range_ok ? -cl(in->range, 0, 0.06f) : -0.02f; f->t_step = 0;
        f->vx = f->vy = f->px = f->py = f->ix = f->iy = 0; f->t_noflow = 9; f->thr = 0; memset(f->u, 0, sizeof f->u); memset(f->rint, 0, sizeof f->rint);
        if (f->phase == FC_STOPPED) {   // stay off until the pilot has seen why and the drone is level again
            if (f->t_phase > 2 && fc_tilt(f) < 15*DEG && !(in->buttons & FC_BTN_STOP)) go(f, FC_NOT_READY, f->reason);
            return;
        }
        fc_reason_t r = preflight(f, in);
        if (r != FC_OK) { f->phase = FC_NOT_READY; f->reason = r; return; }
        if (f->phase != FC_READY) go(f, FC_READY, FC_OK);
        if (press & FC_BTN_TAKEOFF) { f->z_sp = 0; f->vint = 0; f->t_air = f->t_low = f->t_ground = f->t_flip = 0; f->low_batt = false;
            f->sp_roll = f->sp_pitch = 0; f->yaw_sp_rate = f->yaw_e = 0;
            if (f->tri) f->rint[2] = -TAIL0*f->b[2];   // three propellers never cancel: start with the tail already leaning against the twist
            go(f, FC_TAKEOFF, FC_OK); }
        return;
    }
    // ---- in the air (or trying to be)
    if ((in->buttons & FC_BTN_STOP) && in->link_age < LINK_HOLD) { go(f, FC_STOPPED, FC_E_STOP_PRESSED); return; }
    f->t_flip = fc_tilt(f) > CRASH_TILT ? f->t_flip+dt : 0;
    if (f->t_flip > 0.15f || !in->sensors_ok) { go(f, FC_STOPPED, in->sensors_ok ? FC_E_CRASH : FC_E_SENSOR); return; }
    f->link_lost = in->link_age > LINK_HOLD;
    if (f->airborne) f->t_low = f->vfilt < V_LAND + V_PER_M*cl(f->z, 0, 30) || f->thr > 0.88f ? f->t_low+dt : 0;
    if (f->t_low > 1.0f) f->low_batt = true;
    if (f->phase != FC_LANDING) {
        if (press & FC_BTN_LAND) go(f, FC_LANDING, FC_OK);
        else if (f->low_batt) go(f, FC_LANDING, FC_E_BATTERY);
        else if (in->link_age > LINK_LAND) go(f, FC_LANDING, FC_E_NO_REMOTE);
    }
    float sr = f->link_lost ? 0 : in->roll, sp = f->link_lost ? 0 : in->pitch, sy = f->link_lost ? 0 : in->yaw, sc = f->link_lost ? 0 : in->climb;
    if (!f->airborne) sr = sp = sy = 0;

    // height
    float up[3]; third_row(f->q, up); float cosT = cl(up[2], 0.6f, 1);
    if (!f->airborne) {
        f->thr += RAMP*dt;   // spool up until it really leaves the ground, without lingering
        if (f->phase == FC_LANDING) { go(f, FC_STOPPED, f->reason); return; }
        if (f->thr > 1.0f) { f->thr = 1.0f; f->t_low += dt; if (f->t_low > 0.6f) { go(f, FC_STOPPED, FC_E_NO_LIFT); return; } }
        if (f->thr > 0.12f && f->vz > 0.15f) { f->airborne = true; f->baro0 = f->baro_lp; f->z = 0.03f; f->t_air = 0; f->t_low = 0; f->hover = f->thr_fly = cl(f->thr*LIFT_K, 0.12f, 0.85f); f->z_sp = f->z; }
    } else {
        f->t_air += dt;
        float vmax = MAX_CLIMB, want;
        if (f->phase == FC_TAKEOFF) { want = 0.6f; f->z_sp += want*dt; if (f->z > TAKEOFF_ALT-0.15f) { f->z_sp = TAKEOFF_ALT; go(f, FC_FLYING, FC_OK); } }
        else if (f->phase == FC_LANDING) { want = f->z > 1.5f ? -0.7f : -LAND_SPEED; f->z_sp += want*dt; }
        else { want = fabsf(sc) > 0.08f ? sc*vmax : 0; if (f->z > SOFT_CEILING && want > 0) want = 0; f->z_sp += want*dt; }
        f->z_sp = cl(f->z_sp, f->z-0.5f, f->z+0.5f);
        f->vz_sp += lp(dt, 0.12f)*(want - f->vz_sp);
        float v = cl(f->vz_sp + 1.3f*(f->z_sp - f->z), -1.2f, 1.4f), ev = v - f->vz;
        if (f->thr > 0.10f && f->thr < 0.90f) f->vint = cl(f->vint + (f->t_air < 1.5f ? VI_LIFT : 1.6f)*ev*dt, -4.0f, 5.0f);
        float acmd = cl(3.6f*ev + f->vint - 0.25f*f->az, -4.5f, 5.5f);
        f->thr = cl(f->hover*(1 + acmd/G)/cosT, 0.08f, 0.92f);
        if (f->z_sp > f->z-0.22f) f->thr_fly += lp(dt, 0.8f)*(f->thr - f->thr_fly);   // thrust while really flying
        // touched down? The target keeps sinking but the drone does not, so thrust drops away
        bool sink = f->phase == FC_LANDING && f->z_sp < f->z-0.10f;
        bool down = sink && fabsf(f->vz) < 0.12f && (f->thr < 0.75f*f->thr_fly || (in->range_ok && in->range < 0.07f));
        f->t_stuck = sink && v < -0.6f && fabsf(f->vz) < 0.25f ? f->t_stuck+dt : 0;   // told to sink fast, not moving: it is on something
        f->t_ground = down ? f->t_ground+dt : 0;
        if (f->t_ground > 0.35f || f->t_stuck > 1.0f) { go(f, FC_STOPPED, f->reason); return; }
    }
    // tilt: smooth the stick, then point thrust. Error is taken on the "up" vector so roll and pitch never fight
    float ks = lp(dt, 0.10f), tp, tr;
    bool touching = f->phase == FC_LANDING && f->z - f->floor < 0.05f;
    if (touching) { tp = f->ix/G; tr = -f->iy/G; f->px = f->py = 0; }     // feet about to touch: do not push sideways
    else if (f->airborne && f->t_noflow < 0.3f) {     // floor in view: sticks set speed, centred sticks hold the spot
        bool hx = fabsf(sp) < 0.08f, hy = fabsf(sr) < 0.08f; float wz = f->w[2], px = f->px;
        f->px = hx ? cl(f->px + (f->vx + wz*f->py)*dt, -0.6f, 0.6f) : 0; f->py = hy ? cl(f->py + (f->vy - wz*px)*dt, -0.6f, 0.6f) : 0;
        float ex2 = (hx ? -1.0f*f->px : sp*MAX_SPEED) - f->vx, ey2 = (hy ? -1.0f*f->py : -sr*MAX_SPEED) - f->vy;
        f->ix = cl(f->ix + KIT*KV*ex2*dt, -2.0f, 2.0f); f->iy = cl(f->iy + KIT*KV*ey2*dt, -2.0f, 2.0f);
        tp = cl((KV*ex2 + f->ix)/G, -MAX_TILT, MAX_TILT); tr = cl(-(KV*ey2 + f->iy)/G, -MAX_TILT, MAX_TILT); ks = lp(dt, 0.04f);
    } else { f->px = f->py = 0; tp = cl(sp*MAX_TILT + f->ix/G, -MAX_TILT, MAX_TILT); tr = cl(sr*MAX_TILT - f->iy/G, -MAX_TILT, MAX_TILT); }
    f->sp_roll += ks*(tr-f->sp_roll); f->sp_pitch += ks*(tp-f->sp_pitch); f->yaw_sp_rate += ks*(-sy*MAX_YAW-f->yaw_sp_rate);
    float tx = -sinf(f->sp_pitch), ty = sinf(f->sp_roll)*cosf(f->sp_pitch);   // wanted "up" in body axes
    float tz = sqrtf(cl(1-tx*tx-ty*ty, 0, 1));
    float ex = up[2]*ty - up[1]*tz, ey = up[0]*tz - up[2]*tx;
    f->yaw_e = cl(f->yaw_e + (f->yaw_sp_rate - f->w[2])*dt, -3, 3);    // hold the heading, so a nudge or the lift-off twist is turned back
    float wsp[3] = { cl(ATT*ex, -4, 4), cl(ATT*ey, -4, 4), f->yaw_sp_rate + cl(KYAW*f->yaw_e, -1.5f, 1.5f) };
    for (int i = 0; i < 3; i++) wsp[i] += f->wig[i];   // self-tuning wiggle, about 1 degree, first second only
    static const float KP[3] = {KPR, KPR, KPR*0.45f}, KI[3] = {KPR*1.5f, KPR*1.5f, KPR*0.5f}, KD[3] = {KPR*0.028f, KPR*0.028f, 0.0f};
    float lim[3] = {0.22f, 0.22f, 0.16f};
    if (f->tri) lim[2] = 1.0f;
    bool lift = !f->airborne || (f->phase == FC_TAKEOFF && f->t_air < 0.25f);
    if (lift) lim[0] = lim[1] = 0.30f;
    for (int i = 0; i < 3; i++) {
        float e = wsp[i]-f->w[i];
        float il = lim[i]*f->b[i]*0.8f, ki = KI[i]*(i == 2 && f->tri && f->airborne && f->t_air < 1.5f ? KI_TAIL : !lift ? 1 : i < 2 ? KI_LIFT : 0.0f), kpp = KP[i]*(lift && i < 2 ? KP_LIFT : 1);
        if (i == 0) f->u_sat = false;
        if (f->airborne || f->thr > 0.12f) f->rint[i] = cl(f->rint[i] + ki*e*dt, -il, il);   // on the ground: balance out an off-centre battery before lift-off
        f->u[i] = cl((kpp*e + f->rint[i] - KD[i]*f->dw[i])/f->b[i], -lim[i], lim[i]);
        if (i < 2 && fabsf(f->u[i]) > 0.98f*lim[i]) f->u_sat = true;
    }
    learn(f, dt);

    // mixer
    float r = f->u[0], p = f->u[1], y = f->u[2], m[4]; int n = f->tri ? 3 : 4;
    if (f->tri) { m[0] = r-0.5f*p; m[1] = -r-0.5f*p; m[2] = p; m[3] = 0; out->servo = cl(y, -1, 1); }
    else { m[0] = r-p+y; m[1] = -r-p-y; m[2] = r+p-y; m[3] = -r+p+y; }
    float hi = -9, lo = 9; for (int i = 0; i < n; i++) { hi = fmaxf(hi, m[i]); lo = fminf(lo, m[i]); }
    float s = fminf(1, in->vbat/3.9f), top = 0.6f*s*s + 0.4f*s;     // most thrust a sagging battery can still give
    float t = cl(f->thr, 0.03f-lo, fmaxf(0.03f-lo, top-hi));        // staying upright beats climbing
    for (int i = 0; i < n; i++) out->motor[i] = duty(t+m[i], in->vbat);
}
const char *fc_reason_text(fc_reason_t r) {
    static const char *t[] = { "Ready", "Sensor fault: unplug the battery and try again", "Motor 1 (front left) is not plugged in", "Motor 2 (front right) is not plugged in",
        "Motor 3 (rear left, or the tail motor) is not plugged in", "Motor 4 (rear right), or the tail cable, is not plugged in", "Remove motor 4 or the tail cable: a 3-motor drone uses only one of them",
        "Unplug USB before flying", "Battery is low: charge it", "Put the drone on a level surface", "Hold still: calibrating", "Remote not connected",
        "Stopped after a bump", "Emergency stop pressed", "Could not lift off: check propellers and weight" };
    return t[r];
}
const char *fc_status_text(const fc_t *f) {
    switch (f->phase) {
    case FC_CALIBRATING: return f->reason == FC_OK ? "Getting ready: keep it still" : fc_reason_text(f->reason);
    case FC_TAKEOFF: return "Taking off";
    case FC_FLYING: return f->t_noflow > 0.3f ? "Flying: floor not visible, it may drift" : "Flying";
    case FC_LANDING: return f->reason ? fc_reason_text(f->reason) : "Landing";
    case FC_STOPPED: return f->reason ? fc_reason_text(f->reason) : "Landed";
    default: return fc_reason_text(f->reason);
    }
}
