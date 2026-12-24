// Checks that a wrongly connected drone refuses to start and says why.
#include "../flight/flight.h"
#include <stdio.h>
#include <string.h>
static fc_in_t base(void) { fc_in_t i; memset(&i, 0, sizeof i); i.dt = .001f; i.acc[2] = 9.81f; i.vbat = 4.0f; i.sensors_ok = true; i.range = .02f; i.range_ok = true; for (int k = 0; k < 4; k++) i.motor_present[k] = true; return i; }
static int fails;
static void t(const char *name, fc_in_t in, fc_phase_t ph, fc_reason_t why) {
    fc_t f; fc_init(&f); fc_out_t o; float m = 0;
    for (int k = 0; k < 4000; k++) { in.baro_new = k%20 == 0; in.buttons = k > 2500 && k < 2700 ? FC_BTN_TAKEOFF : 0; fc_step(&f, &in, &o); if (k < 2500 || ph == FC_NOT_READY || ph == FC_CALIBRATING) for (int j = 0; j < 4; j++) m += o.motor[j]; }
    int ok = f.phase == ph && f.reason == why && m == 0; fails += !ok; printf("%s  %-42s -> %s\n", ok ? "PASS" : "FAIL", name, fc_reason_text(f.reason));
}
int main(void) {
    fc_in_t a = base(); t("everything right, take-off pressed", a, FC_TAKEOFF, FC_OK);
    for (int k = 0; k < 4; k++) { a = base(); a.motor_present[k] = false; char n[40]; sprintf(n, "motor %d loose", k+1); t(n, a, FC_NOT_READY, FC_E_MOTOR1+k); }
    a = base(); a.motor_present[3] = false; a.tail_cable = true; t("3 motors + tail cable", a, FC_TAKEOFF, FC_OK);
    a = base(); a.tail_cable = true; t("4 motors AND tail cable", a, FC_NOT_READY, FC_E_TAIL_CABLE);
    a = base(); a.usb_power = true; t("still charging", a, FC_NOT_READY, FC_E_USB);
    a = base(); a.vbat = 3.4f; t("battery low", a, FC_NOT_READY, FC_E_BATTERY);
    a = base(); a.acc[0] = 6; a.acc[2] = 7.7f; t("standing on a steep slope", a, FC_NOT_READY, FC_E_NOT_LEVEL);
    a = base(); a.sensors_ok = false; t("sensor broken", a, FC_CALIBRATING, FC_E_SENSOR);
    a = base(); a.link_age = 9; t("no phone connected", a, FC_NOT_READY, FC_E_NO_REMOTE);
    return fails; }
