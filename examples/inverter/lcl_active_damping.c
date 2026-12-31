/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// LCL 并网电流控制：外面是电网侧电流的比例谐振环，里面用电容电流反馈做有源阻尼。
// 谐振频率要低于采样频率的六分之一，否则一拍半的延时会让这种阻尼变成反作用。这里 4.8 kHz 对 40 kHz / 6 = 6.7 kHz。
// Grid-current control with an LCL filter: a proportional-resonant loop on the grid-side current, with capacitor-current feedback as active damping inside it.
// The resonance has to stay below one sixth of the sampling frequency; above that the 1.5-step delay turns this damping into its opposite.
// Here it is 4.8 kHz against 40 kHz / 6 = 6.7 kHz.

#define FS     40000.0f     // Hz
#define W0     314.15927f   // rad/s
#define P_REF  4000.0f      // 送进电网的功率 W / power into the grid
#define VMS    52900.0f     // 230^2
#define KP     7.0f         // V/A，穿越约 0.9 kHz / about 0.9 kHz crossover
#define KR     2500.0f      // V/(A s)
#define KAD    14.0f        // 有源阻尼 V/A / active damping
#define T_OFF  60.0e-3f     // 从这一刻起把阻尼关掉 s / damping is off from here
#define T_ON   61.5e-3f     // 到这一刻恢复 s / and back on from here

typedef struct { float t, iref, x1, x2, kad, m; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->iref = s->x1 = s->x2 = s->kad = s->m = 0.0f; }

static void ctl_step(State *s,
                     float vhalf,                                           //< V1[V]
                     float vg,                                              //< Vg[V]
                     float ig,                                              //< ig[A]
                     float ic)                                              //< iC[A]
{
    s->t += 1.0f / FS;
    s->kad = s->t >= T_OFF && s->t < T_ON ? 0.0f : KAD;                     //= kad[V/A]
    s->iref = P_REF / VMS * vg;                                             //= iref[A]
    float e = s->iref - ig;
    // 谐振器 KR*s/(s^2+w0^2)，先算 x1 再算 x2 才稳定 / resonator; updating x1 before x2 keeps it stable
    s->x1 += (KR * e - W0 * s->x2) / FS;
    s->x2 += W0 * s->x1 / FS;
    s->m = clampf((vg + KP * e + s->x1 - s->kad * ic) / vhalf, -0.98f, 0.98f);   //= m
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "V1 Vg ig iC"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3]);
    pwm->freq = FS;
    int pos = s.m >= 0.0f;
    double d = pos ? s.m : -s.m;
    int hi = pos ? 0 : 3, lo = pos ? 2 : 1, on = pos ? 1 : 2, off = pos ? 3 : 0;
    ohmseek_leg(pwm, hi, lo, d, 0.5 - 0.5 * d, 200e-9);       // 死区 200 ns / dead time
    pwm->gate[on].on = 0.0;   pwm->gate[on].off = 1.0;
    pwm->gate[off].on = 0.0;  pwm->gate[off].off = 0.0;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.kad, "kad", "V/A"),
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
