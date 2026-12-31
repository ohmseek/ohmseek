/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// Buck + LLC 两级。LLC 在谐振点相当于固定变比的直流变压器：Vb = 2 * N * Vo。所以整个电路可以当成一个 Buck 来控制，
// 输出电容折算到 Buck 一侧，和中间电容并在一起。
// Two-stage buck + LLC. At resonance the LLC is a dc transformer with a fixed ratio, Vb = 2 * N * Vo, so the whole circuit can be controlled
// like a single buck whose output capacitance is the bus capacitor plus the reflected output capacitor.

#define FS     200000.0f    // Hz
#define VREF   12.0f        // V
#define TSS    3.0e-3f      // 软起动 s / soft start
#define KPI    0.5f         // V/A，电流环穿越约 12 kHz / current loop crosses over at about 12 kHz
#define KII    5000.0f      // V/(A s)
#define KPV    10.0f        // A/V，电压环穿越约 1.5 kHz / voltage loop crosses over at about 1.5 kHz
#define KIV    15000.0f     // A/(V s)
#define IMAX   20.0f        // 限流 A / current limit

typedef struct { float t, vint, iref, iint, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->iref = s->iint = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vb,                                              //< Vb[V]
                     float vo)                                              //< Vo[V]
{
    s->t += 1.0f / FS;
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IMAX);
    s->iref = clampf(s->vint + KPV * e, 0.0f, IMAX);                        //= iref[A]

    float ei = s->iref - il;
    s->iint = clampf(s->iint + KII / FS * ei, -3.0f, 3.0f);
    s->duty = clampf((vb + KPI * ei + s->iint) / vin, 0.0f, 0.95f);         //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vb Vo"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, 50e-9);      // Buck，脉冲居中 / buck, centred pulse
    ohmseek_leg(pwm, 2, 3, 0.5, 0.0, 60e-9);                                // LLC，固定 50 % / LLC, fixed at 50 %
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
