/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 有源钳位正激的双环控制：对电感来说它就是一个输入为 Vin/N 的 Buck，控制方法也一样。
// 不同的是占空比要设上限：Q1 承受 Vin/(1-D)，D 太大管子就会过压。
// Cascaded control of an active-clamp forward converter. Seen from the inductor it is a buck fed from Vin/N, and it is controlled in the same way.
// The difference is the duty limit: Q1 has to block Vin/(1-D), so too much duty would overvoltage it.

#define FS     250000.0f    // Hz
#define N      4.0f         // 匝比 / turns ratio
#define VREF   5.0f         // V
#define TSS    8.0e-4f      // 软起动 s / soft start
#define DMAX   0.65f        // 最大占空比 / maximum duty
#define DMIN   0.04f        // 最小占空比，比死区略宽 / minimum duty, slightly wider than the dead time
#define KPI    0.2f         // V/A，电流环穿越约 15 kHz / current loop crosses over at about 15 kHz
#define KII    3000.0f      // V/(A s)
#define KPV    15.0f        // A/V，电压环穿越约 3.5 kHz / voltage loop crosses over at about 3.5 kHz
#define KIV    70000.0f     // A/(V s)
#define IMAX   28.0f        // 限流 A / current limit

typedef struct { float t, vint, iref, iint, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->iref = s->iint = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vo)                                              //< Vo[V]
{
    s->t += 1.0f / FS;
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IMAX);
    s->iref = clampf(s->vint + KPV * e, 0.0f, IMAX);                        //= iref[A]

    float ei = s->iref - il;
    s->iint = clampf(s->iint + KII / FS * ei, -1.0f, 1.0f);
    s->duty = clampf(N * (vo + KPI * ei + s->iint) / vin, DMIN, DMAX);      //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo Vcc"; }   // 控制用前 3 个，Vcc 只为记录 / the control uses the first 3; Vcc is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    double d = s.duty, p = 0.5 - 0.5 * d;                                   // 脉冲居中 / centred pulse
    ohmseek_leg(pwm, 0, 1, d, p, 100e-9);                                   // 主管和钳位管 / main switch and clamp switch
    ohmseek_leg(pwm, 2, 3, d, p, 100e-9);                                   // 两只同步整流管 / the two synchronous rectifiers
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
