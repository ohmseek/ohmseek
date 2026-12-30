/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 双环控制：电压外环算出需要多大的电感电流，电流内环让电感电流跟上。给定一限幅，过载时电流就限住了。
// Cascaded control: the voltage loop decides how much inductor current is needed and the current loop follows it. Clamping that reference
// limits the current in an overload.
//
// 内环要比外环快几倍，外环才能把内环当成一个受控电流源。脉冲居中，周期开始时采到的正好是电感电流平均值。
// The inner loop must be several times faster, so that the outer loop sees a controlled current source. The pulse is centred, so the
// current sampled at the start of the period is its average.

#define FS     200000.0f    // Hz
#define VREF   12.0f        // V
#define TSS    1.0e-3f      // 软起动 s / soft start
#define KPI    2.0f         // V/A，电流环穿越约 15 kHz / current loop crosses over at about 15 kHz
#define KII    30000.0f     // V/(A s)
#define KPV    7.4f         // A/V，电压环穿越约 2.5 kHz / voltage loop crosses over at about 2.5 kHz
#define KIV    11000.0f     // A/(V s)
#define IMAX   15.0f        // 限流 A / current limit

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
    float u = s->vint + KPV * e;
    s->iref = clampf(u, 0.0f, IMAX);                                        //= iref[A]
    if (u == s->iref || (u > s->iref) != (e > 0.0f))                        // 限流时积分停住，恢复后不会冲高 / no integration while limited, so the recovery does not overshoot
        s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IMAX);

    float ei = s->iref - il;
    s->iint = clampf(s->iint + KII / FS * ei, -3.0f, 3.0f);
    s->duty = clampf((vo + KPI * ei + s->iint) / vin, 0.0f, 0.95f);         //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo Io"; }   // 控制只用前 3 个 / control uses the first 3
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, 50e-9);      // 脉冲居中，死区 50 ns / centred pulse, 50 ns dead time
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
