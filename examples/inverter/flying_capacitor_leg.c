/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 飞跨电容三电平桥臂的载波移相调制：两对管子用同一个占空比、错开半个周期，飞跨电容电压自己稳在母线的一半。
// Phase-shifted PWM for a three-level flying-capacitor leg: both switch pairs use the same duty cycle half a period apart, and the
// flying-capacitor voltage settles at half the bus by itself.
#include <math.h>

#define FS     20000.0f     // 每只管子的开关频率 Hz；输出纹波是它的两倍 / per switch; the output ripple is at twice this
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // V

typedef struct { float th, duty; } State;

static void ctl_init(State *s) { s->th = 0.0f; s->duty = 0.5f; }

static void ctl_step(State *s,
                     float vhalf)                                           //< V1[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->duty = 0.5f + 0.5f * VPK / vhalf * sinf(s->th);                      //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "V1 Vo iL Vfly"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    double p1 = 0.5 - 0.5 * (double)s.duty, p2 = p1 + 0.5;
    ohmseek_leg(pwm, 0, 3, s.duty, p1, 200e-9);                          // 外侧一对 / outer pair
    ohmseek_leg(pwm, 1, 2, s.duty, p2 >= 1.0 ? p2 - 1.0 : p2, 200e-9);   // 内侧一对，错开半个周期 / inner pair, half a period later
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
