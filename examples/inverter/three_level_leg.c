/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三电平桥臂的正弦脉宽调制，二极管钳位（NPC）和 T 型共用这一份。
// Sinusoidal PWM for a three-level leg, shared by the diode-clamped (NPC) and T-type examples.
//
// 正半周：G2 常通、G4 常断，G1 和 G3 互补，输出在 +V1 和 0 之间切换；负半周对称。
// Positive half cycle: G2 stays on, G4 off, G1 and G3 switch as a pair and the output toggles between +V1 and 0; the negative half
// cycle is the mirror image.
#include <math.h>

#define FS     20000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // V

typedef struct { float th, m; } State;

static void ctl_init(State *s) { s->th = s->m = 0.0f; }

static void ctl_step(State *s,
                     float vhalf)                                           //< V1[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->m = VPK / vhalf * sinf(s->th);                                       //= m
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "V1 Vo iL"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    int pos = s.m >= 0.0f;
    double d = pos ? s.m : -s.m;
    int hi = pos ? 0 : 3, lo = pos ? 2 : 1, on = pos ? 1 : 2, off = pos ? 3 : 0;
    ohmseek_leg(pwm, hi, lo, d, 0.5 - 0.5 * d, 200e-9);       // 死区 200 ns / dead time
    pwm->gate[on].on = 0.0;   pwm->gate[on].off = 1.0;
    pwm->gate[off].on = 0.0;  pwm->gate[off].off = 0.0;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
