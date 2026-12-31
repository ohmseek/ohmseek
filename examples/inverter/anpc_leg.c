/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 有源中点钳位桥臂的调制。
// 正半周：Q1、Q6 常通，Q2、Q3 所在的半桥接在 +V1 和 0 之间，Q2 占空比等于 m。
// 负半周：Q5、Q4 常通，这个半桥改接在 0 和 -V2 之间，Q2 占空比等于 1 + m。
// Modulation of an active neutral-point-clamped leg.
// Positive half cycle: Q1 and Q6 stay on, the half bridge of Q2 and Q3 sits between +V1 and 0, and the duty of Q2 is m.
// Negative half cycle: Q5 and Q4 stay on, the half bridge sits between 0 and -V2, and the duty of Q2 is 1 + m.
#include <math.h>

#define FS     40000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // V
#define TD     100.0e-9     // 快管死区 s / dead time of the fast switches
#define TDS    1.0e-6       // 慢管死区 s / dead time of the slow switches

typedef struct { float th, m, d; int pos, was; } State;

static void ctl_init(State *s) { s->th = s->m = s->d = 0.0f; s->pos = s->was = 1; }

static void ctl_step(State *s,
                     float vhalf)                                           //< V1[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->m = VPK / vhalf * sinf(s->th);                                       //= m
    s->was = s->pos;
    s->pos = s->m >= 0.0f;
    s->d = s->pos ? s->m : 1.0f + s->m;                                     //= d
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "V1 Vo iL"; }   // 控制只用第 1 个，其余为了记录波形 / the control uses the first; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4 G5 G6"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    static const int up[2] = { 0, 5 }, down[2] = { 3, 4 };                  // 正半周导通 Q1、Q6，负半周导通 Q4、Q5 / Q1 and Q6 on in the positive half cycle, Q4 and Q5 in the negative one
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 1, 2, s.d, 0.5 - 0.5 * (double)s.d, TD);
    for (int k = 0; k < 2; k++) {
        pwm->gate[up[k]].on = pwm->gate[down[k]].on = s.pos != s.was ? TDS * (double)FS : 0.0;   // 换向时先关后开 / off before on when the half cycle changes
        pwm->gate[up[k]].off = s.pos ? 1.0 : pwm->gate[up[k]].on;
        pwm->gate[down[k]].off = s.pos ? pwm->gate[down[k]].on : 1.0;
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.m, "m", ""),
    OHMSEEK_FLOAT(s.d, "d", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
