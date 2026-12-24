/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三相两电平逆变器的空间矢量调制：三相正弦里加上「最大值与最小值的平均」的相反数，直流电压利用率比纯正弦高 15 %。开环。
// Space-vector modulation for a three-phase two-level inverter: subtracting the mean of the largest and smallest phase reference
// gives 15 % more output than plain sine references. Open loop.
#include <math.h>

#define FS     10000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // 相电压峰值 V / phase voltage peak

typedef struct { float th, da, db, dc; } State;

static void ctl_init(State *s) { s->th = 0.0f; s->da = s->db = s->dc = 0.5f; }

static void ctl_step(State *s,
                     float vdc)                                             //< Vdc[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    float a = VPK / vdc * sinf(s->th);
    float b = VPK / vdc * sinf(s->th - 2.0943951f);
    float c = -a - b;
    float hi = fmaxf(a, fmaxf(b, c)), lo = fminf(a, fminf(b, c));
    float z = 0.5f - 0.5f * (hi + lo);
    s->da = a + z;                                                          //= da
    s->db = b + z;                                                          //= db
    s->dc = c + z;                                                          //= dc
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vdc ia ib ic"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL CH CL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
    ohmseek_leg(pwm, 4, 5, s.dc, 0.5 - 0.5 * (double)s.dc, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.da, "da", ""),
    OHMSEEK_FLOAT(s.db, "db", ""),
    OHMSEEK_FLOAT(s.dc, "dc", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
