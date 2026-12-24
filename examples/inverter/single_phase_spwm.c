/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 单相全桥正弦脉宽调制（单极性）：两个桥臂的调制波相位相反，输出纹波频率是开关频率的两倍。开环，不稳压。
// Sinusoidal PWM for a single-phase full bridge (unipolar): the two legs get opposite references, so the output ripple is at twice
// the switching frequency. Open loop, no voltage regulation.
#include <math.h>

#define FS     20000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // 输出峰值 V / output peak

typedef struct { float th, m, da, db; } State;

static void ctl_init(State *s) { s->th = s->m = 0.0f; s->da = s->db = 0.5f; }

static void ctl_step(State *s,
                     float vdc)                                             //< Vdc[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->m = VPK / vdc * sinf(s->th);                                         //= m
    s->da = 0.5f + 0.5f * s->m;
    s->db = 0.5f - 0.5f * s->m;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vdc Vo iL"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
