/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 两单元级联 H 桥（五电平）的载波移相调制：每个单元单极性调制，两个单元错开四分之一周期，输出纹波是开关频率的四倍。
// Phase-shifted PWM for a two-cell cascaded H-bridge (five levels): each cell is unipolar, the cells are a quarter period apart and the
// output ripple is at four times the switching frequency.
#include <math.h>

#define FS     5000.0f      // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // V

typedef struct { float th, m; } State;

static void ctl_init(State *s) { s->th = s->m = 0.0f; }

static void ctl_step(State *s,
                     float vsum)                                            //< Vsum[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->m = VPK / vsum * sinf(s->th);                                        //= m
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vsum Vo iL"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4 G5 G6 G7 G8"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    for (int c = 0; c < 2; c++) {                  // 单元 / cell
        for (int k = 0; k < 2; k++) {              // 桥臂：第二个取反 / leg: the second gets the opposite reference
            double d = 0.5 + (k ? -0.5 : 0.5) * (double)s.m;
            double p = 0.5 - 0.5 * d + 0.25 * c;
            ohmseek_leg(pwm, 4 * c + 2 * k, 4 * c + 2 * k + 1, d, p >= 1.0 ? p - 1.0 : p, 200e-9);
        }
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
