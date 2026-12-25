/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 模块化多电平（MMC）桥臂的调制和单元均压。上、下臂插入的电压相反地变化：上臂 Vdc/2 - v，下臂 Vdc/2 + v，两臂之和不变。
// Modulation and cell balancing of an MMC leg. The arms insert opposite voltages: Vdc/2 - v in the upper arm and Vdc/2 + v in the
// lower one, so their sum stays constant.
//
// 均压：臂电流给电容充电时，让电压低的单元多导通一点；放电时相反。
// Balancing: while the arm current charges the cells, the cell with the lower voltage is inserted a little longer; the opposite while
// it discharges them.
#include <math.h>

#define FS     5000.0f      // 每只管子的开关频率 Hz；四个载波各错开 1/4 周期 / per switch; the four carriers are a quarter period apart
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // V
#define VDC    800.0f       // V
#define KB     0.002f       // 均压增益 1/V / balancing gain

typedef struct { float th, d[4]; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->th = 0.0f; s->d[0] = s->d[1] = s->d[2] = s->d[3] = 0.5f; }

static void balance(float d, float v1, float v2, float i, float *d1, float *d2)
{
    float k = (i >= 0.0f ? KB : -KB) * 0.5f * (v2 - v1);
    *d1 = clampf(d + k, 0.02f, 0.98f);
    *d2 = clampf(d - k, 0.02f, 0.98f);
}

static void ctl_step(State *s,
                     float vc1, float vc2, float vc3, float vc4,            // 单元电容电压 / cell voltages
                     float iu, float il)                                    // 上、下臂电流 / arm currents
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    float m = VPK * sinf(s->th) / VDC;
    balance(0.5f - m, vc1, vc2, iu, &s->d[0], &s->d[1]);
    balance(0.5f + m, vc3, vc4, il, &s->d[2], &s->d[3]);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vc1 Vc2 Vc3 Vc4 Iup Ilow Vout Io"; }   // 控制只用前 6 个，其余为了记录波形 / control uses the first 6; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4 G5 G6 G7 G8"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    static const double c[4] = { 0.25, 0.75, 0.5, 0.0 };   // 各单元脉冲的中心，占周期的比例 / pulse centre of each cell, as a fraction of the period
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4], (float)in[5]);
    pwm->freq = FS;
    for (int k = 0; k < 4; k++) {
        double p = c[k] - 0.5 * (double)s.d[k];
        ohmseek_leg(pwm, 2 * k, 2 * k + 1, s.d[k], p < 0.0 ? p + 1.0 : p, 200e-9);
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.d[0], "d1", ""),
    OHMSEEK_FLOAT(s.d[2], "d3", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
