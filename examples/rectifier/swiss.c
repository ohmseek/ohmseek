/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// Swiss 整流器：降压型三相功率因数校正。二极管桥取出最高和最低两相，三只低频双向开关把中间一相接到中点，
// 两只高频管子分别对正、负半边降压。
// Swiss rectifier: buck-type three-phase power factor correction. A diode bridge selects the highest and lowest phase, three
// low-frequency bidirectional switches connect the middle phase to the midpoint, and two fast switches step down each half.
//
// 上管占空比正比于最高相电压，下管占空比正比于最低相电压的绝对值：三相电流就都正比于各自的电压，输出电压又正好是常数。
// The upper duty is proportional to the highest phase voltage and the lower one to the magnitude of the lowest: every phase current is
// then proportional to its voltage, and the output voltage is constant. 开环 / open loop.
#include <math.h>

#define FS     50000.0f     // Hz
#define VO     400.0f       // V

typedef struct { float dp, dn; int mid; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->dp = s->dn = 0.0f; s->mid = 0; }

static void ctl_step(State *s,
                     float ea, float eb)                                    //< ea[V]
{
    float ec = -ea - eb;
    float hi = fmaxf(ea, fmaxf(eb, ec)), lo = fminf(ea, fminf(eb, ec));
    float k = VO / (ea * ea + eb * eb + ec * ec + 1.0f);
    s->dp = clampf(k * hi, 0.0f, 0.98f);                                    //= dp
    s->dn = clampf(-k * lo, 0.0f, 0.98f);                                   //= dn
    s->mid = (ea < hi && ea > lo) ? 0 : (eb < hi && eb > lo) ? 1 : 2;       // 中间那一相 / the middle phase
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb ia ib ic iL Vo"; }   // 控制只用前 2 个，其余为了记录波形 / control uses the first 2; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "TP TN GA GB GC"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.dp;    // 居中 / centred
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.dp;
    pwm->gate[1].on = 0.5 - 0.5 * (double)s.dn;
    pwm->gate[1].off = 0.5 + 0.5 * (double)s.dn;
    for (int k = 0; k < 3; k++) {
        pwm->gate[2 + k].on = 0.0;
        pwm->gate[2 + k].off = k == s.mid ? 1.0 : 0.0;
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.dp, "dp", ""),
    OHMSEEK_FLOAT(s.dn, "dn", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
