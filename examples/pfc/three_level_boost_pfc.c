/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三电平 Boost PFC：两只管子串联、错开半个周期，每只只承受一半母线电压，电感纹波频率是开关频率的两倍。
// Three-level boost PFC: two switches in series, half a period apart; each blocks half the bus and the inductor ripple is at twice
// the switching frequency.
//
// 平均电流控制；两只电容的电压差用来微调两只管子的占空比，让母线中点居中。
// Average current control; the difference between the two capacitor voltages trims the two duty cycles to keep the midpoint centred.

#define FS      65000.0f    // Hz
#define VREF    400.0f      // V
#define L_H     200.0e-6f   // 升压电感 H / boost inductance
#define KPI     (6.2831853f * 6000.0f * L_H)    // 电流环 V/A / current loop
#define KII     (KPI * 6.2831853f * 600.0f)     // V/(A s)
#define KPV     16.0f       // 电压环 W/V / voltage loop
#define KIV     250.0f      // W/(V s)
#define KBAL    0.002f      // 中点平衡 1/V / midpoint balance
#define PMAX    1500.0f     // W
#define KMS     (6.2831853f * 1.0f / FS)        // 均方值低通 1 Hz / 1 Hz low-pass for the mean square

typedef struct { float ms, pint, iref, uint, d1, d2; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    s->ms = 230.0f * 230.0f;
    s->pint = s->iref = s->uint = s->d1 = s->d2 = 0.0f;
}

static void ctl_step(State *s,
                     float vac,                                             //< vac[V]
                     float il,                                              //< iL[A]
                     float vc1, float vc2)                                  //< Vc1[V]
{
    float v = vac < 0.0f ? -vac : vac;
    float vbus = vc1 + vc2;
    s->ms += KMS * (v * v - s->ms);
    float ev = VREF - vbus;
    s->pint = clampf(s->pint + KIV / FS * ev, 0.0f, PMAX);
    s->iref = clampf(s->pint + KPV * ev, 0.0f, PMAX) / clampf(s->ms, 5000.0f, 1.0e5f) * v;   //= iref[A]
    float ei = s->iref - il;
    s->uint = clampf(s->uint + KII / FS * ei, -20.0f, 20.0f);
    float d = 1.0f - (v - KPI * ei - s->uint) / vbus;
    // 上管导通时电流绕过 C1，所以 C1 偏高就让上管多导通 / the upper switch bypasses C1, so it stays on longer when C1 is high
    float b = clampf(KBAL * (vc1 - vc2), -0.05f, 0.05f);
    s->d1 = clampf(d + b, 0.0f, 0.97f);                                     //= d1
    s->d2 = clampf(d - b, 0.0f, 0.97f);                                     //= d2
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "vac iL Vc1 Vc2 Vbus"; }   // 控制只用前 4 个，其余为了记录波形 / control uses the first 4; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.d1;    // 居中 / centred
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.d1;
    pwm->gate[1].on = 1.0 - 0.5 * (double)s.d2;    // 错开半个周期，跨过周期边界 / half a period later, across the period boundary
    pwm->gate[1].off = 0.5 * (double)s.d2;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.d1, "d1", ""),
    OHMSEEK_FLOAT(s.d2, "d2", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
