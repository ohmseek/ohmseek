/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 无桥（双 Boost）PFC 的控制算法：两只管子用同一个门极，正负半周各由一只升压、另一只续流。
// Bridgeless (dual-boost) PFC control: both switches share one gate; in each half cycle one boosts and the other returns the current.
//
// 平均电流控制，每个开关周期算一次；脉冲居中，周期开始时采到的电感电流就是周期平均值。
// Average current control, once per switching period; the pulse is centred, so the current sampled at the start of the period
// is its average.
//
// 电压环输出功率给定，除以输入电压均方值得到等效电导 g，电流给定 = g * |vac|，所以电流跟着电压走。
// The voltage loop sets a power; divided by the mean square of the line voltage it gives a conductance g, and the current
// reference g * |vac| follows the line voltage.

#define FS      65000.0f    // Hz
#define VREF    400.0f      // V
#define L_H     400.0e-6f   // 升压电感 H / boost inductance
#define KPI     (6.2831853f * 6000.0f * L_H)    // 电流环 V/A，穿越约 6 kHz / current loop, about 6 kHz
#define KII     (KPI * 6.2831853f * 600.0f)     // V/(A s)
#define KPV     16.0f       // 电压环 W/V，穿越约 6 Hz：再快，母线的 100 Hz 纹波会漏进电流给定 / voltage loop, about 6 Hz; faster would let the 100 Hz bus ripple distort the current
#define KIV     250.0f      // W/(V s)
#define PMAX    1500.0f     // W
#define KMS     (6.2831853f * 1.0f / FS)        // 均方值低通 1 Hz / 1 Hz low-pass for the mean square

typedef struct { float ms, pint, g, iref, uint, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    s->ms = 230.0f * 230.0f;
    s->pint = s->g = s->iref = s->uint = s->duty = 0.0f;
}

static void ctl_step(State *s,
                     float vac,                                             //< vac[V]
                     float il,                                              //< iL[A]
                     float vbus)                                            //< Vbus[V]
{
    float v = vac < 0.0f ? -vac : vac;
    float i = il < 0.0f ? -il : il;
    s->ms += KMS * (v * v - s->ms);
    float ev = VREF - vbus;
    s->pint = clampf(s->pint + KIV / FS * ev, 0.0f, PMAX);
    s->g = clampf(s->pint + KPV * ev, 0.0f, PMAX) / clampf(s->ms, 5000.0f, 1.0e5f);   //= g[S]
    s->iref = s->g * v;                                                     //= iref[A]
    float ei = s->iref - i;
    s->uint = clampf(s->uint + KII / FS * ei, -20.0f, 20.0f);
    s->duty = clampf(1.0f - (v - KPI * ei - s->uint) / vbus, 0.0f, 0.97f);  //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "vac iL Vbus"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.duty;    // 脉冲居中 / centred pulse
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.duty;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.g, "g", "S"),
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
