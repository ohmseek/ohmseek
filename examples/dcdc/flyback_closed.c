/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 反激双环控制：外环稳输出电压，内环稳电流；每个开关周期算一次。
// Two-loop flyback control: the outer loop regulates the output voltage, the inner loop the current; once per switching period.
//
// 脉冲居中，所以周期开始时正好是管子关断的中点：此刻采到的副边二极管电流就是折到副边的励磁电流平均值。
// The pulse is centred, so the period starts in the middle of the off-time: the secondary diode current sampled there is the
// average magnetizing current seen from the secondary.
//
// 反激有右半平面零点（这里满载约 19 kHz），电压环不能快，穿越取约 1 kHz。
// A flyback has a right-half-plane zero (about 19 kHz here at full load), so the voltage loop must be slow: about 1 kHz.

#define FS     100000.0f    // Hz
#define VREF   12.0f        // V
#define SLEW   3000.0f      // 软起动 V/s / soft start
#define NPS    4.0f         // 匝比 / turns ratio
#define KPI    0.6f         // 电流环 V/A = 2 pi * 7.6 kHz * Lm/n^2 / current loop
#define KPV    3.0f         // 电压环 A/V / voltage loop
#define KIV    3000.0f      // A/(V s)
#define IMAX   16.0f        // 副边电流限值 A / secondary current limit

typedef struct { float vref, integ, iref, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->vref = s->integ = s->iref = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float isec,                                            //< iD[A]
                     float vo)                                              //< Vo[V]
{
    s->vref = clampf(s->vref + SLEW / FS, 0.0f, VREF);                      //= vref[V]
    float e = s->vref - vo;
    s->integ = clampf(s->integ + KIV / FS * e, 0.0f, IMAX);
    s->iref = clampf(s->integ + KPV * e, 0.0f, IMAX);                       //= iref[A]
    // 稳态伏秒平衡 d*Vin/n = (1-d)*Vo 作前馈，电流环只补误差
    // volt-second balance d*Vin/n = (1-d)*Vo as feed-forward; the current loop only corrects the error
    s->duty = clampf((vo + KPI * (s->iref - isec)) / (vin / NPS + vo), 0.0f, 0.7f);   //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iD Vo"; }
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
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
