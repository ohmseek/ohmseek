/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 峰值电流控制：电压环给出峰值电流门槛，电感电流碰到门槛就关断。占空比超过 50 % 时会次谐波振荡，门槛要随时间往下斜
// （斜坡补偿），斜率取电感电流下降斜率的一半。
// Peak-current control: the voltage loop sets the current threshold and the switch turns off when the inductor current reaches it.
// Above 50 % duty this oscillates at half the switching frequency unless the threshold slopes down (slope compensation); half the
// falling slope of the inductor current is used here.

#define FS     200000.0f    // Hz
#define VREF   15.0f        // V
#define SE     350000.0f    // 斜坡 A/s，约 (Vo+Vf)/L 的一半 / ramp, about half of (Vo+Vf)/L
#define KPV    4.0f         // A/V，穿越约 3 kHz / about 3 kHz
#define KIV    20000.0f     // A/(V s)
#define IMAX   9.0f         // A
#define TSS    1.0e-3f      // 软起动 s / soft start

typedef struct { float t, vint, ipk; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->ipk = 0.0f; }

static void ctl_step(State *s,
                     float vo)                                              //< Vo[V]
{
    s->t += 1.0f / FS;
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IMAX);
    s->ipk = clampf(s->vint + KPV * e, 0.0f, IMAX);                         //= ipk[A]
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo iL Io"; }   // 电压环只用第 1 个，iL 给比较器用 / the loop uses the first; iL feeds the comparator
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.0;
    pwm->gate[0].off = 0.9;                                                 // 最大占空比 90 % / maximum duty
    pwm->cmp[0].action = OHMSEEK_CMP_OFF;                                   // iL 高于 ipk - SE*t 就关 / turn off when iL exceeds ipk - SE*t
    pwm->cmp[0].in = 1;
    pwm->cmp[0].gate = 0;
    pwm->cmp[0].level = s.ipk;
    pwm->cmp[0].slope = -SE;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.ipk, "ipk", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
