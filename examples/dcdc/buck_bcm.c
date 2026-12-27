/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 临界导通控制：电感电流从零升到峰值就关断，落回零就立刻开始下一个周期。电流是三角波，平均值正好是峰值的一半，
// 所以电压环直接给峰值就等于给输出电流。二极管电流自然到零，没有反向恢复。
// Critical-conduction control: the switch turns off when the inductor current reaches the peak, and the next period starts as soon as
// the current is back at zero. The current is a triangle whose average is half its peak, so setting the peak sets the output current.
// The diode current falls to zero by itself, without reverse recovery.

#define VREF   24.0f        // V
#define FMIN   20000.0f     // 最低频率 Hz：电流一直不到零时才用到 / lowest frequency, used only if the current never reaches zero
#define IZ     0.01f        // 判过零的门槛 A / zero-current threshold
#define KPV    3.0f         // 峰值 A/V，穿越约 1 kHz / peak current per volt, about 1 kHz
#define KIV    4000.0f      // A/(V s)
#define IMAX   9.0f         // A
#define TSS    3.0e-3f      // 软起动 s / soft start

typedef struct { float t, vint, ipk, fsw; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->ipk = s->fsw = 0.0f; }

static void ctl_step(State *s,
                     float vo,                                              //< Vo[V]
                     float dt)                                              // 上一个周期的长度 s / length of the last period
{
    s->t += dt;
    s->fsw = dt > 0.0f ? 1.0e-3f / dt : 0.0f;                               //= fsw[kHz]
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV * dt * e, 0.0f, IMAX);
    s->ipk = clampf(s->vint + KPV * e, 0.3f, IMAX);                         //= ipk[A]
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo iL Io"; }   // 电压环只用第 1 个，iL 给比较器用 / the loop uses the first; iL feeds the comparators
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)pwm->last_period);
    pwm->freq = FMIN;
    pwm->gate[0].on = 0.0;
    pwm->gate[0].off = 0.8;
    pwm->cmp[0].action = OHMSEEK_CMP_OFF;                                   // 到峰值关断 / turn off at the peak
    pwm->cmp[0].in = 1;
    pwm->cmp[0].gate = 0;
    pwm->cmp[0].level = s.ipk;
    pwm->cmp[1].action = OHMSEEK_CMP_RESTART;                               // 到零开始下一个周期 / start the next period at zero current
    pwm->cmp[1].in = 1;
    pwm->cmp[1].below = 1;
    pwm->cmp[1].gate = 0;
    pwm->cmp[1].level = IZ;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.ipk, "ipk", "A"),
    OHMSEEK_FLOAT(s.fsw, "fsw", "kHz"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
