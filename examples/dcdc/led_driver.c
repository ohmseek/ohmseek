/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// LED 恒流驱动：只控电感电流，不控输出电压；改电流给定就是模拟调光。
// Constant-current LED driver: only the inductor current is controlled, not the output voltage; changing the reference dims the LEDs.

#define FS     100000.0f    // Hz
#define I_HI   1.0f         // A
#define I_LO   0.35f        // A
#define T_DIM  3.0e-3f      // 调光时刻 s / dimming instant
#define KPI    7.0f         // V/A，穿越约 5 kHz / about 5 kHz
#define KII    20000.0f     // V/(A s)

typedef struct { float t, iref, uint, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->iref = s->uint = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vo)                                              //< Vo[V]
{
    s->t += 1.0f / FS;
    s->iref = s->t < T_DIM ? I_HI : I_LO;                                   //= iref[A]
    float e = s->iref - il;
    s->uint = clampf(s->uint + KII / FS * e, -3.0f, 3.0f);
    s->duty = clampf((vo + KPI * e + s->uint) / vin, 0.0f, 0.95f);          //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo Iled"; }   // 控制只用前 3 个，其余为了记录波形 / control uses the first 3; the rest are only recorded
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
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
