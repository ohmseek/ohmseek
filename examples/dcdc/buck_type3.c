/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 模拟控制的脉宽调制器：误差放大器输出和 0~1 V 的锯齿波比较，占空比 = 误差电压 / 锯齿幅值。补偿全在电路里，这里只有比较器。
// The pulse-width modulator of an analog controller: the error-amplifier output is compared with a 0 to 1 V sawtooth, so the duty cycle is
// the error voltage divided by the ramp height. All compensation is in the circuit; only the comparator is here.

#define FS     500000.0f    // Hz
#define VRAMP  1.0f         // 锯齿幅值 V / ramp height
#define DMAX   0.9f

typedef struct { float duty; } State;

static void ctl_init(State *s) { s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vea)                                             //< Vea[V]
{
    float d = vea / VRAMP;
    s->duty = d < 0.0f ? 0.0f : (d > DMAX ? DMAX : d);                      //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vea Vo iL Io"; }   // 控制只用前 1 个，其余为了记录波形 / control uses the first 1; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.0, 30e-9);            // 死区 30 ns / dead time
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
