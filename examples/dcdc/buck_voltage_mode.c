/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 同步 Buck 电压模式数字控制：PID，每个开关周期算一次。
// Synchronous buck, digital voltage-mode control: a PID computed once per switching period.
//
// LC 双极点在 4 kHz，PID 的两个零点放在那里；穿越频率约 12 kHz。
// The LC double pole is at 4 kHz and both PID zeros sit there; the loop crosses over at about 12 kHz.
//
// 微分项对输出电压求，不对误差求，给定变化时占空比不会跳。
// The derivative acts on the output voltage, not on the error, so a reference change does not kick the duty cycle.

#define FS     500000.0f    // 开关频率 = 控制频率 Hz / switching = control frequency
#define VREF   5.0f         // V
#define SLEW   2500.0f      // 软起动 V/s / soft start
#define KP     0.25f        // 1/V
#define KI     3160.0f      // 1/(V s)
#define KD     4.9e-6f      // s/V

typedef struct { float vref, vo_old, integ, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->vref = s->vo_old = s->integ = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vo)                                              //< Vo[V]
{
    s->vref = clampf(s->vref + SLEW / FS, 0.0f, VREF);                      //= vref[V]
    float e = s->vref - vo;
    s->integ = clampf(s->integ + KI / FS * e, 0.0f, 0.95f);
    s->duty = clampf(s->integ + KP * e - KD * FS * (vo - s->vo_old), 0.0f, 0.95f);   //= duty
    s->vo_old = vo;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, 30e-9);   // 脉冲居中，死区 30 ns / centred pulse, 30 ns dead time
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
