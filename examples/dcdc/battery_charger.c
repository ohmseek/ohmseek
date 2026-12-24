/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 锂电池恒流恒压充电：电压环输出电流给定并限幅，限幅值就是恒流值，所以恒流转恒压自动完成。
// Constant-current / constant-voltage lithium battery charging: the voltage loop sets the current reference, and its limit is the
// charging current, so the change from constant current to constant voltage happens by itself.

#define FS     100000.0f    // Hz
#define VSET   54.6f        // 恒压 V / charging voltage
#define ISET   10.0f        // 恒流 A / charging current
#define KPI    2.4f         // 电流环 V/A，穿越约 8 kHz / current loop, about 8 kHz
#define KII    3000.0f      // V/(A s)
#define KIV    60000.0f     // 电压环 A/(V s)：被控对象就是电池内阻，纯积分即可 / voltage loop: the plant is the battery resistance, an integrator is enough

typedef struct { float iref, uint, duty; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->iref = s->uint = s->duty = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vo)                                              //< Vo[V]
{
    s->iref = clampf(s->iref + KIV / FS * (VSET - vo), 0.0f, ISET);         //= iref[A]
    float e = s->iref - il;
    s->uint = clampf(s->uint + KII / FS * e, -5.0f, 5.0f);
    s->duty = clampf((vo + KPI * e + s->uint) / vin, 0.0f, 0.95f);          //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo Ibat"; }   // 控制只用前 3 个，其余为了记录波形 / control uses the first 3; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, 100e-9);   // 脉冲居中，死区 100 ns / centred pulse, 100 ns dead time
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
