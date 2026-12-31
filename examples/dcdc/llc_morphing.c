/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 半桥全桥渐变 LLC。桥臂 A 固定 50 % 占空比，桥臂 B 的上管在 A 的下半周期正中间导通一段 d（0 到 0.5）。
// 谐振腔主要对基波起作用，两个桥臂合成电压的基波是 (2 * Vin / pi) * (1 + sin(pi * d))，所以增益
//     g = (1 + sin(pi * d)) / 2，从 0.5（半桥）连续变到 1（全桥）
// 按输入电压直接算出 d，环路只修正剩下的一点误差。
// LLC that morphs between half and full bridge. Leg A runs at 50 % duty. The high side of leg B conducts for d (0 to 0.5), centred in the low half cycle of leg A.
// The tank responds mainly to the fundamental, which for the two legs together is (2 * Vin / pi) * (1 + sin(pi * d)), so the gain is
//     g = (1 + sin(pi * d)) / 2, moving continuously from 0.5 (half bridge) to 1 (full bridge)
// d is computed from the input voltage, and the loop only corrects the small remaining error.

#include <math.h>

#define FS     100000.0f    // Hz，等于谐振频率 / equal to the resonant frequency
#define VREF   48.0f        // V
#define N      4.0f         // 匝比 / turns ratio
#define VF     0.5f         // 整流管压降 V / rectifier drop
#define KP     0.002f       // 1/V
#define KI     20.0f        // 1/(V s)
#define PI_F   3.14159265f

typedef struct { float integ, g, d; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->integ = 0.0f; s->g = 0.5f; s->d = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float vfb)                                             //< Vfb[V]
{
    float e = VREF - vfb;
    s->integ = clampf(s->integ + KI / FS * e, -0.1f, 0.1f);
    s->g = clampf(N * (VREF + VF) / vin + KP * e + s->integ, 0.5f, 1.0f);   //= g
    s->d = asinf(2.0f * s->g - 1.0f) / PI_F;                                //= d
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin Vfb Vo"; }   // 控制用前 2 个，Vo 只为记录 / the control uses the first 2; Vo is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, 0.5, 0.0, 150e-9);
    double d = (double)s.d + 150e-9 * (double)FS;                           // 补上死区吃掉的宽度 / make up for the dead time
    ohmseek_leg(pwm, 2, 3, d, 0.75 - 0.5 * d, 150e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.g, "g", ""),
    OHMSEEK_FLOAT(s.d, "d", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
