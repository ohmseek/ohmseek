/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 输入串联、输出并联的双有源桥：一个共用的输出电压环，加一个输入均压环。
// 移相 d 是占半个周期的比例。每个模块的输入电流正比于 d * (1 - d)，跟自己的输入电压无关。
// Dual active bridges with series inputs and parallel outputs: one common output-voltage loop and one input-balancing loop.
// The phase shift d is a fraction of half a period. The input current of each module is proportional to d * (1 - d) and independent of its own input voltage.

#define FS     80000.0f     // Hz
#define VREF   400.0f       // V
#define D0     0.2f         // 移相的起点 / initial phase shift
#define KP     0.004f       // 1/V
#define KI     4.0f         // 1/(V s)
#define KBP    0.001f       // 均压 1/V / balancing
#define KBI    0.25f        // 1/(V s)
#define T_BAL  5.0e-3f      // 从这一刻起均压 s / balancing starts here
#define DEAD   150.0e-9     // s

typedef struct { float t, vint, bint, d, d1, d2; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->bint = s->d1 = s->d2 = 0.0f; s->d = s->vint = D0; }

static void ctl_step(State *s,
                     float vo,                                              //< Vo[V]
                     float v1, float v2)                                    //< V1[V]
{
    s->t += 1.0f / FS;
    float e = VREF - vo, x = 0.0f;
    s->vint = clampf(s->vint + KI / FS * e, 0.0f, 0.45f);
    s->d = clampf(s->vint + KP * e, 0.0f, 0.45f);
    if (s->t > T_BAL) {     // 输入电压高的那个多传一点，把自己的电容放低 / the module with the higher input transfers more, which discharges its capacitor
        s->bint = clampf(s->bint + KBI / FS * (v1 - v2), -0.1f, 0.1f);
        x = clampf(s->bint + KBP * (v1 - v2), -0.1f, 0.1f);
    }
    s->d1 = clampf(s->d + x, 0.0f, 0.5f);                                   //= d1
    s->d2 = clampf(s->d - x, 0.0f, 0.5f);                                   //= d2
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo V1 V2 iL1 iL2"; }   // 两个电流只为记录 / the currents are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "A1 B1 C1 D1 A2 B2 C2 D2"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    // 第二个模块错开四分之一周期，输出纹波更小 / the second module runs a quarter period later, which reduces the output ripple
    ohmseek_leg(pwm, 0, 1, 0.5, 0.0, DEAD);
    ohmseek_leg(pwm, 2, 3, 0.5, 0.5 * (double)s.d1, DEAD);
    ohmseek_leg(pwm, 4, 5, 0.5, 0.25, DEAD);
    ohmseek_leg(pwm, 6, 7, 0.5, 0.25 + 0.5 * (double)s.d2, DEAD);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.d1, "d1", ""),
    OHMSEEK_FLOAT(s.d2, "d2", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
