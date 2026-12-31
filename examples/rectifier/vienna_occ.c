/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 单周期控制。每相开关在周期开始时导通，电感电流的大小碰到一条下斜的门槛就关断：
//     |i| = im * (1 - t / T)，关断时 t / T 就是占空比 d，所以 |i| = im * (1 - d)
// 维也纳整流器里 |e| = (1 - d) * Vdc / 2，两式一比，|i| 正比于 |e|：每一相看上去就是一只电阻，功率因数自然为 1。
// 电压环只调门槛高度 im，也就是调这只电阻的大小。
// One-cycle control. The switch of each phase turns on at the start of the period and off when the magnitude of its inductor current meets a falling threshold:
//     |i| = im * (1 - t / T). At turn-off t / T is the duty d, so |i| = im * (1 - d)
// In a Vienna rectifier |e| = (1 - d) * Vdc / 2. Comparing the two, |i| is proportional to |e|: each phase looks like a resistor, with unity power factor.
// The voltage loop only sets the height im of the threshold, that is, the value of this resistor.

#define FS     60000.0f     // Hz
#define VREF   750.0f       // V
#define KPV    0.2f         // A/V，穿越约 20 Hz / about 20 Hz
#define KIV    5.0f         // A/(V s)
#define KBAL   0.05f        // 中点平衡 A/V / midpoint balance
#define IMAX   40.0f        // A

typedef struct { float vint, im, bal; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->vint = 14.0f; s->im = s->bal = 0.0f; }

static void ctl_step(State *s,
                     float vc1, float vc2)                                  //< Vc1[V]
{
    float ev = VREF - vc1 - vc2;
    s->vint = clampf(s->vint + KIV / FS * ev, 0.0f, IMAX);
    s->im = clampf(s->vint + KPV * ev, 0.0f, IMAX);                         //= im[A]
    s->bal = clampf(KBAL * (vc1 - vc2), -1.0f, 1.0f);                       // 上电容偏高时抬高正半周的门槛，开关多导通一会儿，电流改流进中点、给下电容充电 / if the upper capacitor is high, raise the threshold of the positive half cycles: the switches stay on longer and more current goes into the midpoint to charge the lower one
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vc1 Vc2 ia ib ic ina inb inc ea Vdc"; }   // 控制用前 2 个，六个电流给比较器用，其余只为记录 / the control uses the first 2, the six currents feed the comparators, the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GA GB GC"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1]);
    pwm->freq = FS;
    for (int k = 0; k < 3; k++) {
        int pos = in[2 + k] >= 0.0;
        double level = (double)(s.im + (pos ? s.bal : -s.bal));
        pwm->gate[k].on = 0.0;
        pwm->gate[k].off = 0.98;
        pwm->cmp[k].action = OHMSEEK_CMP_OFF;                               // |i| 高于门槛就关断 / turn off when |i| exceeds the threshold
        pwm->cmp[k].in = pos ? 2 + k : 5 + k;
        pwm->cmp[k].gate = k;
        pwm->cmp[k].level = level;
        pwm->cmp[k].slope = -level * (double)FS;
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.im, "im", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
