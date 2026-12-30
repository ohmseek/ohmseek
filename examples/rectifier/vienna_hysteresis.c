/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 滞环电流控制：每相只问一句，电流偏离给定有没有超过 HB。开关导通，电流的绝对值上升；关断则下降。
// Hysteresis current control: each phase only asks whether its current has left the band of HB around the reference. Closing the switch makes
// the magnitude of the current rise, opening it makes it fall.
//
// 好处是响应最快、不用调电流环；代价是开关频率随电压和时刻变化，滤波器不好设计。
// It is as fast as it gets and has no current loop to tune; the price is a switching frequency that keeps changing, which makes filter
// design harder.
#include <math.h>

#define FCLK   1000000.0f   // 比较频率 Hz / comparison rate
#define NV     50           // 电压环每 50 拍算一次，20 kHz / the voltage loop runs every 50 steps
#define VREF   800.0f       // V
#define HB     1.0f         // 滞环半宽 A / half width of the band
#define KPV    0.2f         // A/V，穿越约 20 Hz / about 20 Hz
#define KIV    5.0f         // A/(V s)
#define KBAL   0.3f         // 中点平衡 A/V / midpoint balance
#define IMAX   40.0f        // A

typedef struct { float vint, ipk, iref, ibal; int n, on[3]; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
}

static void phase(State *s, int k, float e, float em, float i)
{
    float sg = e < 0.0f ? -1.0f : 1.0f;
    float d = sg * (s->ipk * e / em + s->ibal - i);                         // 绝对值还差多少 / how much magnitude is missing
    if (d > HB) s->on[k] = 1;
    if (d < -HB) s->on[k] = 0;
}

static void ctl_step(State *s,
                     float ea, float eb,                                    //< ea[V]
                     float ia, float ib,                                    //< ia[A]
                     float vc1, float vc2)                                  //< Vc1[V]
{
    if (s->n == 0) {
        float ev = VREF - vc1 - vc2;
        s->vint = clampf(s->vint + KIV * NV / FCLK * ev, 0.0f, IMAX);
        s->ipk = clampf(s->vint + KPV * ev, 0.0f, IMAX);                    //= ipk[A]
        s->ibal = clampf(KBAL * (vc1 - vc2), -1.0f, 1.0f);
    }
    s->n = (s->n + 1) % NV;

    float be = (ea + 2.0f * eb) * 0.57735027f, em = sqrtf(ea * ea + be * be) + 1.0e-3f;
    s->iref = s->ipk * ea / em;                                             //= iref[A]
    phase(s, 0, ea, em, ia);
    phase(s, 1, eb, em, ib);
    phase(s, 2, -ea - eb, em, -ia - ib);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb ia ib Vc1 Vc2 Vdc"; }   // 控制只用前 6 个，其余为了记录波形 / control uses the first 6; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GA GB GC"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4], (float)in[5]);
    pwm->freq = FCLK;
    for (int k = 0; k < 3; k++) {                                           // 整拍导通或整拍关断 / on or off for the whole step
        pwm->gate[k].on = 0.0;
        pwm->gate[k].off = s.on[k] ? 1.0 : 0.0;
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.ipk, "ipk", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
