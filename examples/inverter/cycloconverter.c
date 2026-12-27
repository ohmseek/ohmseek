/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 无环流周波变换器的触发控制，余弦交点法：三相桥的平均输出是 1.35*VLL*cos(a)，每只管子从自然换相点数起，
// 走到 cos(角度) 等于正弦给定时触发，输出电压就跟着给定走。反组接反了，用相反的给定。
// Firing control of a cycloconverter without circulating current, by the cosine-crossing method: a three-phase bridge gives 1.35*VLL*cos(a)
// on average, so each thyristor fires when the cosine of the angle since its natural commutation point falls to the sine reference, and the
// output follows the reference. The negative bridge is connected the other way round and uses the negated reference.
//
// 每 100 µs（电网 1.8°）算一次。新值下个周期才生效，所以按电网角度往前推一个周期，在周期内给出准确的触发时刻。
// One control step every 100 us (1.8 degrees of the supply). New values act in the next period, so the supply angle is predicted one period
// ahead and the firing instant is placed exactly within that period.
#include <math.h>

#define FS     10000.0f     // Hz
#define PI_F   3.14159265f
#define DTH    (2.0f * PI_F * 50.0f / FS)       // 每周期电网转过的角度 / supply angle per period
#define FO     10.0f        // 输出频率 Hz / output frequency
#define MREF   0.8f         // 调制比：输出峰值 / (1.35*VLL) / output peak over 1.35*VLL
#define AMIN   0.17f        // 最小触发角 10° / smallest firing angle
#define AMAX   2.70f        // 最大触发角 155°，留出换相余量 / largest firing angle, leaves a commutation margin
#define WIDTH  1.40f        // 脉冲宽 80°：上下两只管子要同时有触发 / 80 degree pulses, so an upper and a lower device are gated together
#define IZ     0.05f        // A，低于它算电流到零 / counts as zero current
#define NWAIT  4            // 换组前等的拍数 / steps to wait before changing bridges

typedef struct {
    float tho, m;           // 输出角度、给定 / output angle and reference
    float w[2][6];          // 每只管子本次脉冲还剩多少角度，0 = 没有 / angle left of the present pulse
    int fired[2][6];
    float on[2][6], off[2][6];                  // 下个周期的门极脉冲，占周期的比例 / gate pulses of the next period
    float bank;             // 1 = 正组，-1 = 反组 / positive or negative bridge
    int zero;
} State;

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    s->bank = 1.0f;
}

static void fire(State *s, int b, float th, float r)
{
    float a = acosf(r);                                                     // |r| <= MREF
    a = a < AMIN ? AMIN : (a > AMAX ? AMAX : a);
    for (int k = 0; k < 6; k++) {
        // 从自然换相点数起的角度：T1 在 30°，之后每只晚 60° / angle since natural commutation: 30 degrees for T1, then 60 degrees apart
        float x = th - PI_F / 6.0f - PI_F / 3.0f * (float)k;
        x -= 2.0f * PI_F * floorf(x / (2.0f * PI_F));
        s->on[b][k] = s->off[b][k] = 0.0f;
        if (x > 5.0f) s->fired[b][k] = 0;
        if (s->w[b][k] > 0.0f) {                                            // 脉冲还没完 / pulse still running
            s->off[b][k] = s->w[b][k] < DTH ? s->w[b][k] / DTH : 1.0f;
            s->w[b][k] -= DTH;
        } else if (!s->fired[b][k] && x < 5.0f && x + DTH > a) {
            float d = x < a ? (a - x) / DTH : 0.0f;
            s->on[b][k] = d;
            s->off[b][k] = 1.0f;
            s->w[b][k] = WIDTH - (1.0f - d) * DTH;
            s->fired[b][k] = 1;
        }
    }
}

static void ctl_step(State *s,
                     float ea, float eb,                                    //< ea[V]
                     float io)                                              //< io[A]
{
    float th = atan2f(ea, -(ea + 2.0f * eb) * 0.57735027f) + DTH;           // a 相 = sin(th)，推到下个周期开始 / phase a = sin(th), at the start of the next period
    s->tho += 2.0f * PI_F * FO / FS;
    if (s->tho > 2.0f * PI_F) s->tho -= 2.0f * PI_F;
    s->m = MREF * sinf(s->tho);                                             //= m
    fire(s, 0, th, s->m);
    fire(s, 1, th, -s->m);

    s->zero = fabsf(io) < IZ ? s->zero + 1 : 0;
    if (s->zero >= NWAIT) s->bank = s->m > 0.0f ? 1.0f : -1.0f;             //= bank
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb io vo ia"; }   // 控制只用前 3 个，其余为了记录波形 / control uses the first 3; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GP1 GP2 GP3 GP4 GP5 GP6 GN1 GN2 GN3 GN4 GN5 GN6"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    for (int b = 0; b < 2; b++)
        for (int k = 0; k < 6; k++) {
            int go = (b == 0) == (s.bank > 0.0f);                           // 只给当班的一组发脉冲 / only the active bridge gets pulses
            pwm->gate[6 * b + k].on = go ? (double)s.on[b][k] : 0.0;
            pwm->gate[6 * b + k].off = go ? (double)s.off[b][k] : 0.0;
        }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.m, "m", ""),
    OHMSEEK_FLOAT(s.bank, "bank", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
