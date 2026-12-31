/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 恒定导通时间控制：比较器一直盯着输出电压，碰到谷值门槛就开通上管，开通时间固定。
// 导通时间按 Vref/(Vin*FN) 算，输入变了频率也大致不变；负载只影响压降，频率略有变化。
// Constant on-time control: a comparator watches the output voltage and turns the high side on when it reaches the valley threshold.
// The on-time is Vref/(Vin*FN), so the frequency stays roughly constant when the input changes; the load only shifts it a little through the voltage drops.
//
// 比较器管的是谷值，平均值要高半个纹波。慢速积分把门槛往下修，让平均值等于给定。
// 比较器靠电容 ESR 上的纹波判断电流到了谷底。ESR 太小（ESR*Co < ton/2）时纹波相位滞后，会一次连发两个脉冲。
// The comparator sets the valley, so the average sits half the ripple above it. A slow integrator lowers the threshold until the average matches the reference.
// The ripple on the capacitor ESR tells the comparator when the current is at its valley. With too little ESR (ESR*Co < ton/2) the ripple lags
// and pulses come in pairs.

#define FN     500000.0f    // 想要的频率 Hz / target frequency
#define FMIN   20000.0f     // 最低频率 Hz / lowest frequency
#define VREF   1.2f         // V
#define TOFF   150.0e-9     // 最短关断时间 s / minimum off-time
#define TD     20.0e-9      // 死区 s / dead time
#define KI     5000.0f      // 修正谷值的积分增益 1/s / integral gain of the valley trim

typedef struct { float trim, valley, ton, fsw; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->trim = s->valley = s->ton = s->fsw = 0.0f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float vf,                                              //< Vf[V]，滤掉纹波的输出 / output without its ripple
                     float dt)                                              // 上一个周期的长度 s / length of the last period
{
    s->fsw = dt > 0.0f ? 1.0e-3f / dt : 0.0f;                               //= fsw[kHz]
    s->trim = clampf(s->trim + KI * dt * (VREF - vf), -0.05f, 0.05f);
    s->valley = VREF + s->trim;                                             //= valley[V]
    s->ton = VREF / (vin * FN);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin Vf Vo iL Io"; }   // 控制用前 2 个，Vo 给比较器用 / the control uses the first 2; Vo feeds the comparator
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)pwm->last_period);
    pwm->freq = pwm->last_period > 0.0 ? FMIN : FN;                         // 第一个周期不发脉冲，别让它拖太久 / the first period has no pulse, so keep it short
    ohmseek_leg(pwm, 0, 1, ((double)s.ton + TD) * pwm->freq, 0.0, TD);
    pwm->cmp[0].action = OHMSEEK_CMP_RESTART;                               // Vo 低于谷值就开始下一个周期 / start the next period when Vo falls below the valley
    pwm->cmp[0].in = 2;
    pwm->cmp[0].below = 1;
    pwm->cmp[0].gate = 0;
    pwm->cmp[0].level = s.valley;
    pwm->cmp[0].blank = TOFF;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.valley, "valley", "V"),
    OHMSEEK_FLOAT(s.fsw, "fsw", "kHz"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
