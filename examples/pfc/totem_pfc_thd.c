/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 图腾柱 PFC 的电流为什么会歪：三个毛病，三个开关。0 = 毛病还在，1 = 改好。
// Why the current of a totem-pole PFC is distorted: three faults, three switches. 0 = fault present, 1 = fixed.
//
// 建议的玩法：000 → 100 → 110 → 111 各跑一遍，比较变量 thd；再试 001、101，看谁在起作用。
// Try 000, 100, 110 and 111 and compare the variable thd; then 001 and 101 to see which one matters.
//
// 教学用的简化模型，数值取整，不对应哪一块真实的板子。
// A simplified teaching model with rounded values; it does not describe a particular board.

#ifndef CLEAN_FF
#define CLEAN_FF    0   // 前馈用什么电压：0 = 读到的电压（混进了假的 3 次谐波），1 = 干净的正弦 / feedforward from the polluted reading or from a clean sine
#endif
#ifndef RESONANT
#define RESONANT    0   // 1 = 加一个只管 150 Hz 的谐振项 / add a resonant term at 150 Hz only
#endif
#ifndef SAMPLE_MID
#define SAMPLE_MID  0   // 电流读数：0 = 比导通正中点偏 1.5 us，1 = 正好在中点 / current sample 1.5 us off the pulse centre, or on it
#endif

#include <math.h>

#define FS      100000.0f   // Hz
#define F0      50.0f       // Hz
#define PI2     6.2831853f
#define VREF    400.0f      // V
#define VPK     311.13f     // V
#define IPK0    3.2f        // A，起始电流给定 / initial current reference
#define V3_FAKE 7.0f        // V，电压读数里混进的假 3 次谐波 / false third harmonic in the voltage reading
#define V1_FAKE 0.09f       // 电压读数的基波偏高 9 % / the fundamental reads 9 % high
#define T_LATE  1.5e-6      // s，电流读数的偏差 / error of the current sampling instant
#define L_H     1.0e-3f     // H
#define KPI     (PI2 * 3000.0f * L_H)   // 电流环 V/A，穿越约 3 kHz / current loop, about 3 kHz
#define KII     (KPI * PI2 * 300.0f)    // V/(A s)
#define KR      400.0f      // 谐振项在 150 Hz 的增益 V/A / gain of the resonant term at 150 Hz
#define WC      30.0f       // 谐振项半带宽 rad/s / half bandwidth of the resonant term
#define UR_MAX  60.0f       // V

typedef struct {
    float th;                   // 电网相位 / line angle
    float pint, ipk, vsum;      // 电压环 / voltage loop
    int n;
    float iref, ei, vff, uint, r1, r2, duty;    // 电流环 / current loop
    int blank;                  // 过零附近不发脉冲 / no pulses near the zero crossing
} State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { State z = {0}; *s = z; s->pint = s->ipk = IPK0; }

static void ctl_step(State *s,
                     float vac,                     //< vac[V]
                     float il,                      //< iL[A]
                     float vbus)                    //< Vbus[V]
{
    float sn = sinf(s->th);

    // 电压环：每半个电网周期算一次，给出电流幅值 / voltage loop, once per half line cycle: sets the current amplitude
    s->vsum += VREF - vbus;
    if (++s->n >= (int)(FS / F0 / 2.0f)) {
        float ev = s->vsum / (float)s->n;
        s->pint = clampf(s->pint + 0.004f * ev, 0.0f, 6.0f);
        s->ipk = clampf(s->pint + 0.02f * ev, 0.0f, 6.0f);
        s->vsum = 0.0f;
        s->n = 0;
    }
    s->iref = s->ipk * sn;                          //= iref[A]
    s->ei = s->iref - il;                           //= err[A]

    // 前馈：先按输入、输出电压猜占空比，环路只修剩下的 / feedforward guesses the duty from the voltages; the loop corrects the rest
    float vread = vac + V1_FAKE * VPK * sn + V3_FAKE * sinf(3.0f * s->th);  // 被带歪的读数 / the polluted reading
    s->vff = CLEAN_FF ? VPK * sn : vread;           //= vff[V]

    // 谐振：只对 150 Hz 有大增益，误差还在就一直往上攒 / resonant term: large gain at 150 Hz only, builds up while an error remains
    s->r1 += (2.0f * WC * (KR * s->ei - s->r1) - PI2 * 3.0f * F0 * s->r2) / FS;
    s->r2 += PI2 * 3.0f * F0 * s->r1 / FS;
    float ur = RESONANT ? clampf(s->r1, -UR_MAX, UR_MAX) : 0.0f;

    s->blank = vac < 5.0f && vac > -5.0f;
    if (s->blank) {
        s->uint = 0.0f;
        s->duty = 0.0f;
    } else {
        s->uint = clampf(s->uint + KII / FS * s->ei, -60.0f, 60.0f);
        float d = (s->vff - KPI * s->ei - s->uint - ur) / vbus;     // 上管占空比 / duty of the high switch
        s->duty = clampf(vac > 0.0f ? d : d + 1.0f, 0.02f, 0.98f);  //= duty
    }
    s->th += PI2 * F0 / FS;
    if (s->th > PI2) s->th -= PI2;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口和失真表：只在仿真编译时生效 / simulator glue and THD meter: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

// 失真表：每个电网周期算一次，2 到 40 次谐波合在一起跟基波比 / THD meter: harmonics 2 to 40 against the fundamental, once per line cycle
#define NH 40
#define NCYC ((int)(FS / F0))
static double ma[NH + 1], mb[NH + 1];
static int mn;
static float thd, h3;

static void meter(double i)
{
    for (int k = 1; k <= NH; k++) {
        double a = 6.283185307179586 * k * mn / NCYC;
        ma[k] += i * cos(a);
        mb[k] += i * sin(a);
    }
    if (++mn < NCYC) return;
    double sum = 0.0, h1 = ma[1] * ma[1] + mb[1] * mb[1];
    for (int k = 2; k <= NH; k++) sum += ma[k] * ma[k] + mb[k] * mb[k];
    thd = (float)(100.0 * sqrt(sum / h1));
    h3 = (float)(100.0 * sqrt((ma[3] * ma[3] + mb[3] * mb[3]) / h1));
    for (int k = 1; k <= NH; k++) ma[k] = mb[k] = 0.0;
    mn = 0;
}

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "vac iL Vbus iavg"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void)
{
    ctl_init(&s);
    for (int k = 0; k <= NH; k++) ma[k] = mb[k] = 0.0;
    mn = 0;
    thd = h3 = 0.0f;
}

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    meter(in[3]);
    pwm->freq = FS;
    pwm->off = s.blank;
    // 仿真固定在周期开头读电流，所以这里挪的是脉冲：脉冲中点落在周期开头，就是采在中点；偏开 1.5 us，就是采早了。
    // The simulator samples at the start of the period, so the pulse is moved instead: centred on it, or 1.5 us after it.
    double mid = 0.5 + (SAMPLE_MID ? 0.0 : (double)(T_LATE * FS));
    if (!s.blank) ohmseek_leg(pwm, 0, 1, s.duty, mid - 0.5 * (double)s.duty, 100e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.ei, "err", "A"),
    OHMSEEK_FLOAT(s.vff, "vff", "V"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
    OHMSEEK_FLOAT(thd, "thd", "%"),
    OHMSEEK_FLOAT(h3, "h3", "%"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
