/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 两级 LED 驱动。前级 Boost PFC：平均电流控制，母线电压环很慢。后级反激工作在断续模式，每个周期送出的能量是
// 0.5*L*Ipk^2，Ipk = Vbus*D/(L*fs)，所以电流环算的是 D*Vbus，再除以实测母线电压：母线的 100 Hz 纹波当拍就抵消掉。
// Two-stage LED driver. Boost PFC stage: average current control with a slow bus-voltage loop. The flyback runs in discontinuous mode
// and delivers 0.5*L*Ipk^2 per period with Ipk = Vbus*D/(L*fs), so the LED current loop computes D*Vbus and divides it by the measured
// bus voltage, which cancels the 100 Hz bus ripple within the same period.

#define FS      100000.0f   // Hz
#define VREF    400.0f      // V
#define KPI     110.0f      // PFC 电流环 V/A，穿越约 4.4 kHz / PFC current loop, about 4.4 kHz
#define KII     300000.0f   // V/(A s)
#define KPV     1.4f        // 母线电压环 W/V，穿越约 8 Hz / bus-voltage loop, about 8 Hz
#define KIV     25.0f       // W/(V s)
#define PMAX    150.0f      // W
#define KMS     (6.2831853f * 1.0f / FS)        // 均方值低通 1 Hz / 1 Hz low-pass for the mean square
#define ILED    2.0f        // A
#define KPL     30.0f       // 灯电流环 V/A，穿越约 200 Hz / LED current loop, about 200 Hz
#define KIL     35000.0f    // V/(A s)
#define TSS     20.0e-3f    // 软起动 s / soft start

typedef struct { float t, ms, pint, iref, uint, d1, lint, d2; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    s->ms = 230.0f * 230.0f;
}

static void ctl_step(State *s,
                     float vac,                                             //< vac[V]
                     float il,                                              //< iL[A]
                     float vbus,                                            //< Vbus[V]
                     float iled)                                            //< Iled[A]
{
    s->t += 1.0f / FS;

    float v = vac < 0.0f ? -vac : vac;
    s->ms += KMS * (v * v - s->ms);
    float ev = VREF - vbus;
    s->pint = clampf(s->pint + KIV / FS * ev, 0.0f, PMAX);
    s->iref = clampf(s->pint + KPV * ev, 0.0f, PMAX) / clampf(s->ms, 5000.0f, 1.0e5f) * v;  //= iref[A]
    float ei = s->iref - il;
    s->uint = clampf(s->uint + KII / FS * ei, -40.0f, 40.0f);
    s->d1 = clampf(1.0f - (v - KPI * ei - s->uint) / vbus, 0.0f, 0.97f);    //= d1

    float e = ILED * clampf(s->t / TSS, 0.0f, 1.0f) - iled;
    s->lint = clampf(s->lint + KIL / FS * e, 0.0f, 160.0f);
    s->d2 = clampf((s->lint + KPL * e) / vbus, 0.0f, 0.4f);                 //= d2
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "vac iL Vbus Iled Vo"; }   // 控制只用前 4 个，其余为了记录波形 / control uses the first 4; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.d1;             // 脉冲居中，周期开始时采到的就是平均电流 / centred, so the sample at the start is the average
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.d1;
    pwm->gate[1].on = 0.0;
    pwm->gate[1].off = s.d2;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.d1, "d1", ""),
    OHMSEEK_FLOAT(s.d2, "d2", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
