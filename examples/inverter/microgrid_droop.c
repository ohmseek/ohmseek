/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 下垂控制：每台只看自己的输出电压和电流。有功越大频率越低，无功越大电压越低；稳态时整个微网只有一个频率，
// 所以各台的有功自动按额定功率分配。
// Droop control: each inverter uses only its own output voltage and current. More active power lowers its frequency and more reactive
// power lowers its voltage. In steady state the whole grid has a single frequency, so active power splits in proportion to the ratings.
#include <math.h>

#define FS     20000.0f     // Hz
#define NCYC   400          // 一个工频周期的拍数 / samples per line cycle
#define VDC    400.0f       // V，每半边母线 / each half of the bus
#define F0     50.0f        // Hz
#define VPK    325.27f      // V
#define DF     0.5f         // 满载时频率降多少 Hz / frequency drop at rated power
#define DV     0.05f        // 额定无功时电压降多少（标幺）/ voltage drop at rated reactive power, per unit

typedef struct {
    float prated;
    float th, duty, p, q, f, v;
    float bp[NCYC], bq[NCYC], bv[NCYC / 4], sp, sq;
    int n;
} Inv;

static void inv_init(Inv *s, float prated)
{
    static const Inv z = { 0 };
    *s = z;
    s->prated = prated; s->duty = 0.5f; s->f = F0; s->v = VPK;
}

static void inv_step(Inv *s, float vo, float io)
{
    // 有功 = 电压乘电流的一周期平均；无功用迟四分之一周期的电压来乘
    // active power: one-cycle mean of voltage times current; reactive power uses the voltage a quarter cycle earlier
    int k = s->n % NCYC, j = s->n % (NCYC / 4);
    float pi = vo * io, qi = s->bv[j] * io;
    s->bv[j] = vo;
    s->sp += pi - s->bp[k]; s->bp[k] = pi;
    s->sq += qi - s->bq[k]; s->bq[k] = qi;
    if (++s->n >= NCYC) s->n = 0;
    s->p = s->sp / NCYC;
    s->q = s->sq / NCYC;

    s->f = F0 - DF * s->p / s->prated;
    s->v = VPK * (1.0f - DV * s->q / s->prated);
    s->th += 6.2831853f * s->f / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->duty = 0.5f + 0.5f * s->v / VDC * sinf(s->th);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static Inv a, b;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo1 io1 Vo2 io2 Vbus iload"; }   // 控制只用前 4 个，其余为了记录波形 / control uses the first 4; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G1 G2 G3 G4"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { inv_init(&a, 4000.0f); inv_init(&b, 2000.0f); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    inv_step(&a, (float)in[0], (float)in[1]);
    inv_step(&b, (float)in[2], (float)in[3]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, a.duty, 0.5 - 0.5 * (double)a.duty, 200e-9);     // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, b.duty, 0.5 - 0.5 * (double)b.duty, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(a.p, "P1", "W"),
    OHMSEEK_FLOAT(b.p, "P2", "W"),
    OHMSEEK_FLOAT(a.f, "f1", "Hz"),
    OHMSEEK_FLOAT(b.f, "f2", "Hz"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
