/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 车载充电机的控制：前级是母线电压环套电感电流环，后级是电池电流环，两级各管各的，中间只隔着母线电容。
// Control of an on-board charger: the front end has a bus-voltage loop around an inductor-current loop, the isolated stage has a battery-current loop.
// The two stages work independently, separated only by the bus capacitor.
#include <math.h>

#define FS     100000.0f    // Hz
#define VBUS   400.0f       // V
#define VPK    325.27f      // V
#define IBAT   18.0f        // 充电电流 A / charging current
#define KPI    5.0f         // V/A，穿越约 4 kHz / about 4 kHz crossover
#define KII    15000.0f     // V/(A s)
#define KPV    0.1f         // A/V
#define KIV    1.0f         // A/(V s)
#define I0     39.0f        // 网侧电流幅值的起点 A / initial amplitude of the grid current
#define LK     20.0e-6f     // H
#define KIB    100.0f       // 1/s
#define VZ     8.0f         // 过零附近这么多伏以内不发脉冲 V / no pulses this close to the zero crossing
#define DEAD   100.0e-9     // s

typedef struct { float vf, vint, iref, iint, duty, ib, bint, d; int run, pos; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { State o = {0}; *s = o; s->vf = VBUS; s->vint = I0; }

// 前级：图腾柱 PFC / front end: totem-pole PFC
static void pfc_step(State *s,
                     float vac,                                             //< Vac[V]
                     float il,                                              //< iL[A]
                     float vbus)                                            //< Vbus[V]
{
    s->vf += 6.2831853f * 15.0f / FS * (vbus - s->vf);                      // 滤掉 100 Hz 纹波，否则电流会失真 / removes the 100 Hz ripple, which would distort the current
    float ev = VBUS - s->vf;
    s->vint = clampf(s->vint + KIV / FS * ev, 0.0f, 60.0f);
    s->iref = clampf(s->vint + KPV * ev, 0.0f, 60.0f) * vac / VPK;          //= iref[A]
    s->pos = vac > 0.0f;
    s->run = vac > VZ || vac < -VZ;
    if (!s->run) { s->iint = 0.0f; return; }
    float e = s->iref - il;
    s->iint = clampf(s->iint + KII / FS * e, -30.0f, 30.0f);
    float d = (vac - KPI * e - s->iint) / vbus;                             // Q1 的占空比 / duty of Q1
    s->duty = clampf(s->pos ? d : d + 1.0f, 0.0f, 1.0f);                    //= duty
}

// 后级：移相 d 占半个周期的比例，电池电流 = Vbus * d * (1 - d) / (2 * FS * LK)，反解出 d
// Isolated stage: with d as a fraction of half a period, battery current = Vbus * d * (1 - d) / (2 * FS * LK); solve for d
static void dab_step(State *s,
                     float vbus,                                            //< Vbus[V]
                     float ibat)                                            //< Ibat[A]
{
    s->ib = clampf(s->ib + 50000.0f / FS, 0.0f, IBAT);                       // 充电电流缓升 / the charging current ramps up
    s->bint = clampf(s->bint + KIB / FS * (s->ib - ibat), -5.0f, 5.0f);
    float r = clampf((s->ib + s->bint) * 8.0f * FS * LK / vbus, 0.0f, 0.95f);
    s->d = 0.5f * (1.0f - sqrtf(1.0f - r));                                 //= d
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vac iL Vbus Ibat Vb"; }   // Vb 只为记录 / Vb is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS SH SL PA PB SA SB"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    static const ohmseek_pulse off = { 0.0, 0.0 }, on = { 0.0, 1.0 };
    pfc_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    dab_step(&s, (float)in[2], (float)in[3]);
    pwm->freq = FS;
    if (s.run) ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, DEAD);
    else pwm->gate[0] = pwm->gate[1] = off;
    pwm->gate[2] = s.run && !s.pos ? on : off;
    pwm->gate[3] = s.run && s.pos ? on : off;
    ohmseek_leg(pwm, 4, 5, 0.5, 0.0, DEAD);
    ohmseek_leg(pwm, 6, 7, 0.5, 0.5 * (double)s.d, DEAD);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
    OHMSEEK_FLOAT(s.ib, "ibref", "A"),
    OHMSEEK_FLOAT(s.d, "d", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
