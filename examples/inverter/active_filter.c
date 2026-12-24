/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 单相并联有源滤波：整流桥负载的电流是方波，滤波器补上差额，让电网只看到正弦电流。
// Single-phase shunt active filter: a rectifier load draws a square-wave current; the filter supplies the difference so that the grid
// sees only a sine.
//
// 直接控制电网电流：给定是电网电压乘一个系数，系数由直流电容电压环给出，不需要算谐波。
// The grid current is controlled directly: its reference is the grid voltage times a gain set by the dc capacitor voltage loop, so no
// harmonic calculation is needed.

#define FS     40000.0f     // Hz
#define VREF   450.0f       // V
#define VMS    52900.0f     // 230^2
#define KP     12.0f        // 电流环 V/A，穿越约 2 kHz / current loop, about 2 kHz
#define KPV    40.0f        // 电压环 W/V，穿越约 7 Hz / voltage loop, about 7 Hz
#define KIV    500.0f       // W/(V s)
#define PMAX   4000.0f      // W

typedef struct { float pint, iref, m, da, db; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->pint = s->iref = s->m = 0.0f; s->da = s->db = 0.5f; }

static void ctl_step(State *s,
                     float vg,                                              //< Vg[V]
                     float ig,                                              //< ig[A]
                     float vdc)                                             //< Vdc[V]
{
    float ev = VREF - vdc;
    s->pint = clampf(s->pint + KIV / FS * ev, -PMAX, PMAX);
    s->iref = clampf(s->pint + KPV * ev, -PMAX, PMAX) / VMS * vg;           //= iref[A]
    // 电网电流偏大就让滤波器多送 / the filter pushes more when the grid current is too high
    s->m = clampf((vg + KP * (ig - s->iref)) / vdc, -0.98f, 0.98f);         //= m
    s->da = 0.5f + 0.5f * s->m;
    s->db = 0.5f - 0.5f * s->m;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vg ig Vdc iload iF"; }   // 控制只用前 3 个，其余为了记录波形 / control uses the first 3; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
