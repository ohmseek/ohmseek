/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 单相并网逆变器的电流控制：比例 + 谐振（PR）。谐振项在 50 Hz 增益极高，所以工频上没有稳态误差。
// Current control of a single-phase grid-tied inverter: proportional + resonant (PR). The resonant term has very high gain at 50 Hz,
// so there is no steady-state error at the line frequency.
//
// 电流给定直接用电网电压的波形乘一个系数，功率因数为 1。实际电网电压有畸变，要用锁相环生成给定。
// The current reference is the grid voltage times a constant, for unity power factor. A real, distorted grid needs a phase-locked loop.

#define FS     20000.0f     // Hz
#define W0     314.15927f   // rad/s
#define P_REF  2000.0f      // 送进电网的功率 W / power into the grid
#define VMS    52900.0f     // 230^2
#define KP     12.0f        // V/A，穿越约 1 kHz / about 1 kHz crossover
#define KR     4000.0f      // V/(A s)

typedef struct { float iref, x1, x2, duty_a, duty_b, m; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->iref = s->x1 = s->x2 = s->m = 0.0f; s->duty_a = s->duty_b = 0.5f; }

static void ctl_step(State *s,
                     float vdc,                                             //< Vdc[V]
                     float vg,                                              //< Vg[V]
                     float ig)                                              //< iL[A]
{
    s->iref = P_REF / VMS * vg;                                             //= iref[A]
    float e = s->iref - ig;
    // 谐振器 KR*s/(s^2+w0^2)，先算 x1 再算 x2 才稳定 / resonator; updating x1 before x2 keeps it stable
    s->x1 += (KR * e - W0 * s->x2) / FS;
    s->x2 += W0 * s->x1 / FS;
    s->m = clampf((vg + KP * e + s->x1) / vdc, -0.98f, 0.98f);              //= m
    s->duty_a = 0.5f + 0.5f * s->m;
    s->duty_b = 0.5f - 0.5f * s->m;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vdc Vg iL"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty_a, 0.5 - 0.5 * (double)s.duty_a, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.duty_b, 0.5 - 0.5 * (double)s.duty_b, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
