/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 两级光伏并网逆变器。前级 Boost：扰动观察法每 20 ms 挪一次光伏电压给定，电压环 + 电感电流环跟踪它。
// 后级全桥：母线能量环决定送进电网的功率，比例谐振（PR）电流环让电流和电网电压同相。
// Two-stage photovoltaic inverter. Boost stage: perturb and observe moves the string-voltage reference every 20 ms; a voltage loop and an
// inductor-current loop follow it. Full bridge: a bus-energy loop sets the power sent to the grid and a proportional-resonant (PR)
// current loop keeps the current in phase with the grid voltage.
//
// 母线上有 100 Hz 纹波，所以母线电压和光伏功率都取半个工频周期的平均值。
// The bus carries a 100 Hz ripple, so the bus voltage and the string power are averaged over half a line cycle.

#define FS     20000.0f     // Hz
#define NHALF  200          // 半个工频周期的拍数 / samples per half line cycle
#define W0     314.15927f   // rad/s
#define VBUS   400.0f       // V
#define CBUS   1000e-6f     // F
#define VMS    52900.0f     // 230^2
#define VSTEP  4.0f         // 每次扰动 V / perturbation

typedef struct {
    float vref, dir, pold, ppv, sp, svb, xi, xe, pg, iref, x1, x2, d5, da, db;
    int n, half;
} State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    s->vref = 345.0f; s->dir = -1.0f; s->da = s->db = 0.5f;
}

static void half_cycle(State *s)
{
    s->ppv = s->sp / NHALF;
    // 能量差 0.5*C*(V^2 - Vref^2) 分几个半周期送走 / remove the excess bus energy over a few half cycles
    float vb = s->svb / NHALF, e = 0.5f * CBUS * (vb * vb - VBUS * VBUS) * FS / NHALF;
    s->xe += 0.05f * e;
    s->pg = clampf(s->ppv + 0.3f * e + s->xe, 0.0f, 4000.0f);
    s->sp = s->svb = 0.0f;
    if (++s->half & 1) return;                                              // 挪完后先等半个周期再比较功率 / let the voltage settle first
    if (s->ppv < s->pold) s->dir = -s->dir;
    s->pold = s->ppv;
    s->vref = clampf(s->vref + s->dir * VSTEP, 200.0f, 380.0f);
}

static void ctl_step(State *s,
                     float vpv,                                             //< Vpv[V]
                     float ipv,                                             //< Ipv[A]
                     float il,                                              //< iL[A]
                     float vbus,                                            //< Vbus[V]
                     float vg,                                              //< Vg[V]
                     float ig)                                              //< ig[A]
{
    s->sp += vpv * ipv;
    s->svb += vbus;
    if (++s->n >= NHALF) { s->n = 0; half_cycle(s); }

    float e = vpv - s->vref;                                                //= vref[V]
    s->xi = clampf(s->xi + 100.0f * e / FS, 0.0f, 15.0f);
    float ilref = clampf(0.4f * e + s->xi, 0.0f, 15.0f);
    s->d5 = clampf(1.0f - (vpv - 15.0f * (ilref - il)) / vbus, 0.0f, 0.9f);

    s->iref = s->pg / VMS * vg;
    float ei = s->iref - ig;
    s->x1 += (4000.0f * ei - W0 * s->x2) / FS;                              // 谐振器 KR*s/(s^2+w0^2) / resonator
    s->x2 += W0 * s->x1 / FS;
    float m = clampf((vg + 12.0f * ei + s->x1) / vbus, -0.98f, 0.98f);
    s->da = 0.5f + 0.5f * m;
    s->db = 0.5f - 0.5f * m;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vpv Ipv iL Vbus Vg ig"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GB AH AL BH BL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4], (float)in[5]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.d5;
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.d5;
    ohmseek_leg(pwm, 1, 2, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);         // 死区 200 ns / dead time
    ohmseek_leg(pwm, 3, 4, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.ppv, "Ppv", "W"),
    OHMSEEK_FLOAT(s.pg, "Pg", "W"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
