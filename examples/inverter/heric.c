/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// HERIC 逆变器的调制和并网电流环。正半周 Q1、Q4 一起斩波，旁路管 Q6 一直开着；Q1、Q4 关断后电流经 Q6 和 Q5 的体二极管续流，
// 这时四只桥臂管全关，直流侧和电网断开。负半周对称。旁路管半个工频周期才换一次，几乎没有开关损耗。
// Modulation and grid-current control of a HERIC inverter. In the positive half cycle Q1 and Q4 chop together while the bypass switch Q6 stays on. When Q1 and Q4
// turn off, the current freewheels through Q6 and the body diode of Q5. All four bridge switches are then off, which separates the dc side from the grid.
// The negative half cycle is the mirror image. The bypass switches change only once per half line cycle and have almost no switching loss.

#define FS     20000.0f     // Hz
#define W0     314.15927f   // rad/s
#define P_REF  3000.0f      // 送进电网的功率 W / power into the grid
#define VMS    52900.0f     // 230^2
#define KP     10.0f        // V/A，穿越约 0.8 kHz / about 0.8 kHz crossover
#define KR     3000.0f      // V/(A s)

typedef struct { float iref, x1, x2, m; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->iref = s->x1 = s->x2 = s->m = 0.0f; }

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
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vdc Vg iL Vcm"; }   // 控制用前 3 个，Vcm 只为记录 / the control uses the first 3; Vcm is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GP GN BP BN"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    int pos = s.m >= 0.0f;
    double d = pos ? s.m : -s.m;                                            // 脉冲居中 / centred pulse
    pwm->gate[0].on = pwm->gate[1].on = 0.5 - 0.5 * d;
    pwm->gate[0].off = pos ? 0.5 + 0.5 * d : pwm->gate[0].on;
    pwm->gate[1].off = pos ? pwm->gate[1].on : 0.5 + 0.5 * d;
    pwm->gate[2].on = pwm->gate[3].on = 0.0;
    pwm->gate[2].off = pos ? 1.0 : 0.0;
    pwm->gate[3].off = pos ? 0.0 : 1.0;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
