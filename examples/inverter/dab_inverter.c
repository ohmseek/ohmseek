/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 单级隔离逆变的控制。d 是移相占半个周期的比例，传到电网的电流 = IMAX * 4 * d * (1 - d)，跟电网电压无关。
// 按这个式子从电流指令直接反解出 d，再加一个很慢的积分修掉死区和压降的影响。
// 交流侧的双向开关由两只管子背靠背组成。电网电压为正时 UB、LB 一直开，UA、LA 就是普通半桥；为负时反过来。这样换管永远有体二极管接着电流。
// Control of a single-stage isolated inverter. d is the phase shift as a fraction of half a period; the current into the grid is IMAX * 4 * d * (1 - d), independent of
// the grid voltage. The control solves this for d and adds a slow integrator that removes the effect of dead time and voltage drops.
// Each bidirectional switch is two MOSFETs back to back. While the grid is positive, UB and LB stay on and UA and LA form an ordinary half bridge; while it is negative
// the roles are exchanged. A body diode is then always ready to take the current during commutation.
#include <math.h>

#define FS     100000.0f    // Hz
#define P_REF  3300.0f      // W
#define VMS    52900.0f     // 230^2
#define N      2.0f         // 变比 / turns ratio
#define LK     20.0e-6f     // 原边一侧的漏感 H / leakage inductance on the primary side
#define KI     60.0f        // 1/s
#define DEAD   100.0e-9     // s

typedef struct { float iref, z, d, comp; int pos; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->iref = s->z = s->d = s->comp = 0.0f; s->pos = 1; }

static void ctl_step(State *s,
                     float vg,                                              //< Vg[V]
                     float ig,                                              //< ig[A]
                     float vdc)                                             //< Vdc[V]
{
    s->pos = vg >= 0.0f;
    s->iref = P_REF / VMS * vg;                                             //= iref[A]
    float i = s->pos ? s->iref : -s->iref, y = s->pos ? ig : -ig;
    s->z = clampf(s->z + KI / FS * (i - y), -5.0f, 5.0f);
    float imax = vdc * N / (16.0f * FS * LK);                               // d = 0.5 时的电流 A / current at d = 0.5
    float r = clampf((i + s->z * i / 20.0f) / imax, 0.0f, 0.95f);
    s->d = 0.5f * (1.0f - sqrtf(1.0f - r));                                 //= d
    // 电网电压低的时候，交流侧换管时电流方向不对，要等死区过完才换得过来，等于多移了一个死区，这里减掉
    // While the grid voltage is low the ac side switches hard: its voltage changes only after the dead time, which adds one dead time to the phase shift. Remove it here.
    s->comp = 0.5f * (s->pos ? vg : -vg) < vdc / N * (1.0f - 2.0f * s->d) ? (float)DEAD * FS : 0.0f;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vg ig Vdc"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "PA PB UA UB LA LB"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, 0.5, 0.0, DEAD);
    int k = s.pos ? 0 : 1;                                                  // 0: UA、LA 开关；1: UB、LB 开关 / which pair switches
    // 电网电压为负时上面那只双向开关给变压器的是负电压，所以错开半个周期 / with a negative grid the upper switch applies a negative voltage, hence the half-period shift
    ohmseek_leg(pwm, 2 + k, 4 + k, 0.5, 0.5 * (double)s.d - (double)s.comp + (s.pos ? 0.0 : 0.5), DEAD);
    pwm->gate[3 - k].on = pwm->gate[5 - k].on = 0.0;
    pwm->gate[3 - k].off = pwm->gate[5 - k].off = 1.0;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.d, "d", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
