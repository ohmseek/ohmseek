/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 静止无功发生器（STATCOM）：三相桥只和电网交换无功，直流侧只有一只电容。
// Static synchronous compensator (STATCOM): a three-phase bridge that exchanges only reactive power; the dc side is just a capacitor.
//
// d 轴对准电网电压：iq 是无功给定，id 由直流电压环给出，只补损耗。角度直接由采到的三相电压算出；实际电网要用锁相环。
// The d axis is aligned with the grid voltage: iq is the reactive reference and id comes from the dc voltage loop, covering only the
// losses. The angle comes straight from the measured voltages; a real grid needs a phase-locked loop.
#include <math.h>

#define FS     20000.0f     // Hz
#define VREF   750.0f       // V
#define QREF   10000.0f     // 无功 var / reactive power
#define T_REV  0.1f         // 到这一刻无功反向 s / the reactive power reverses at this time
#define L_H    2.0e-3f      // H
#define W0     314.15927f   // rad/s
#define KPI    12.5f        // V/A，穿越约 1 kHz / about 1 kHz
#define KII    8000.0f      // V/(A s)
#define KPV    0.18f        // A/V，穿越约 20 Hz / about 20 Hz
#define KIV    5.0f         // A/(V s)
#define IMAX   20.0f        // A

typedef struct { float t, id, iq, idref, iqref, vint, ud, uq, da, db, dc; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    s->t = s->id = s->iq = s->idref = s->iqref = s->vint = s->ud = s->uq = 0.0f;
    s->da = s->db = s->dc = 0.5f;
}

static void ctl_step(State *s,
                     float ea, float eb,                                    //< ea[V]
                     float ia, float ib,                                    //< ia[A]
                     float vdc)                                             //< Vdc[V]
{
    // Clarke 变换，幅值不变 / Clarke transform, amplitude invariant
    float e_al = ea, e_be = (ea + 2.0f * eb) * 0.57735027f;
    float i_al = ia, i_be = (ia + 2.0f * ib) * 0.57735027f;
    float e = sqrtf(e_al * e_al + e_be * e_be) + 1.0e-3f;
    float c = e_al / e, n = e_be / e;
    s->id = c * i_al + n * i_be;                                            //= id[A]
    s->iq = -n * i_al + c * i_be;                                           //= iq[A]

    float ev = VREF - vdc;
    s->vint = clampf(s->vint + KIV / FS * ev, -IMAX, IMAX);
    s->idref = clampf(s->vint + KPV * ev, -IMAX, IMAX);                     //= idref[A]
    s->t += 1.0f / FS;
    s->iqref = (s->t < T_REV ? QREF : -QREF) / (1.5f * e);                  //= iqref[A]

    float dd = s->idref - s->id, dq = s->iqref - s->iq;
    s->ud += KII / FS * dd;
    s->uq += KII / FS * dq;
    float vd = e - KPI * dd - s->ud + W0 * L_H * s->iq;                     // 解耦项 w*L*i / decoupling term
    float vq = -KPI * dq - s->uq - W0 * L_H * s->id;

    float a = (c * vd - n * vq) / vdc, be = (n * vd + c * vq) / vdc;
    float b = -0.5f * a + 0.8660254f * be, g = -a - b;
    float hi = fmaxf(a, fmaxf(b, g)), lo = fminf(a, fminf(b, g));
    float z = 0.5f - 0.5f * (hi + lo);
    s->da = clampf(a + z, 0.0f, 1.0f);                                      //= da
    s->db = clampf(b + z, 0.0f, 1.0f);
    s->dc = clampf(g + z, 0.0f, 1.0f);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb ia ib Vdc"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL CH CL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
    ohmseek_leg(pwm, 4, 5, s.dc, 0.5 - 0.5 * (double)s.dc, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.idref, "idref", "A"),
    OHMSEEK_FLOAT(s.iqref, "iqref", "A"),
    OHMSEEK_FLOAT(s.id, "id", "A"),
    OHMSEEK_FLOAT(s.iq, "iq", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
