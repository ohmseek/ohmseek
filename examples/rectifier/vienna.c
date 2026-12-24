/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 维也纳整流器：三相三电平，每相一只双向开关接到母线中点，只能单向送功率。
// Vienna rectifier: three-phase three-level, one bidirectional switch per phase to the bus midpoint; power flows one way only.
//
// 开关导通时该相接中点；关断时电流的方向决定接正母线还是负母线。所以占空比按参考电压的绝对值算。
// With its switch on, a phase sits at the midpoint; with it off, the current direction selects the positive or negative rail, so the
// duty cycle follows from the magnitude of the reference voltage.
#include <math.h>

#define FS     40000.0f     // Hz
#define VREF   800.0f       // V
#define L_H    1.0e-3f      // H
#define W0     314.15927f   // rad/s
#define KPI    12.5f        // V/A，穿越约 2 kHz / about 2 kHz
#define KII    16000.0f     // V/(A s)
#define KPV    0.2f         // A/V，穿越约 20 Hz / about 20 Hz
#define KIV    5.0f         // A/(V s)
#define KBAL   0.5f         // 中点平衡 V/V / midpoint balance
#define IMAX   40.0f        // A

typedef struct { float id, iq, idref, vint, ud, uq, da, db, dc; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    s->id = s->iq = s->idref = s->vint = s->ud = s->uq = 0.0f;
    s->da = s->db = s->dc = 0.0f;
}

// 一相的占空比：e 是这一相的电网电压，v 是要这一相输出的电压（对中点），vh 是半母线
// duty cycle of one phase: e = its grid voltage, v = wanted phase voltage (to the midpoint), vh = half the bus
static float duty(float e, float v, float vh) { return clampf(1.0f - (e < 0.0f ? -v : v) / vh, 0.0f, 1.0f); }

static void ctl_step(State *s,
                     float ea, float eb,                                    //< ea[V]
                     float ia, float ib,                                    //< ia[A]
                     float vc1, float vc2)                                  //< Vc1[V]
{
    // Clarke 变换，幅值不变 / Clarke transform, amplitude invariant
    float e_al = ea, e_be = (ea + 2.0f * eb) * 0.57735027f;
    float i_al = ia, i_be = (ia + 2.0f * ib) * 0.57735027f;
    float e = sqrtf(e_al * e_al + e_be * e_be) + 1.0e-3f;
    float c = e_al / e, n = e_be / e;
    s->id = c * i_al + n * i_be;                                            //= id[A]
    s->iq = -n * i_al + c * i_be;                                           //= iq[A]

    float ev = VREF - vc1 - vc2;
    s->vint = clampf(s->vint + KIV / FS * ev, 0.0f, IMAX);
    s->idref = clampf(s->vint + KPV * ev, 0.0f, IMAX);                      //= idref[A]

    float dd = s->idref - s->id, dq = -s->iq;
    s->ud += KII / FS * dd;
    s->uq += KII / FS * dq;
    float vd = e - KPI * dd - s->ud + W0 * L_H * s->iq;                     // 解耦项 w*L*i / decoupling term
    float vq = -KPI * dq - s->uq - W0 * L_H * s->id;

    float z = clampf(KBAL * (vc2 - vc1), -10.0f, 10.0f);                    // 零序，把中点拉回中间 / zero sequence, recentres the midpoint
    float a = c * vd - n * vq, be = n * vd + c * vq;
    float b = -0.5f * a + 0.8660254f * be, g = -a - b;
    float vh = 0.5f * (vc1 + vc2);
    s->da = duty(ea, a + z, vh);                                            //= da
    s->db = duty(eb, b + z, vh);
    s->dc = duty(-ea - eb, g + z, vh);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb ia ib Vc1 Vc2 Vdc"; }   // 控制只用前 6 个，其余为了记录波形 / control uses the first 6; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GA GB GC"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4], (float)in[5]);
    pwm->freq = FS;
    const float d[3] = { s.da, s.db, s.dc };
    for (int k = 0; k < 3; k++) {                       // 脉冲居中 / centred pulses
        pwm->gate[k].on = 0.5 - 0.5 * (double)d[k];
        pwm->gate[k].off = 0.5 + 0.5 * (double)d[k];
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.idref, "idref", "A"),
    OHMSEEK_FLOAT(s.id, "id", "A"),
    OHMSEEK_FLOAT(s.iq, "iq", "A"),
    OHMSEEK_FLOAT(s.da, "da", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
