/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 两端柔性直流输电：两个站用同一套 dq 电流环。左站按功率指令给有功电流，右站按直流电压给有功电流；无功电流给定都是 0。
// 直流侧多出来的能量由右站自动送走，所以两站之间不需要通信。
// Two-terminal HVDC link: both stations use the same dq current loops. The left station takes its active current from the power order and the
// right one from the dc voltage; both reactive references are 0. The right station removes whatever energy arrives on the dc side, so the
// stations need no communication.
//
// 电流正方向：从电网流进换流站。角度直接由采到的电网电压算出；实际工程要用锁相环。
// Current is positive from the grid into the station. The angle comes straight from the measured grid voltage; a real station needs a
// phase-locked loop.
#include <math.h>

#define FS     4000.0f      // Hz
#define L_H    40.0e-3f     // H
#define W0     314.15927f   // rad/s
#define VREF   200.0e3f     // 极间电压 V / pole-to-pole voltage
#define PREF   100.0e6f     // W
#define KPI    50.0f        // V/A，穿越约 200 Hz / about 200 Hz
#define KII    6000.0f      // V/(A s)
#define KPV    0.05f        // A/V，穿越约 25 Hz / about 25 Hz
#define KIV    1.5f         // A/(V s)
#define IMAX   1200.0f      // A

typedef struct { float id, iq, ud, uq, d[3]; } Station;
typedef struct { Station a, b; float t, pref, vint, p1, p2; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    for (int k = 0; k < 3; k++) s->a.d[k] = s->b.d[k] = 0.5f;
}

/* 电流环：d 轴对准电网电压，返回流进换流站的有功功率 / current loops with the d axis on the grid voltage; returns the active power into the station */
static float current_loop(Station *q, float idref, float e, float c, float n, float ia, float ib, float vdc)
{
    float al = ia, be = (ia + 2.0f * ib) * 0.57735027f;
    q->id = c * al + n * be;
    q->iq = -n * al + c * be;
    float dd = idref - q->id, dq = -q->iq;
    q->ud += KII / FS * dd;
    q->uq += KII / FS * dq;
    float vd = e - KPI * dd - q->ud + W0 * L_H * q->iq;                     // 解耦项 w*L*i / decoupling term
    float vq = -KPI * dq - q->uq - W0 * L_H * q->id;
    // 新占空比下个周期才生效，中点离采样 1.5 拍，把电网转过的角度补上 / the new duty acts 1.5 periods after sampling: add that angle
    float cr = 1.0f - 0.5f * (1.5f * W0 / FS) * (1.5f * W0 / FS), sr = 1.5f * W0 / FS;
    float c1 = c * cr - n * sr, n1 = n * cr + c * sr;
    float a = (c1 * vd - n1 * vq) / vdc, b = (n1 * vd + c1 * vq) / vdc;
    q->d[0] = clampf(0.5f + a, 0.0f, 1.0f);
    q->d[1] = clampf(0.5f - 0.5f * a + 0.8660254f * b, 0.0f, 1.0f);
    q->d[2] = clampf(0.5f - 0.5f * a - 0.8660254f * b, 0.0f, 1.0f);
    return 1.5f * e * q->id;
}

static void ctl_step(State *s,
                     float ea1, float eb1, float ia1, float ib1, float vdc1,    //< Vdc1[V]
                     float ea2, float eb2, float ia2, float ib2, float vdc2)    //< Vdc2[V]
{
    // 功率指令：0.05 s 起 50 ms 升到 +100 MW，0.3 s 起 100 ms 降到 -100 MW / power order: up to +100 MW within 50 ms from 0.05 s, down to -100 MW within 100 ms from 0.3 s
    s->t += 1.0f / FS;
    s->pref = PREF * (clampf((s->t - 0.05f) / 0.05f, 0.0f, 1.0f) - 2.0f * clampf((s->t - 0.3f) / 0.1f, 0.0f, 1.0f));

    float be = (ea1 + 2.0f * eb1) * 0.57735027f, e = sqrtf(ea1 * ea1 + be * be) + 1.0f;
    s->p1 = 1.0e-6f * current_loop(&s->a, clampf(s->pref / (1.5f * e), -IMAX, IMAX), e, ea1 / e, be / e, ia1, ib1, vdc1);   //= P1[MW]

    float ev = VREF - vdc2;
    s->vint = clampf(s->vint + KIV / FS * ev, -IMAX, IMAX);
    be = (ea2 + 2.0f * eb2) * 0.57735027f;
    e = sqrtf(ea2 * ea2 + be * be) + 1.0f;
    s->p2 = 1.0e-6f * current_loop(&s->b, clampf(s->vint + KPV * ev, -IMAX, IMAX), e, ea2 / e, be / e, ia2, ib2, vdc2);     //= P2[MW]
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea1 eb1 ia1 ib1 Vdc1 ea2 eb2 ia2 ib2 Vdc2 Idc"; }   // 控制只用前 10 个 / control uses the first 10
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH1 AL1 BH1 BL1 CH1 CL1 AH2 AL2 BH2 BL2 CH2 CL2"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4],
             (float)in[5], (float)in[6], (float)in[7], (float)in[8], (float)in[9]);
    pwm->freq = FS;
    for (int k = 0; k < 3; k++) {
        ohmseek_leg(pwm, 2 * k, 2 * k + 1, s.a.d[k], 0.5 - 0.5 * (double)s.a.d[k], 2e-6);           // 死区 2 µs / dead time
        ohmseek_leg(pwm, 6 + 2 * k, 7 + 2 * k, s.b.d[k], 0.5 - 0.5 * (double)s.b.d[k], 2e-6);
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.p1, "P1", "MW"),
    OHMSEEK_FLOAT(s.p2, "P2", "MW"),
    OHMSEEK_FLOAT(s.a.id, "id1", "A"),
    OHMSEEK_FLOAT(s.b.id, "id2", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
