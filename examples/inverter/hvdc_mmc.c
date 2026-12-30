/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// MMC 两端直流输电。每站三层控制：dq 电流环决定交流电压；环流抑制让三相桥臂平分直流电流；均压让每个单元的电容电压一样高。
// 左站按功率指令给有功电流，右站稳直流电压，两站之间不需要通信。
// Two-terminal HVDC link with MMCs. Each station has three layers: dq current loops set the ac voltage, circulating-current control makes the
// three legs share the dc current, and balancing keeps the cell capacitors at the same voltage. The left station follows the power order and
// the right one holds the dc voltage; they need no communication.
//
// 直流侧没有电容可量，直流电压由单元电容电压之和算出：每相 4 个单元，总有一半插入，所以 Vdc = 每相 4 个之和的一半。
// There is no dc capacitor to measure, so the dc voltage follows from the cells: half of the four cells of a leg are inserted at any time, hence
// Vdc is half their sum.
//
// 电流正方向：交流从电网流进换流站，桥臂从正极流向负极。
// Positive currents: from the grid into the station, and from the positive to the negative pole in the arms.
#include <math.h>

#define FS     4000.0f      // 每只管子的开关频率 Hz；一相四个单元的载波各错开 1/4 周期 / per switch; the four carriers of a leg are a quarter period apart
#define L_H    65.0e-3f     // 进线电感加半个桥臂电感 H / grid inductance plus half an arm inductance
#define W0     314.15927f   // rad/s
#define VREF   200.0e3f     // 极间电压 V / pole-to-pole voltage
#define PREF   100.0e6f     // W
#define KPI    60.0f        // V/A，穿越约 150 Hz / about 150 Hz
#define KII    5000.0f      // V/(A s)
#define KPV    0.08f        // A/V，穿越约 20 Hz；加到 0.12 以上，功率反转后两站之间会来回振荡 / about 20 Hz; above 0.12 the two stations swing against the line after the power reversal
#define KIV    4.0f         // A/(V s)
#define KC     40.0f        // 环流抑制 V/A / circulating-current damping
#define KB     1.0e-5f      // 均压 1/V / cell balancing
#define IMAX   1200.0f      // A

typedef struct { float id, iq, ud, uq, vdc, p, d[12]; } Station;            // d：各单元插入的占空比 / inserted fraction of each cell
typedef struct { Station a, b; float t, pref, vint; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    for (int k = 0; k < 12; k++) s->a.d[k] = s->b.d[k] = 0.5f;
    s->a.vdc = s->b.vdc = VREF;
}

/* 一个桥臂两个单元：桥臂电流在充电，就让电压低的多插入一会儿 / two cells of an arm: while the arm current charges them, insert the lower one longer */
static void arm(float *d, float x, const float *vc, float i)
{
    float k = clampf((i >= 0.0f ? KB : -KB) * 0.5f * (vc[1] - vc[0]), -0.05f, 0.05f);
    d[0] = clampf(x + k, 0.0f, 1.0f);
    d[1] = clampf(x - k, 0.0f, 1.0f);
}

// m[] = ea eb ia ib，然后每相上、下臂电流，再是每相 4 个单元电压 / then upper and lower arm current of each phase, then four cell voltages per phase
static void station(Station *q, float idref, const float *m)
{
    const float *i = m + 4, *vc = m + 10;
    float be = (m[0] + 2.0f * m[1]) * 0.57735027f, e = sqrtf(m[0] * m[0] + be * be) + 1.0f, c = m[0] / e, n = be / e;
    float ib = (m[2] + 2.0f * m[3]) * 0.57735027f;
    q->id = c * m[2] + n * ib;
    q->iq = -n * m[2] + c * ib;
    q->p = 1.5e-6f * e * q->id;

    float dd = idref - q->id, dq = -q->iq;
    q->ud += KII / FS * dd;
    q->uq += KII / FS * dq;
    float vd = e - KPI * dd - q->ud + W0 * L_H * q->iq;                     // 解耦项 w*L*i / decoupling term
    float vq = -KPI * dq - q->uq - W0 * L_H * q->id;
    // 新占空比下个周期才生效，中点离采样 1.5 拍，把电网转过的角度补上 / the new duty acts 1.5 periods after sampling: add that angle
    float sr = 1.5f * W0 / FS, cr = 1.0f - 0.5f * sr * sr, c1 = c * cr - n * sr, n1 = n * cr + c * sr;
    float a = c1 * vd - n1 * vq, b = n1 * vd + c1 * vq;
    float v[3] = { a, -0.5f * a + 0.8660254f * b, -0.5f * a - 0.8660254f * b };

    float icm = (i[0] + i[1] + i[2] + i[3] + i[4] + i[5]) / 6.0f;           // 每相该分到的直流电流 / dc current per leg
    for (int k = 0; k < 3; k++) {
        float z = KC * (0.5f * (i[2 * k] + i[2 * k + 1]) - icm);            // 环流偏大就多插入一点电压顶回去 / insert more voltage against excess circulating current
        arm(&q->d[4 * k], 0.5f + (0.5f * z - v[k]) / q->vdc, &vc[4 * k], i[2 * k]);
        arm(&q->d[4 * k + 2], 0.5f + (0.5f * z + v[k]) / q->vdc, &vc[4 * k + 2], i[2 * k + 1]);
    }
}

static float vdc_of(const float *m)
{
    float s = 0.0f;
    for (int k = 10; k < 22; k++) s += m[k];
    return s / 6.0f;
}

static void ctl_step(State *s, const float *m1, const float *m2)
{
    s->a.vdc = vdc_of(m1);                                                  //= Vdc1[V]
    s->b.vdc = vdc_of(m2);                                                  //= Vdc2[V]
    // 功率指令：0.01 s 起 30 ms 升到 +100 MW，0.1 s 起 60 ms 降到 -100 MW / power order: up to +100 MW within 30 ms from 0.01 s, down to -100 MW within 60 ms from 0.1 s
    s->t += 1.0f / FS;
    s->pref = PREF * (clampf((s->t - 0.01f) / 0.03f, 0.0f, 1.0f) - 2.0f * clampf((s->t - 0.1f) / 0.06f, 0.0f, 1.0f));
    float be = (m1[0] + 2.0f * m1[1]) * 0.57735027f, e = sqrtf(m1[0] * m1[0] + be * be) + 1.0f;
    station(&s->a, clampf(s->pref / (1.5f * e), -IMAX, IMAX), m1);

    float ev = VREF - s->b.vdc;
    s->vint = clampf(s->vint + KIV / FS * ev, -IMAX, IMAX);
    station(&s->b, clampf(s->vint + KPV * ev, -IMAX, IMAX), m2);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void)
{
    return "ea1 eb1 ia1 ib1 iua1 ila1 iub1 ilb1 iuc1 ilc1 VcA11 "
           "VcA21 VcA31 VcA41 VcB11 VcB21 VcB31 VcB41 VcC11 VcC21 VcC31 VcC41 "
           "ea2 eb2 ia2 ib2 iua2 ila2 iub2 ilb2 iuc2 ilc2 VcA12 "
           "VcA22 VcA32 VcA42 VcB12 VcB22 VcB32 VcB42 VcC12 VcC22 VcC32 VcC42 "
           "Idc";   // 每站 22 个，最后的 Idc 只为记录波形 / 22 per station; Idc at the end is only recorded
}
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void)
{
    return "GA11H GA11L GA21H GA21L GA31H GA31L GA41H GA41L GB11H GB11L GB21H "
           "GB21L GB31H GB31L GB41H GB41L GC11H GC11L GC21H GC21L GC31H GC31L "
           "GC41H GC41L GA12H GA12L GA22H GA22L GA32H GA32L GA42H GA42L GB12H "
           "GB12L GB22H GB22L GB32H GB32L GB42H GB42L GC12H GC12L GC22H GC22L "
           "GC32H GC32L GC42H GC42L";
}
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    static const double c[4] = { 0.25, 0.75, 0.5, 0.0 };   // 各单元脉冲的中心，占周期的比例 / pulse centre of each cell, as a fraction of the period
    float m[44];
    for (int k = 0; k < 44; k++) m[k] = (float)in[k];
    ctl_step(&s, m, m + 22);
    pwm->freq = FS;
    for (int k = 0; k < 24; k++) {
        double d = (double)(k < 12 ? s.a.d[k] : s.b.d[k - 12]), p = c[k % 4] - 0.5 * d;
        ohmseek_leg(pwm, 2 * k, 2 * k + 1, d, p < 0.0 ? p + 1.0 : p, 0.0);   // 理想开关，不留死区 / ideal switches, no dead time
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.a.p, "P1", "MW"),
    OHMSEEK_FLOAT(s.b.p, "P2", "MW"),
    OHMSEEK_FLOAT(s.a.vdc, "Vdc1", "V"),
    OHMSEEK_FLOAT(s.b.vdc, "Vdc2", "V"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
