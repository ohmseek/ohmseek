/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三相单级光伏并网逆变器：锁相环 + dq 电流环 + 母线电压环 + 扰动观察法。
// Three-phase single-stage photovoltaic inverter: phase-locked loop, dq current loops, bus voltage loop, perturb and observe.
//
// 没有 Boost 级，光伏阵列直接接在母线上，所以挪母线电压给定就是挪光伏的工作点。三相功率恒定，母线上没有 100 Hz 纹波，电容可以小很多。
// There is no boost stage: the array sits on the bus, so moving the bus reference moves its operating point. Three-phase power is constant, so
// the bus has no 100 Hz ripple and needs far less capacitance.
//
// 锁相环：把电网电压投影到自己的 dq 轴，q 轴分量不为零就调整频率，直到为零。
// Phase-locked loop: project the grid voltage onto its own dq axes and adjust the frequency until the q component is zero.
#include <math.h>

#define FS     20000.0f     // Hz
#define PI_F   3.14159265f
#define W0     314.15927f   // rad/s
#define L_H    2.0e-3f      // H
#define TLOCK  0.04f        // 只锁相的时间 s / time for locking only
#define KPLL   180.0f       // 1/s，锁相环带宽约 30 Hz / PLL bandwidth about 30 Hz
#define KILL   8000.0f      // 1/s^2
#define KPI    12.5f        // V/A，电流环穿越约 1 kHz / current loop crosses over at about 1 kHz
#define KII    8000.0f      // V/(A s)
#define KPV    0.25f        // A/V，电压环穿越约 25 Hz 以上 / voltage loop, somewhat above 25 Hz
#define KIV    8.0f         // A/(V s)
#define IMAX   40.0f        // A
#define NMPPT  400          // 每 20 ms 挪一次 / one perturbation every 20 ms
#define VSTEP  4.0f         // V

typedef struct {
    float t, th, wi, f, id, iq, idref, vint, ud, uq, vref, dir, pold, sp, ppv, da, db, dc;
    int n, run;
} State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    s->vref = 700.0f;
    s->dir = -1.0f;
    s->da = s->db = s->dc = 0.5f;
}

static void mppt(State *s, float p)
{
    if (s->n >= NMPPT / 2) s->sp += p;                                      // 前一半等电压稳，后一半取平均 / settle first, then average
    if (++s->n < NMPPT) return;
    s->ppv = s->sp / (NMPPT / 2);                                           //= Ppv[W]
    if (s->ppv < s->pold) s->dir = -s->dir;
    s->pold = s->ppv;
    s->vref = clampf(s->vref + s->dir * VSTEP, 580.0f, 760.0f);             //= vref[V]
    s->sp = 0.0f;
    s->n = 0;
}

static void ctl_step(State *s,
                     float ea, float eb,                                    //< ea[V]
                     float ia, float ib,                                    //< ia[A]
                     float vpv, float ipv)                                  //< Vpv[V]
{
    // 锁相环 / phase-locked loop
    float c = cosf(s->th), n = sinf(s->th);
    float e_be = (ea + 2.0f * eb) * 0.57735027f, i_be = (ia + 2.0f * ib) * 0.57735027f;
    float ed = c * ea + n * e_be, eq = -n * ea + c * e_be;
    float x = eq / (sqrtf(ed * ed + eq * eq) + 1.0f);
    s->wi += KILL / FS * x;
    float w = W0 + s->wi + KPLL * x;
    s->f = w / (2.0f * PI_F);                                               //= f[Hz]

    s->id = c * ia + n * i_be;                                              //= id[A]
    s->iq = -n * ia + c * i_be;                                             //= iq[A]

    s->t += 1.0f / FS;
    s->run = s->t > TLOCK;
    if (s->run) {
        mppt(s, vpv * ipv);
        float ev = vpv - s->vref;                                           // 母线偏高就多送一点 / bus too high: send more
        s->vint = clampf(s->vint + KIV / FS * ev, 0.0f, IMAX);
        s->idref = clampf(s->vint + KPV * ev, 0.0f, IMAX);                  //= idref[A]

        float dd = s->idref - s->id, dq = -s->iq;
        s->ud += KII / FS * dd;
        s->uq += KII / FS * dq;
        float vd = ed + KPI * dd + s->ud - W0 * L_H * s->iq;                // 解耦项 w*L*i / decoupling term
        float vq = eq + KPI * dq + s->uq + W0 * L_H * s->id;

        // 新占空比作用在下个周期，中点离采样 1.5 拍，角度往前补 / the new duty acts 1.5 periods after sampling, so advance the angle
        float c1 = cosf(s->th + 1.5f * w / FS), n1 = sinf(s->th + 1.5f * w / FS);
        float a = (c1 * vd - n1 * vq) / vpv, be = (n1 * vd + c1 * vq) / vpv;
        float b = -0.5f * a + 0.8660254f * be, g = -a - b;
        float z = 0.5f - 0.5f * (fmaxf(a, fmaxf(b, g)) + fminf(a, fminf(b, g)));
        s->da = clampf(a + z, 0.0f, 1.0f);                                  //= da
        s->db = clampf(b + z, 0.0f, 1.0f);
        s->dc = clampf(g + z, 0.0f, 1.0f);
    }
    s->th += w / FS;
    if (s->th > PI_F) s->th -= 2.0f * PI_F;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb ia ib Vpv Ipv"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL CH CL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3], (float)in[4], (float)in[5]);
    pwm->freq = FS;
    pwm->off = !s.run;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);         // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
    ohmseek_leg(pwm, 4, 5, s.dc, 0.5 - 0.5 * (double)s.dc, 200e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.ppv, "Ppv", "W"),
    OHMSEEK_FLOAT(s.f, "f", "Hz"),
    OHMSEEK_FLOAT(s.id, "id", "A"),
    OHMSEEK_FLOAT(s.iq, "iq", "A"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
