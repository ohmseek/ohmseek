/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 遮挡下的最大功率跟踪：先让组串电压给定从 105 V 往下一格一格扫到 30 V，记住功率最大的那一格；再跳过去，用小步扰动观察跟踪。
// 内层是电压环加电感电流环。
// Maximum power point tracking under shading: the string-voltage reference first steps down from 105 V to 30 V and the best step is
// remembered; the controller then jumps there and tracks it with small perturb-and-observe steps. A voltage loop and an
// inductor-current loop follow the reference.

#define FS     50000.0f     // Hz
#define NSET   125          // 每格先等 2.5 ms / settling time of each step
#define NSTEP  250          // 每格 5 ms / length of each step
#define VHI    105.0f       // V
#define VLO    30.0f        // V
#define DSCAN  5.0f         // 扫描步长 V / scan step
#define DPO    0.5f         // 扰动步长 V / perturbation

typedef struct { float vref, sp, ppv, pbest, vbest, pold, dir, xi, duty; int n, scan; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s)
{
    static const State z = { 0 };
    *s = z;
    s->vref = VHI; s->dir = -1.0f; s->scan = 1;
}

static void next_ref(State *s)
{
    if (s->scan) {
        if (s->ppv > s->pbest) { s->pbest = s->ppv; s->vbest = s->vref; }
        if (s->vref - DSCAN >= VLO) { s->vref -= DSCAN; return; }
        s->scan = 0;
        s->vref = s->vbest;
        s->pold = 0.0f;
        return;
    }
    if (s->ppv < s->pold) s->dir = -s->dir;
    s->pold = s->ppv;
    s->vref = clampf(s->vref + s->dir * DPO, VLO, VHI);
}

static void ctl_step(State *s,
                     float vpv,                                             //< Vpv[V]
                     float ipv,                                             //< Ipv[A]
                     float il)                                              //< iL[A]
{
    if (s->n >= NSET) s->sp += vpv * ipv;
    if (++s->n >= NSTEP) {
        s->ppv = s->sp / (NSTEP - NSET);                                    //= ppv[W]
        s->sp = 0.0f;
        s->n = 0;
        next_ref(s);                                                        //= vref[V]
    }
    float e = vpv - s->vref;
    s->xi = clampf(s->xi + 300.0f * e / FS, 0.0f, 15.0f);
    float ilref = clampf(0.6f * e + s->xi, 0.0f, 15.0f);
    s->duty = clampf(1.0f - (vpv - 9.0f * (ilref - il)) / 200.0f, 0.0f, 0.9f);  //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vpv Ipv iL Vm3"; }   // 控制只用前 3 个，其余为了记录波形 / control uses the first 3; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "G"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    pwm->gate[0].on = 0.5 - 0.5 * (double)s.duty;    // 脉冲居中 / centred pulse
    pwm->gate[0].off = 0.5 + 0.5 * (double)s.duty;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.ppv, "Ppv", "W"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
