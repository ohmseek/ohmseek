/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三相矩阵变换器：九只双向开关把 50 Hz 三相直接变成另一频率的三相，中间没有直流母线。
// Three-phase matrix converter: nine bidirectional switches turn 50 Hz three-phase directly into three-phase of another frequency,
// with no dc link.
//
// Venturini 算法：输出相 j 接到输入相 i 的时间比例 = (1 + 2*vi*vj/Vim^2) / 3。每个输出相任何时刻正好接一相输入，
// 输出电压最大是输入的一半（不加三次谐波）。
// Venturini method: output j is connected to input i for the fraction (1 + 2*vi*vj/Vim^2) / 3. Each output is connected to exactly
// one input at any time; the output can reach half the input voltage (without added third harmonics).
#include <math.h>

#define FS     20000.0f     // Hz
#define F_OUT  30.0f        // Hz
#define VPK    150.0f       // 输出相电压峰值 V / output phase voltage peak

typedef struct { float th, uref, m[3][3]; } State;      // m[输出 / output][输入 / input]

static void ctl_init(State *s)
{
    s->th = s->uref = 0.0f;
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 3; i++) s->m[j][i] = 1.0f / 3.0f;
}

static void ctl_step(State *s,
                     float ea, float eb)                                    //< ea[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    float e[3] = { ea, eb, -ea - eb };
    float vm2 = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) / 1.5f;
    for (int j = 0; j < 3; j++) {
        float v = VPK * sinf(s->th - 2.0943951f * (float)j);
        if (j == 0) s->uref = v;                                            //= uref[V]
        for (int i = 0; i < 3; i++) s->m[j][i] = (1.0f + 2.0f * e[i] * v / vm2) / 3.0f;
    }
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "ea eb iu iv iw"; }   // 控制只用前 2 个，其余为了记录波形 / control uses the first 2; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GAU GBU GCU GAV GBV GCV GAW GBW GCW"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1]);
    pwm->freq = FS;
    for (int j = 0; j < 3; j++) {            // 一个周期里依次接 a、b、c / connected to a, b, c in turn within each period
        double t1 = (double)s.m[j][0], t2 = t1 + (double)s.m[j][1];
        ohmseek_pulse p[3] = { { 0.0, t1 }, { t1, t2 }, { t2, 1.0 } };
        for (int i = 0; i < 3; i++) pwm->gate[3 * j + i] = p[i];
    }
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.uref, "uref", "V"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
