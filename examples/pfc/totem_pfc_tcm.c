/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 临界模式（TCM）图腾柱 PFC。主管导通时间在半个工频周期里不变，电流峰值就自动跟着输入电压走，不需要电流环：
//     ton = 2 * L * P / Vrms^2
// 主管关断后同步管导通，电感电流降到零还不关，等它倒流到 IREV 才关。倒流的部分让平均电流变小，导通时间里补回来。
// Critical-conduction (TCM) totem-pole PFC. With a constant on-time over the half cycle the peak current follows the input voltage by itself, so
// no current loop is needed: ton = 2 * L * P / Vrms^2
// After the main switch turns off, the synchronous switch conducts, and it stays on past zero current until the current has reversed to IREV.
// The reversed part lowers the average current, so the on-time is lengthened to make up for it.

#define L1     180.0e-6f    // H
#define VREF   400.0f       // V
#define VRMS   220.0f       // V
#define IREV   0.8f         // 倒流到多少就换管 A / reversed current that ends the period
#define TD     200.0e-9     // 死区 s，开关节点在这段时间里荡过去 / dead time, during which the switching node swings over
#define FMIN   30000.0f     // 最低频率 Hz / lowest frequency
#define VZC    12.0f        // 过零附近停一下 V / pause around the zero crossing
#define KP     3.0f         // W/V，电压环穿越约 5 Hz / voltage loop crosses over at about 5 Hz
#define KI     30.0f        // W/(V s)
#define PMAX   500.0f       // W

typedef struct { float integ, p, ton, fsw; int pol, run; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->integ = 300.0f; s->p = s->ton = s->fsw = 0.0f; s->pol = s->run = 0; }

static void ctl_step(State *s,
                     float vac,                                             //< vac[V]
                     float vbus,                                            //< Vbus[V]
                     float dt)                                              // 上一个周期的长度 s / length of the last period
{
    s->fsw = dt > 0.0f ? 1.0e-3f / dt : 0.0f;                               //= fsw[kHz]
    float e = VREF - vbus;
    s->integ = clampf(s->integ + KI * dt * e, 0.0f, PMAX);
    s->p = clampf(s->integ + KP * e, 0.0f, PMAX);                           //= p[W]

    float v = vac < 0.0f ? -vac : vac;
    s->pol = vac >= 0.0f;
    s->run = v > VZC;
    // 平均电流 = (峰值 - IREV) / 2，峰值 = v*ton/L - IREV / average = (peak - IREV) / 2 with peak = v*ton/L - IREV
    float iavg = s->p * v / (VRMS * VRMS);
    s->ton = clampf(L1 * 2.0f * (iavg + IREV) / (v > VZC ? v : VZC), 0.0f, 12.0e-6f);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "vac Vbus iL iLneg iavg"; }   // 控制用前 2 个，iL 给比较器用，iavg 只为记录 / the control uses the first 2, iL feeds the comparator, iavg is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "GH GL GN GP"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)pwm->last_period);
    int main = s.pol ? 1 : 0, sync = 1 - main;                              // 正半周 Q2 是主管，负半周 Q1 是主管 / Q2 is the main switch in the positive half cycle, Q1 in the negative one
    double f = s.run ? (double)FMIN : 100.0e3, t = s.ton;
    pwm->freq = f;
    for (int k = 0; k < 4; k++) pwm->gate[k].on = pwm->gate[k].off = 0.0;
    pwm->cmp[0].action = 0;
    if (!s.run) return;
    pwm->gate[s.pol ? 3 : 2].off = 1.0;                                     // 慢管整个周期导通 / the slow switch conducts for the whole period
    pwm->gate[main].on = TD * f;
    pwm->gate[main].off = (TD + t) * f;
    pwm->gate[sync].on = (2.0 * TD + t) * f;
    pwm->gate[sync].off = 1.0;
    pwm->cmp[0].action = OHMSEEK_CMP_RESTART;                               // 电流倒流到 IREV 就开始下一个周期 / start the next period once the current has reversed to IREV
    pwm->cmp[0].in = s.pol ? 2 : 3;
    pwm->cmp[0].below = 1;
    pwm->cmp[0].gate = main;
    pwm->cmp[0].level = -IREV;
    pwm->cmp[0].blank = 2.0 * TD;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.p, "p", "W"),
    OHMSEEK_FLOAT(s.fsw, "fsw", "kHz"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
