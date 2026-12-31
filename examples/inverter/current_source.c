/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 电流源逆变器的空间矢量调制和输出电压环。
// 任何时刻三相里绝对值最大的那一相，它的一只管子整个周期不动；另外一排由三相轮流导通，时间比就是各相的电流指令，
// 剩下的时间上下同相导通，电感电流在桥臂里打转，这叫零矢量。
// Space-vector modulation and output-voltage loop of a current-source inverter.
// The phase with the largest reference keeps one of its switches on for the whole period. The three switches of the other row share the period in proportion
// to the phase references. For the time that is left, both switches of the same phase conduct and the inductor current circulates in the leg: the zero vector.
#include <math.h>

#define FS     30000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    325.27f      // 相电压峰值 V / peak phase voltage
#define V0     270.0f       // 起始给定，最低只能到 Vin / 1.5 / initial reference; the minimum output is Vin / 1.5
#define SLEW   3000.0f      // V/s
#define KI     40.0f        // 1/s
#define OVL    300.0e-9     // 换管时先开后关的重叠时间 s / overlap: on before off

typedef struct { float th, vref, z, v, m, i[3]; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { State o = {0}; *s = o; s->vref = V0; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float va, float vb, float vc)                          //< va[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->vref = clampf(s->vref + SLEW / FS, 0.0f, VPK);                       //= vref[V]
    s->v = sqrtf((va * va + vb * vb + vc * vc) / 1.5f);                     //= vpk[V]
    s->z = clampf(s->z + KI / FS * (s->vref - s->v), -50.0f, 50.0f);
    // 直流侧功率 Vin*Idc 等于交流侧 1.5*Vpk*m*Idc，所以输出越高，调制比 m 越小
    // The dc power Vin*Idc equals the ac power 1.5*Vpk*m*Idc, so a higher output needs a smaller modulation index m
    s->m = clampf(vin / 1.5f / (s->vref + s->z), 0.1f, 1.0f);               //= m
    for (int k = 0; k < 3; k++) s->i[k] = s->m * sinf(s->th - 2.0943951f * (float)k);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin va vb vc Idc"; }   // Idc 只为记录 / Idc is only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "SAH SBH SCH SAL SBL SCL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2], (float)in[3]);
    pwm->freq = FS;
    int k = 0;
    for (int j = 1; j < 3; j++) if (fabsf(s.i[j]) > fabsf(s.i[k])) k = j;
    int fix = s.i[k] > 0.0f ? 0 : 3, row = 3 - fix;                         // 哪一排不动、哪一排轮流 / the row that stays and the row that takes turns
    double z = 1.0 - fabs((double)s.i[k]), ov = OVL * (double)FS, t = 0.5 * z;   // z 是零矢量，分在周期两头 / zero vector, split between both ends of the period
    for (int j = 0; j < 3; j++) {
        double w = fabs((double)s.i[j]);
        pwm->gate[fix + j].on = 0.0;
        pwm->gate[fix + j].off = j == k ? 1.0 : 0.0;
        if (j == k) continue;
        pwm->gate[row + j].on = t;
        pwm->gate[row + j].off = w < 1e-6 ? t : (t + w + ov < 1.0 ? t + w + ov : t + w + ov - 1.0);
        t += w;
    }
    pwm->gate[row + k].on = 1.0 - 0.5 * z;
    pwm->gate[row + k].off = 0.5 * z + ov;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vref, "vref", "V"),
    OHMSEEK_FLOAT(s.v, "vpk", "V"),
    OHMSEEK_FLOAT(s.m, "m", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
