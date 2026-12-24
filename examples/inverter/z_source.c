/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 三相 Z 源逆变器：在零矢量里插入上下管直通，靠阻抗网络把直流电压升上去，不需要另加一级 Boost。
// Three-phase Z-source inverter: shoot-through inserted in the zero vectors lets the impedance network boost the dc voltage without a
// separate boost stage.
//
// 直通占比 D0 时，电容电压 = Vin*(1-D0)/(1-2*D0)，母线峰值 = Vin/(1-2*D0)。
// With shoot-through ratio D0 the capacitor voltage is Vin*(1-D0)/(1-2*D0) and the peak link voltage Vin/(1-2*D0).
//
// 直通放在 A 相：周期中点三只上管都通，此时再开 A 相下管；周期边界三只下管都通，此时再开 A 相上管。不影响输出电压。
// The shoot-through uses leg A: its lower switch also turns on mid-period, when all upper switches conduct, and its upper switch at
// the period boundary, when all lower switches conduct. The output voltage is not affected.
#include <math.h>

#define FS     10000.0f     // Hz
#define F_OUT  50.0f        // Hz
#define VPK    240.0f       // 相电压峰值 V；400 V 直接逆变最多 231 V / phase voltage peak; plain inversion from 400 V reaches only 231 V
#define D0     0.15f        // 直通占比 / shoot-through ratio

typedef struct { float th, vlink, da, db, dc; } State;

static void ctl_init(State *s) { s->th = s->vlink = 0.0f; s->da = s->db = s->dc = 0.5f; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float vcap)                                            //< VC[V]
{
    s->th += 6.2831853f * F_OUT / FS;
    if (s->th > 6.2831853f) s->th -= 6.2831853f;
    s->vlink = 2.0f * vcap - vin;                                           //= vlink[V]
    float a = VPK / s->vlink * sinf(s->th);
    float b = VPK / s->vlink * sinf(s->th - 2.0943951f);
    float c = -a - b;
    float hi = fmaxf(a, fmaxf(b, c)), lo = fminf(a, fminf(b, c));
    float z = 0.5f - 0.5f * (hi + lo);
    s->da = a + z;                                                          //= da
    s->db = b + z;
    s->dc = c + z;
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin VC ia ib ic iL"; }   // 控制只用前 2 个，其余为了记录波形 / control uses the first 2; the rest are only recorded
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BH BL CH CL"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 200e-9);   // 死区 200 ns / dead time
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 200e-9);
    ohmseek_leg(pwm, 4, 5, s.dc, 0.5 - 0.5 * (double)s.dc, 200e-9);
    double q = 0.25 * (double)D0;                                     // 两次直通各占 D0/2 / two shoot-throughs of D0/2 each
    pwm->extra[1][0].on = 0.5 - q;  pwm->extra[1][0].off = 0.5 + q;
    pwm->extra[0][0].on = 1.0 - q;  pwm->extra[0][0].off = q;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.vlink, "vlink", "V"),
    OHMSEEK_FLOAT(s.da, "da", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
