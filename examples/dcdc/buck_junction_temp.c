/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 结温不能直接测，但损耗可以算：导通损耗由电流有效值和导通电阻决定，开关损耗按每次开关的重叠时间估。损耗流过热阻抗，得出结温。
// The junction temperature cannot be measured, but the loss can be computed: conduction loss from the rms current and the on-resistance,
// switching loss from the overlap time of each transition. Feeding the loss through the thermal impedance gives the temperature.
//
// 导通电阻随结温上升，损耗又随电阻上升，所以每拍用上一拍的结温算电阻。电路里的 ron 是固定值，差别只影响几十毫伏压降。
// The on-resistance rises with temperature and the loss with the resistance, so every step uses the last temperature. The circuit itself has a
// fixed ron; the difference is only some tens of millivolts of drop.

#define FS     200000.0f    // Hz
#define VREF   12.0f        // V
#define TSS    2.0e-3f      // 软起动 s / soft start
#define KPI    1.4f         // V/A，电流环穿越约 15 kHz / current loop crosses over at about 15 kHz
#define KPV    10.0f        // A/V，电压环穿越约 2.3 kHz / voltage loop crosses over at about 2.3 kHz
#define KIV    15000.0f     // A/(V s)
#define IMAX   30.0f        // A

#define R25    10.0e-3f     // 25 °C 导通电阻 ohm / on-resistance at 25 C
#define TCR    0.006f       // 每度增加的比例 1/K / temperature coefficient
#define TOV    30.0e-9f     // 开通加关断的重叠时间 s / overlap time, turn-on plus turn-off
#define TAMB   60.0f        // 环境温度 °C / ambient
#define RTH1   2.0f         // K/W，结到散热焊盘 / junction to pad
#define TAU1   2.0e-3f      // s
#define RTH2   6.0f         // K/W，散热焊盘到环境 / pad to ambient
#define TAU2   15.0e-3f     // s

typedef struct { float t, vint, duty, ploss, dt1, dt2, tj; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->duty = s->ploss = s->dt1 = s->dt2 = 0.0f; s->tj = TAMB; }

static void junction_temp(State *s, float vin, float il)
{
    float rds = R25 * (1.0f + TCR * (s->tj - 25.0f));
    s->ploss = rds * il * il * s->duty + 0.5f * vin * (il > 0.0f ? il : 0.0f) * TOV * FS;          //= Ploss[W]
    s->dt1 += (RTH1 * s->ploss - s->dt1) / (TAU1 * FS);
    s->dt2 += (RTH2 * s->ploss - s->dt2) / (TAU2 * FS);
    s->tj = TAMB + s->dt1 + s->dt2;                                         //= Tj[°C]
}

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vo)                                              //< Vo[V]
{
    junction_temp(s, vin, il);
    s->t += 1.0f / FS;
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IMAX);
    float iref = clampf(s->vint + KPV * e, 0.0f, IMAX);
    s->duty = clampf((vo + KPI * (iref - il)) / vin, 0.0f, 0.95f);          //= duty
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * (double)s.duty, 50e-9);      // 脉冲居中，死区 50 ns / centred pulse, 50 ns dead time
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.tj, "Tj", "°C"),
    OHMSEEK_FLOAT(s.ploss, "Ploss", "W"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
