/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// LLC 电荷控制。上管导通期间流过的电荷全部存进谐振电容，所以上管导通前后电容电压差了多少，就从输入取了多少能量：
//     每周期能量 = Vin * Cr * vd，所以 vd = Po / (Vin * Cr * fsw)
// 电压环给出 vd，两个比较器在 vCr 升到 Vin/2 + vd/2、降到 Vin/2 - vd/2 时换管，频率是自然形成的结果。
// 对电压环来说 LLC 变成了一个受控电流源，环路好调，可以比直接调频率快得多。
// Charge control of an LLC. All the charge that flows while the high side conducts ends up in the resonant capacitor, so the change of its voltage
// over that interval tells how much energy was taken from the input: energy per cycle = Vin * Cr * vd, hence vd = Po / (Vin * Cr * fsw).
// The voltage loop sets vd. Two comparators switch the bridge when vCr rises to Vin/2 + vd/2 and falls to Vin/2 - vd/2; the frequency follows from that.
// To the voltage loop the LLC now looks like a controlled current source, so the loop is easy to tune and can be much faster than one that sets the frequency.

#define VREF   24.0f        // V
#define FR     100000.0f    // 谐振频率 Hz / resonant frequency
#define FMIN   60000.0f     // 最低频率 Hz / lowest frequency
#define CR     42.2e-9f     // F
#define VRAMP  2.0e6f       // 门槛随时间收拢 V/s，轻载时换管时刻更准 / the thresholds close in with time, which gives cleaner switching at light load
#define KPV    25.0f        // A/V，电压环穿越约 4 kHz / voltage loop crosses over at about 4 kHz
#define KIV    300000.0f    // A/(V s)
#define IMAX   28.0f        // A
#define TD     150.0e-9     // 死区 s / dead time

typedef struct { float vint, io, vd, fsw; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->vint = 5.0f; s->io = s->vd = s->fsw = 0.0f; }

static void ctl_step(State *s,
                     float vo,                                              //< Vo[V]
                     float vin,                                             // 输入电压 V / input voltage
                     float dt)                                              // 上一个周期的长度 s / length of the last period
{
    s->fsw = dt > 0.0f ? 1.0e-3f / dt : 0.0f;                               //= fsw[kHz]
    float e = VREF - vo;
    s->vint = clampf(s->vint + KIV * dt * e, 0.0f, IMAX);
    s->io = clampf(s->vint + KPV * e, 0.5f, IMAX);                          //= io[A]
    s->vd = VREF * s->io / (vin * CR * FR);                                 //= vd[V]
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vo vCr iLr Io"; }   // 控制只用第 1 个，vCr 给比较器用 / the control uses the first; vCr feeds the comparators
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], 380.0f, (float)pwm->last_period);
    pwm->freq = pwm->last_period > 0.0 ? (double)FMIN : (double)FR;         // 第一个周期不发脉冲，别让它拖太久 / the first period has no pulse, so keep it short
    double hv = 190.0, vd = (double)s.vd + (double)VRAMP / (double)FR;              // 补上门槛收拢的部分 / make up for the closing thresholds
    ohmseek_leg(pwm, 0, 1, 0.5, 0.0, TD);
    pwm->cmp[0].action = OHMSEEK_CMP_SWAP;                                  // vCr 升到上门槛：关上管，过了死区开下管 / upper threshold: high side off, low side on after the dead time
    pwm->cmp[0].in = 1;
    pwm->cmp[0].gate = 0;
    pwm->cmp[0].other = 1;
    pwm->cmp[0].level = hv + 0.5 * vd;
    pwm->cmp[0].slope = -(double)VRAMP;
    pwm->cmp[0].blank = 1.0e-6;
    pwm->cmp[0].dead = TD;
    pwm->cmp[1].action = OHMSEEK_CMP_RESTART;                               // vCr 降到下门槛：开始下一个周期 / lower threshold: start the next period
    pwm->cmp[1].in = 1;
    pwm->cmp[1].below = 1;
    pwm->cmp[1].gate = 0;
    pwm->cmp[1].level = hv - 0.5 * vd;
    pwm->cmp[1].slope = (double)VRAMP;
    pwm->cmp[1].blank = 1.0e-6;
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.io, "io", "A"),
    OHMSEEK_FLOAT(s.vd, "vd", "V"),
    OHMSEEK_FLOAT(s.fsw, "fsw", "kHz"),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
