/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 四开关 Buck-Boost 平均电流控制。电流环给出电感两端该加多少平均电压 u，再分配给两个桥臂：
//     u = da * vin - (1 - db) * vo，da 是 Q1 占空比，db 是 Q3 占空比
// 先让 db 停在最小值，只调 da（降压）；da 顶到最大还不够，再加大 db（升压）。两段首尾相接，过渡时 u 连续，输出不会跳。
// Average-current control of a four-switch buck-boost. The current loop asks for an average inductor voltage u, which is shared between the legs:
//     u = da * vin - (1 - db) * vo, with da the duty of Q1 and db that of Q3
// db first stays at its minimum while da regulates (step-down); once da reaches its maximum, db takes over (step-up). u is continuous where
// the two ranges meet, so the output does not jump.
//
// 两个桥臂一直都在开关，上管的自举电容才能充上电。为了效率，产品里常在输入离输出较远时让一个桥臂长通。
// Both legs keep switching, which also recharges the bootstrap capacitors. Products often stop one leg when the input is far from the output, to save switching loss.

#define FS     250000.0f    // Hz
#define VREF   20.0f        // V
#define TSS    2.0e-3f      // 软起动 s / soft start
#define DAMAX  0.94f        // Q1 最大占空比 / maximum duty of Q1
#define DBMIN  0.06f        // Q3 最小占空比 / minimum duty of Q3
#define KPI    1.0f         // V/A，电流环穿越约 16 kHz / current loop crosses over at about 16 kHz
#define KII    10000.0f     // V/(A s)
#define KPV    2.8f         // A/V，电压环穿越约 2 kHz / voltage loop crosses over at about 2 kHz
#define KIV    5000.0f      // A/(V s)
#define IOMAX  6.0f         // 输出电流指令上限 A / limit of the output-current command
#define ILMAX  10.0f        // 电感电流上限 A / inductor-current limit

typedef struct { float t, vint, iref, iint, da, db; } State;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_init(State *s) { s->t = s->vint = s->iref = s->iint = s->da = 0.0f; s->db = DBMIN; }

static void ctl_step(State *s,
                     float vin,                                             //< Vin[V]
                     float il,                                              //< iL[A]
                     float vo)                                              //< Vo[V]
{
    s->t += 1.0f / FS;
    float e = VREF * clampf(s->t / TSS, 0.0f, 1.0f) - vo;
    s->vint = clampf(s->vint + KIV / FS * e, 0.0f, IOMAX);
    float io = clampf(s->vint + KPV * e, 0.0f, IOMAX);
    // 电感电流只在 1-db 这段流向输出。1-db 按输入电压算，不能用上一拍的 db：db 自己在抖，除进来就成了正反馈
    // The inductor feeds the output only during 1-db. Take that from the input voltage, not from the last db: any jitter of db would feed back on itself
    float k = clampf(DAMAX * vin / VREF, 0.25f, 1.0f - DBMIN);
    s->iref = clampf(io / k, 0.0f, ILMAX);                                  //= iref[A]

    float ei = s->iref - il;
    s->iint = clampf(s->iint + KII / FS * ei, -3.0f, 3.0f);
    float u = KPI * ei + s->iint;
    float da = (u + (1.0f - DBMIN) * vo) / vin, db = DBMIN;
    if (da > DAMAX) {
        da = DAMAX;
        db = 1.0f - (DAMAX * vin - u) / (vo > 1.0f ? vo : 1.0f);
    }
    s->da = clampf(da, 0.0f, DAMAX);                                        //= da
    s->db = clampf(db, DBMIN, 0.75f);                                       //= db
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

static State s;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }   // 0 = 每个 PWM 周期开始时算一次 / once per PWM period, at its start
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "AH AL BL BH"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { ctl_init(&s); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    // 两个脉冲都居中，周期开始时采到的正好是电感电流平均值；死区 50 ns
    // Both pulses are centred, so the current sampled at the start of the period is its average; 50 ns dead time
    ohmseek_leg(pwm, 0, 1, s.da, 0.5 - 0.5 * (double)s.da, 50e-9);
    ohmseek_leg(pwm, 2, 3, s.db, 0.5 - 0.5 * (double)s.db, 50e-9);
}

static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.da, "da", ""),
    OHMSEEK_FLOAT(s.db, "db", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = (int)(sizeof vars / sizeof vars[0]); return vars; }
#endif
