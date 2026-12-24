/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 图腾柱 PFC 的控制算法：电压外环 + 电流内环，每个控制周期（= 开关周期）算一次。
// Totem-pole PFC control: outer voltage loop + inner current loop, computed once per control (= switching) period.
//
// 同一份 C 控制代码，仿真和 DSP 共用：算法部分是 C99、只用 32 位 float，不用 malloc / stdio / 全局时间 / 操作系统，
// 状态都在 PfcState 里，入口只有 pfc_init 和 pfc_step。外设配置要自己写，执行时间要在真芯片上量。
// The same C control code runs in the simulator and on a DSP: the algorithm is C99 with 32-bit float only, no malloc,
// stdio, global time or OS; all state lives in PfcState and there are only two entry points, pfc_init and pfc_step.
// You still write the peripheral setup yourself, and execution time has to be measured on the real chip.
//
// 下面这些属于外设，在仿真程序里由 Rust 代劳（相当于 ADC 和 ePWM），移植时换成自己的外设配置：
// These belong to the peripherals and are done by the simulator in Rust (standing in for the ADC and ePWM);
// replace them with your own peripheral setup when porting:
//   - 采样时刻：每个周期开始、下管导通正中，此刻电感电流等于周期平均值；
//     sampling instant: start of each period, mid low-side conduction, where the inductor current equals its average;
//   - 一拍延迟：这一拍算出的占空比下一拍才生效；
//     one-period delay: the duty computed now takes effect in the next period;
//   - 对称 PWM：上管脉冲在周期正中，下管占两头，中间各留 100 ns 死区。
//     symmetric PWM: high-side pulse centred in the period, low side on both ends, 100 ns dead time in between.
//
// 行尾的 //= 名字[单位] 表示这一行算出这个变量，//< 表示这一行采样得到；网页在行尾显示光标时刻的值。
// 能看的变量在文件末尾的登记表里（只在仿真编译时生效，DSP 上不占代码），加一行就多一条波形和一列 CSV。
// A trailing //= name[unit] marks the line that computes a variable, //< one that samples it; the web page shows
// the value at the cursor there. The variables you can view are listed in the table at the end of the file (compiled
// only for simulation, no code on the DSP); add a line there to get one more waveform and CSV column.

#include <math.h>
#include <stdint.h>

#define FS_HZ          65000.0f  // 控制频率 = 开关频率 Hz / control = switching frequency
#define F_LINE_HZ      50.0f     // 工频 Hz / line frequency
#define TICKS_PER_HALF 650u      // FS_HZ / (2 F_LINE_HZ)：半个工频周期的控制周期数 / control periods per half line cycle
#define VREF           400.0f    // 母线电压给定 V / bus voltage reference
#define L_H            500e-6f   // 电感 H / inductance
#define V_BLANK        6.0f      // 过零封波门限 V / zero-crossing blanking threshold

#define KP_V   6.0e-4f   // 电压环比例 S/V / voltage loop proportional gain
#define KI_V   2.0e-4f   // 电压环积分，每半个工频周期 / voltage loop integral gain per half line cycle
#define FC_I   4000.0f   // 电流环穿越频率 Hz / current loop crossover
#define FZ_I   400.0f    // 电流环 PI 零点 Hz / current loop PI zero
#define PI_F   3.14159265358979f
#define KP_I   (2.0f * PI_F * FC_I * L_H)        // 电流环比例 V/A / current loop proportional gain
#define KI_I   (KP_I * 2.0f * PI_F * FZ_I / FS_HZ) // 电流环积分，每拍 / current loop integral gain per period

typedef struct {
    // 电压环：等效电导 g = iref / vac，gi 是积分项 / voltage loop: conductance g = iref / vac, gi is its integral part
    float g;
    float gi;
    float vdev_sum;   // 半个工频周期里 (Vbus - VREF) 之和 V / sum of (Vbus - VREF) over half a line cycle
    uint16_t n;       // 已累加的拍数 / samples summed
    uint16_t tick;    // 半周计拍 / period counter within the half cycle
    float ui;         // 电流环积分项 V / current loop integral part
    // 观察用（DSP 上在调试器里也能看）/ for observation (also visible in a debugger on the DSP)
    float iref;
    float duty;       // 这一拍算出的占空比，封波时为 0 / duty computed this period, 0 when blanked
    float err_v;
    float err_i;
} PfcState;

typedef struct {
    float duty;  // 上管占空比，下一拍生效 / high-side duty, applied next period
    int off;     // 1 = 两管都关 / 1 = both switches off
} PfcOut;

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void pfc_init(PfcState *s)
{
    s->g = 0.015f;
    s->gi = 0.015f;
    s->vdev_sum = 0.0f;
    s->n = 0u;
    s->tick = 0u;
    s->ui = 0.0f;
    s->iref = 0.0f;
    s->duty = 0.0f;
    s->err_v = 0.0f;
    s->err_i = 0.0f;
}

// 电压环：母线电压取半个工频周期的平均（去掉 100 Hz 纹波），半周更新一次 PI。
// Voltage loop: average the bus voltage over half a line cycle (removes 100 Hz ripple), then update the PI once.
static void voltage_loop(PfcState *s, float vbus)
{
    s->vdev_sum += vbus - VREF;
    s->n++;
    if (s->tick == TICKS_PER_HALF) {
        float e = -s->vdev_sum / (float)s->n;                  //= err_v[V]
        s->gi = clampf(s->gi + KI_V * e, 0.0f, 0.08f);        //= gi[S]
        s->g = clampf(s->gi + KP_V * e, 0.0f, 0.08f);         //= g[S]
        s->err_v = e;
        s->vdev_sum = 0.0f;
        s->n = 0u;
        s->tick = 0u;
    }
    s->tick++;
}

// 电流环：PI + 前馈，给出上管占空比；过零附近封波。
// Current loop: PI + feedforward gives the high-side duty; blank near the zero crossing.
static void current_loop(PfcState *s, float il, float vac, float vbus, PfcOut *out)
{
    float e = s->iref - il;                                    //= err_i[A]
    s->err_i = e;
    if (fabsf(vac) < V_BLANK) {
        s->ui = 0.0f;
        s->duty = 0.0f;
        out->duty = 0.0f;
        out->off = 1;
        return;
    }
    s->ui = clampf(s->ui + KI_I * e, -40.0f, 40.0f);          //= ui[V]
    // 慢桥臂中点电压：正半周 0，负半周 Vbus / slow-leg midpoint: 0 in the positive half cycle, Vbus in the negative
    float vn = vac > 0.0f ? 0.0f : vbus;
    float m = (vac + vn - KP_I * e - s->ui) / vbus;
    s->duty = clampf(m, 0.03f, 0.97f);                         //= duty
    out->duty = s->duty;
    out->off = 0;
}

// 每个控制周期调一次 / call once per control period
void pfc_step(PfcState *s,
              float vac,   //< vac[V]
              float il,    //< iL[A]
              float vbus,  //< Vbus[V]
              PfcOut *out)
{
    // 电压环给出等效电导，电流给定跟着输入电压走 / the voltage loop sets the conductance; the current reference follows vac
    voltage_loop(s, vbus);
    s->iref = s->g * vac;                                      //= iref[A]
    // 电流环算出下一拍的占空比 / the current loop computes the duty for the next period
    current_loop(s, il, vac, vbus, out);
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效，DSP 工程里这一段不存在 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 1
#include "ohmseek_ctl.h"

static PfcState sim;
static float duty_on;  // 这一拍正在用的占空比（上一拍算出）/ duty in use this period (computed in the previous one)

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return FS_HZ; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { pfc_init(&sim); duty_on = 0.0f; }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, double *out)
{
    PfcOut o;
    duty_on = sim.duty;                                        //= duty_on
    pfc_step(&sim, (float)in[0], (float)in[1], (float)in[2], &o);
    out[0] = o.duty;
    out[1] = o.off;
}

// 登记表：名字就是 CSV 列名和网页里的波形名 / table: the name is the CSV column and the waveform name in the page
static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(sim.iref, "iref", "A"),
    OHMSEEK_FLOAT(sim.duty, "duty", ""),
    OHMSEEK_FLOAT(sim.err_v, "err_v", "V"),
    OHMSEEK_FLOAT(sim.gi, "gi", "S"),
    OHMSEEK_FLOAT(sim.g, "g", "S"),
    OHMSEEK_FLOAT(sim.err_i, "err_i", "A"),
    OHMSEEK_FLOAT(sim.ui, "ui", "V"),
    OHMSEEK_FLOAT(duty_on, "duty_on", ""),
};

OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n)
{
    *n = (int)(sizeof vars / sizeof vars[0]);
    return vars;
}
#endif
