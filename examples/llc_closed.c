/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

// 半桥 LLC 的控制算法：软起动 + 电压环 PI 调开关频率，固定 50 kHz 进一次控制中断。
// Half-bridge LLC control: soft start plus a PI voltage loop that sets the switching frequency, computed in a fixed
// 50 kHz control interrupt.
//
// 算法部分是 C99、只用 32 位 float，没有 malloc / stdio / 操作系统，可以原样放进 DSP 工程；ADC、PWM、中断的配置要自己写。
// The algorithm is C99 with 32-bit float only, no malloc, stdio or OS, so it can go into a DSP project as is; you still
// write the ADC, PWM and interrupt setup yourself.
//
// LLC 的方向和 Buck 相反：频率越低，输出越高。所以输出低了要降频率。
// An LLC works the other way round from a buck: a lower frequency gives a higher output.
//
// 只靠升频率压不低起动时的输出，所以先用最高频率、把脉冲从零慢慢放宽，再闭环把给定升到 12 V。
// Frequency alone cannot bring the output down far enough at start-up, so the pulses first widen from zero at the highest
// frequency; then the loop closes and the reference ramps to 12 V.
//
// 行尾的 //= 名字[单位] 表示这一行算出这个变量，//< 表示这一行采样得到；网页在行尾显示光标时刻的值。
// A trailing //= name[unit] marks the line that computes a variable, //< one that samples it; the page shows the value there.

#define FS_HZ    50000.0f    // 控制频率 Hz / control frequency
#define VREF     12.0f       // 输出电压给定 V / output voltage reference
#define T_WIDEN  4.0e-3f     // 软起动第一段：脉冲从 0 放宽到 50 % 的时间 s / soft start, part 1: pulses widen from 0 to 50 %
#define SLEW     1500.0f     // 软起动第二段：给定上升速度 V/s / soft start, part 2: reference slew rate
#define F_MIN    70000.0f    // 最低频率 Hz，不能进容性区 / lowest frequency, must stay out of the capacitive region
#define F_MAX    250000.0f   // 最高频率 Hz，从这里起动 / highest frequency, where the start begins
#define V_OVP    14.0f       // 过压封波 V / overvoltage shutdown
#define KP       2000.0f     // 比例 Hz/V / proportional gain
#define KI       3.0e7f      // 积分 Hz/(V s) / integral gain

// 在谐振点附近，变压器前的谐振电感和输出电容还有一个几千赫的谐振，比例大了会激起振荡，所以主要靠积分。
// Near the resonant frequency the tank inductance and the output capacitor form another resonance at a few kHz; a large
// proportional gain excites it, so the integral does most of the work.

typedef struct {
    float vref;    // 给定，软起动第二段慢慢升 V / reference, ramped in part 2 of the soft start
    float err;     // 误差 V / error
    float integ;   // 积分项：比 F_MAX 低多少 Hz / integral part: how far below F_MAX
    float freq;    // 开关频率 Hz / switching frequency
    float width;   // 每只管子的导通时间占周期的比例 / on-time of each switch as a fraction of the period
    int fault;     // 1 = 过压，封波锁住 / 1 = overvoltage, latched off
} LlcState;

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void llc_init(LlcState *s)
{
    s->vref = 0.0f;
    s->err = 0.0f;
    s->integ = 0.0f;
    s->freq = F_MAX;
    s->width = 0.0f;
    s->fault = 0;
}

// 每个控制周期调一次 / call once per control period
void llc_step(LlcState *s,
              float vo)   //< Vfb[V]
{
    if (vo > V_OVP) s->fault = 1;
    if (s->width < 0.5f) {
        // 第一段：开环放宽脉冲，给定跟着实际输出走 / part 1: widen the pulses open loop, the reference follows the output
        s->width = clampf(s->width + 0.5f / (T_WIDEN * FS_HZ), 0.0f, 0.5f);  //= width
        s->vref = vo;
        return;
    }
    // 第二段和正常运行：电压环调频率 / part 2 and normal operation: the voltage loop sets the frequency
    s->vref = clampf(s->vref + SLEW / FS_HZ, 0.0f, VREF);               //= vref[V]
    s->err = s->vref - vo;                                              //= err[V]
    s->integ = clampf(s->integ + KI / FS_HZ * s->err, 0.0f, F_MAX - F_MIN);
    s->freq = clampf(F_MAX - s->integ - KP * s->err, F_MIN, F_MAX);     //= fsw[Hz]
}

#ifdef OHMSEEK_SIM
// ---- 仿真接口：只在仿真编译时生效，DSP 工程里这一段不存在 / simulator glue: compiled only for simulation ----
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"

#define DEAD_S 300e-9    // 死区 s / dead time

static LlcState sim;

OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return FS_HZ; }
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vfb"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { llc_init(&sim); }

OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    llc_step(&sim, (float)in[0]);
    // 新频率从下一个 PWM 周期起生效 / the new frequency takes effect from the next PWM period
    pwm->freq = sim.freq;
    pwm->off = sim.fault;
    // gate[0] = HS 从周期开始导通，gate[1] = LS 从半个周期开始；都晚开一个死区
    // gate[0] = HS starts with the period, gate[1] = LS half a period later; both turn on one dead time late
    double dead = DEAD_S * (double)sim.freq;
    double width = (double)sim.width > dead ? (double)sim.width : dead;
    pwm->gate[0].on = dead;
    pwm->gate[0].off = width;
    pwm->gate[1].on = 0.5 + dead;
    pwm->gate[1].off = 0.5 + width;
}

// 登记表：名字就是 CSV 列名和网页里的波形名 / table: the name is the CSV column and the waveform name in the page
static const ohmseek_var vars[] = {
    OHMSEEK_FLOAT(sim.freq, "fsw", "Hz"),
    OHMSEEK_FLOAT(sim.width, "width", ""),
    OHMSEEK_FLOAT(sim.vref, "vref", "V"),
    OHMSEEK_FLOAT(sim.err, "err", "V"),
};

OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n)
{
    *n = (int)(sizeof vars / sizeof vars[0]);
    return vars;
}
#endif
