/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

/*
 * Ohmseek 控制代码接口：只在仿真编译时用（编译器带 -DOHMSEEK_SIM），DSP 工程用不到这个文件。
 * Ohmseek control-code interface: used only when compiling for simulation (-DOHMSEEK_SIM); a DSP project does not need it.
 *
 * 程序编译你的 .c 时用的是程序自带的这份头文件；这里放一份只是给你看。
 * The program compiles your .c against its own copy of this header; this copy is for reference.
 *
 * 接口有两版，控制文件用 OHMSEEK_CTL_FOR 写明用哪一版：
 * There are two versions; the control file selects one with OHMSEEK_CTL_FOR:
 *   2  任意电路：自己写明读哪些信号、驱动哪些门极，输出频率和每个门极的开关时刻。用 ohmseek 网表 --ctl 控制.c 跑
 *      any circuit: the file names the signals it reads and the gates it drives, and sets the frequency and the
 *      switching instants of every gate; run with ohmseek NETLIST --ctl FILE.c
 *   1  图腾柱 PFC 例子专用：固定三个输入、一个占空比。用 totem_pfc 跑
 *      the totem-pole PFC example only: three fixed inputs, one duty cycle; run with totem_pfc
 *
 * 两版都要实现 / both versions implement:
 *   int  ohmseek_ctl_api(void);                          返回 OHMSEEK_CTL_FOR（控制文件按哪一版接口写的）/ returns OHMSEEK_CTL_FOR
 *   double ohmseek_ctl_fs(void);                         控制频率 Hz；第 2 版写 0 = 每个 PWM 周期算一次
 *                                                        control (sampling) frequency in Hz; 0 in version 2 = once per PWM period
 *   void ohmseek_ctl_init(void);                         仿真开始时调一次 / called once at the start
 *   void ohmseek_ctl_step(const double *in, 输出 / out); 每个控制周期调一次 / called once per control period
 *   const ohmseek_var *ohmseek_ctl_vars(int *n);         要给网页和 CSV 看的变量登记表 / variables shown in the CSV and web page
 *
 * 第 2 版另外要实现 / version 2 also implements:
 *   const char *ohmseek_ctl_inputs(void);                要读的探针名，空格分开，in[] 按这个顺序 / probe names separated by spaces; in[] has this order
 *   const char *ohmseek_ctl_gates(void);                 要驱动的门极名（网表里写 GATE 名字 ext），pwm->gate[] 按这个顺序
 *                                                        gate names (GATE NAME ext in the netlist); pwm->gate[] has this order
 *   void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm);
 *
 * 第 1 版的输入输出（图腾柱 PFC）/ inputs and outputs of version 1 (totem-pole PFC):
 *   void ohmseek_ctl_step(const double *in, double *out);
 *   in[0] = vac (V), in[1] = iL (A), in[2] = Vbus (V)
 *   out[0] = 上管占空比 0..1 / high-side duty 0..1，out[1] = 1 两管都关（封波）/ 1 = both switches off
 */
#ifndef OHMSEEK_CTL_H
#define OHMSEEK_CTL_H

#define OHMSEEK_CTL_API 2

#ifndef OHMSEEK_CTL_FOR
#error "控制文件要在 #include \"ohmseek_ctl.h\" 之前写 #define OHMSEEK_CTL_FOR 2 / define OHMSEEK_CTL_FOR before including ohmseek_ctl.h"
#elif OHMSEEK_CTL_FOR != 1 && OHMSEEK_CTL_FOR != 2
#error "控制文件写的接口版本和本程序不一致，见 ohmseek_ctl.h / the interface version of this control file does not match this program"
#endif

#ifdef _WIN32
#define OHMSEEK_EXPORT __declspec(dllexport)
#else
#define OHMSEEK_EXPORT __attribute__((visibility("default")))
#endif

/* 登记表一项：名字（CSV 列名，字母 / 数字 / 下划线）、单位、变量地址（float 或 double 二选一）*/
/* One entry: name (CSV column; letters, digits, underscore), unit, address of a float or a double variable */
typedef struct {
    const char *name;
    const char *unit;
    const float *f;
    const double *d;
} ohmseek_var;

#define OHMSEEK_FLOAT(var, name, unit) { name, unit, &(var), 0 }
#define OHMSEEK_DOUBLE(var, name, unit) { name, unit, 0, &(var) }

OHMSEEK_EXPORT int ohmseek_ctl_api(void);
OHMSEEK_EXPORT double ohmseek_ctl_fs(void);
OHMSEEK_EXPORT void ohmseek_ctl_init(void);
#if OHMSEEK_CTL_FOR == 1
OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, double *out);
#else
#define OHMSEEK_MAX_GATES 128
#define OHMSEEK_MAX_EXTRA 3

/* 一个门极在一个 PWM 周期里从 on 导通到 off，按周期的比例写，0 到 1；on > off 表示跨过周期边界；
 * on == off 一直关，on = 0、off = 1 一直开。
 * A gate conducts from on to off within each PWM period, as fractions 0 to 1; on > off wraps around the end of the
 * period; on == off keeps it off, on = 0 with off = 1 keeps it on. */
typedef struct {
    double on;
    double off;
} ohmseek_pulse;

/* 比较器：在两次控制计算之间也一直盯着一个信号，一越过门槛就动作，时刻是精确求出来的，不是等下一次采样。
 * 峰值电流、滞环、恒定导通时间、临界导通都用它做。action 写 0 就是不用。
 * Comparator: watches one signal continuously, also between control steps, and acts at the exact instant the signal
 * crosses the threshold. Use it for peak-current, hysteretic, constant on-time and critical-conduction control.
 * action 0 = not used.
 *
 * OHMSEEK_CMP_OFF      gate 导通期间盯着，触发就关掉 gate 的这个脉冲
 *                      watches while gate conducts; ends this pulse of gate
 * OHMSEEK_CMP_SWAP     同上，并且过 dead 秒让 other 开通（原定的开通时刻提前到这里），到它原定的时刻关
 *                      the same, and other turns on dead seconds later instead of at its programmed instant; it still
 *                      turns off at its programmed instant
 * OHMSEEK_CMP_RESTART  gate 在这个周期里的脉冲结束以后盯着，触发就立刻开始下一个 PWM 周期；一直不触发就等 freq 定的周期走完，
 *                      所以这时 freq 是最低频率
 *                      watches after the pulse of gate in this period has ended; starts the next PWM period at once. If it
 *                      never trips, the period ends as set by freq, so freq is then the lowest frequency
 *
 * 门槛 = level + slope * (gate 上次开通或关断以后过了多少秒)。斜坡补偿：峰值电流控制把 slope 写成负的。
 * 只要信号在门槛的那一侧就触发，不要求正好在这时越过，所以开关瞬间的尖峰要用 blank 挡住。
 * threshold = level + slope * (seconds since gate last switched). For slope compensation in peak-current control make
 * slope negative. The comparator trips whenever the signal is on that side of the threshold, not only at a crossing, so
 * use blank to ignore switching spikes. */
#define OHMSEEK_MAX_CMPS 8
#define OHMSEEK_CMP_OFF 1
#define OHMSEEK_CMP_SWAP 2
#define OHMSEEK_CMP_RESTART 3
typedef struct {
    int action;     /* 0 不用，或上面三种之一 / 0 = not used, or one of the three above */
    int in;         /* 盯哪个信号：in[] 的下标 / which signal: index into in[] */
    int below;      /* 0 高于门槛触发，1 低于门槛触发 / 0 = trips above the threshold, 1 = trips below it */
    int gate;       /* 门极：gate[] 的下标 / index into gate[] */
    int other;      /* 只有 SWAP 用：另一只管子的门极 / SWAP only: the gate that turns on instead */
    double level;   /* 门槛，单位同信号 / threshold, in the unit of the signal */
    double slope;   /* 门槛每秒变化多少 / change of the threshold per second */
    double blank;   /* gate 开通或关断后这么多秒内不看 / ignore the signal for this long after gate switches, s */
    double delay;   /* 触发到动作的延时，秒 / delay from trip to action, s */
    double dead;    /* 只有 SWAP 用：死区，秒 / SWAP only: dead time, s */
} ohmseek_cmp;

/* 新值在下一个 PWM 周期开始时一起生效（像影子寄存器）。off = 1 立刻关掉所有门极；不写的项保持上一次的值。
 * New values take effect together at the start of the next PWM period (like shadow registers). off = 1 turns every
 * gate off at once. Fields you do not write keep their previous values. */
typedef struct {
    double freq;                            /* PWM 频率 Hz，所有门极共用 / PWM frequency in Hz, common to all gates */
    int off;                                /* 1 = 全部关断（封波）/ 1 = all gates off */
    ohmseek_pulse gate[OHMSEEK_MAX_GATES];
    /* 一个周期里要开几次的门极（三电平移相、矩阵变换器），多出来的脉冲写在这里，写法同 gate[]；不用就别动，默认全 0 = 没有。
     * 门极在 gate[k] 和 extra[k][] 任何一个区间里都导通，重叠或首尾相接的合成一个脉冲。
     * More pulses per period for gate k (three-level phase shift, matrix converters), written like gate[]; leave them
     * alone if not needed (all zero = none). The gate conducts during gate[k] and every extra[k][]; pulses that overlap
     * or touch are joined. */
    ohmseek_pulse extra[OHMSEEK_MAX_GATES][OHMSEEK_MAX_EXTRA];
    ohmseek_cmp cmp[OHMSEEK_MAX_CMPS];      /* 比较器，不用就别动 / comparators; leave them alone if not needed */
    double last_period;                     /* 只读：刚结束的 PWM 周期实际多少秒，还没有就是 0
                                             * read only: actual length of the PWM period that just ended, s; 0 = none yet */
} ohmseek_pwm;

OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void);
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void);
OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm);

/* 半桥一臂：gate[hi] 从 phase 起导通 duty，gate[lo] 互补，两只管子每次开通都晚 dead 秒。先写 pwm->freq 再调。
 * One half-bridge leg: gate[hi] conducts for duty starting at phase, gate[lo] is its complement, and each turn-on is
 * delayed by dead seconds. duty and phase are fractions of the period. Set pwm->freq first. */
static inline void ohmseek_leg(ohmseek_pwm *pwm, int hi, int lo, double duty, double phase, double dead)
{
    double d = dead * pwm->freq;
    double a = phase - (double)(long)phase;
    double b;
    ohmseek_pulse never = { 0.0, 0.0 }, always = { 0.0, 1.0 };
    if (a < 0.0) a += 1.0;
    if (duty <= 0.0 || duty >= 1.0) {
        pwm->gate[hi] = duty >= 1.0 ? always : never;
        pwm->gate[lo] = duty >= 1.0 ? never : always;
        return;
    }
    b = a + duty;
    if (b >= 1.0) b -= 1.0;
    pwm->gate[hi] = never;
    pwm->gate[lo] = never;
    if (duty > d) {
        pwm->gate[hi].on = a + d >= 1.0 ? a + d - 1.0 : a + d;
        pwm->gate[hi].off = b;
    }
    if (1.0 - duty > d) {
        pwm->gate[lo].on = b + d >= 1.0 ? b + d - 1.0 : b + d;
        pwm->gate[lo].off = a;
    }
}
#endif
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n);

#endif
