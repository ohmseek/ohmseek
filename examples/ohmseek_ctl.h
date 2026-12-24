/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 宁波锐克尔电子有限公司 */

/*
 * Ohmseek 控制代码接口：只在仿真编译时用（编译器带 -DOHMSEEK_SIM），DSP 工程用不到这个文件。
 * Ohmseek control-code interface: used only when compiling for simulation (-DOHMSEEK_SIM); a DSP project does not need it.
 *
 * 程序编译你的 .c 时用的是程序自带的这份头文件；这里放一份只是给你看。
 * The program compiles your .c against its own copy of this header; this copy is for reference.
 *
 * 控制文件里要实现 / A control file implements:
 *   int  ohmseek_ctl_api(void);                          返回 OHMSEEK_CTL_FOR（控制文件按哪一版接口写的）/ returns OHMSEEK_CTL_FOR
 *   double ohmseek_ctl_fs(void);                         控制频率 Hz / control (sampling) frequency in Hz
 *   void ohmseek_ctl_init(void);                         仿真开始时调一次 / called once at the start
 *   void ohmseek_ctl_step(const double *in, double *out);每个控制周期调一次 / called once per control period
 *   const ohmseek_var *ohmseek_ctl_vars(int *n);         要给网页和 CSV 看的变量登记表 / variables shown in the CSV and web page
 *
 * 第 1 版的输入输出（图腾柱 PFC）/ inputs and outputs of version 1 (totem-pole PFC):
 *   in[0] = vac (V), in[1] = iL (A), in[2] = Vbus (V)
 *   out[0] = 上管占空比 0..1 / high-side duty 0..1，out[1] = 1 两管都关（封波）/ 1 = both switches off
 */
#ifndef OHMSEEK_CTL_H
#define OHMSEEK_CTL_H

#define OHMSEEK_CTL_API 1

#ifndef OHMSEEK_CTL_FOR
#error "控制文件要在 #include \"ohmseek_ctl.h\" 之前写 #define OHMSEEK_CTL_FOR 1 / define OHMSEEK_CTL_FOR before including ohmseek_ctl.h"
#elif OHMSEEK_CTL_FOR != OHMSEEK_CTL_API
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
OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, double *out);
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n);

#endif
