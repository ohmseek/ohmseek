// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! C 控制代码驱动任意外部门极（接口第 2 版，见 `examples/ohmseek_ctl.h`），`ohmseek --ctl` 用。
//!
//! 相当于芯片里的一个 PWM 定时器加控制中断：
//! - 控制中断：`ohmseek_ctl_fs()` 大于 0 就按这个固定频率进，等于 0 就每个 PWM 周期开始时进一次；
//!   进中断时采样，C 代码把频率和每个门极的开关时刻写进 `ohmseek_pwm`；
//! - 新值在下一个 PWM 周期开始时一起生效（影子寄存器，计数到零装载）。同一时刻先装载、后进中断；
//! - `off = 1` 立刻关掉所有门极（封波），定时器照走；`off` 回到 0 后，从下一个 PWM 周期开始恢复；
//! - t = 0 先进一次中断，第一个 PWM 周期不发波，只用它给出的频率定周期长短。

use crate::cctl::{num, CtlLib, Pulse, Pwm};
use crate::circuit::Circuit;
use crate::ctl::Controller;
use crate::numfmt::push_sci;
use crate::sim::{from_ticks, to_ticks, Sim};
use std::fmt::Write as _;

const F_MAX: f64 = 50e6;

/// 一个门极这个周期的导通区间（刻度，0..n）：跨周期边界的拆成头尾两段，再排序、把重叠和相接的合并
fn intervals<'a>(pulses: impl Iterator<Item = &'a Pulse>, n: i64) -> Vec<(i64, i64)> {
    let at = |x: f64| (x * n as f64).round() as i64;
    let mut v = vec![];
    for &Pulse { on, off } in pulses {
        if on < off {
            v.push((at(on), at(off)));
        } else if on > off {
            v.push((0, at(off)));
            v.push((at(on), n));
        }
    }
    v.retain(|p| p.0 < p.1);
    v.sort_unstable();
    let mut out: Vec<(i64, i64)> = vec![];
    for p in v {
        match out.last_mut() {
            Some(q) if p.0 <= q.1 => q.1 = q.1.max(p.1),
            _ => out.push(p),
        }
    }
    out
}

pub struct PwmCtl<'l> {
    lib: &'l CtlLib,
    probes: Vec<usize>,
    gates: Vec<usize>,
    /// 固定频率中断的周期（刻度）；0 = 每个 PWM 周期进一次
    isr: i64,
    next_isr: i64,
    next_pwm: i64,
    started: bool,
    shadow: Pwm,
    /// 每次控制计算一行：t_s、输入、登记表变量
    pub csv: String,
    pub steps: usize,
}

impl<'l> PwmCtl<'l> {
    /// 核对 C 代码要的探针和门极都在网表里、网表里的外部门极都有人驱动
    pub fn new(lib: &'l CtlLib, c: &Circuit) -> Result<PwmCtl<'l>, String> {
        let probes = lib.inputs.iter().map(|n| c.probe_index(n).ok_or_else(|| tr!("C 代码要读 {n}，网表里没有这个探针（可以用 .probe 起名，或直接写 v(节点)、i(元件)）", "the C code reads {n}, but the netlist has no such probe (define it with .probe, or use v(node) or i(element))"))).collect::<Result<Vec<_>, _>>()?;
        let gates = lib
            .gates
            .iter()
            .map(|n| match c.gates.iter().position(|g| g.name == *n) {
                Some(i) if c.gates[i].ext => Ok(i),
                Some(_) => Err(tr!("C 代码要驱动门极 {n}，但网表里它是固定波形；改成 GATE {n} ext", "the C code drives gate {n}, but the netlist gives it a fixed waveform; change it to GATE {n} ext")),
                None => Err(tr!("C 代码要驱动门极 {n}，网表里没有（加一行 GATE {n} ext）", "the C code drives gate {n}, but the netlist does not have it (add a line GATE {n} ext)")),
            })
            .collect::<Result<Vec<_>, _>>()?;
        if let Some(g) = c.gates.iter().enumerate().find(|(i, g)| g.ext && !gates.contains(i)).map(|(_, g)| &g.name) {
            return Err(tr!("网表里的外部门极 {g} 没有被 C 代码驱动（ohmseek_ctl_gates() 里没列）", "the external gate {g} in the netlist is not driven by the C code (it is not listed in ohmseek_ctl_gates())"));
        }
        let isr = if lib.fs > 0.0 { to_ticks(1.0 / lib.fs) } else { 0 };
        lib.init();
        let mut csv = String::from("t_s");
        for n in lib.inputs.iter().chain(lib.vars.iter().map(|v| &v.name)) {
            csv.push(',');
            csv.push_str(n);
        }
        csv.push('\n');
        Ok(PwmCtl { lib, probes, gates, isr, next_isr: if isr > 0 { 0 } else { i64::MAX }, next_pwm: 0, started: false, shadow: Pwm::default(), csv, steps: 0 })
    }

    fn period(&self) -> i64 {
        to_ticks(1.0 / self.shadow.freq)
    }

    /// 进一次控制中断：采样、调 C 代码、查输出、记一行
    fn interrupt(&mut self, sim: &mut Sim) -> Result<(), String> {
        let tk = sim.s.tk;
        let t = from_ticks(tk);
        let inp: Vec<f64> = self.probes.iter().map(|&k| sim.probe_val(k)).collect();
        self.lib.step_pwm(&inp, &mut self.shadow);
        let p = &self.shadow;
        let bad = |m: String| tr!("t = {t:.9} s：C 代码给出的{m}，仿真停下", "t = {t:.9} s: the C code returned {m}; simulation stopped");
        if !(p.freq.is_finite() && p.freq > 0.0 && p.freq <= F_MAX) {
            let f = p.freq;
            return Err(bad(tr!(" PWM 频率是 {f} Hz（要大于 0、不超过 50 MHz）", "a PWM frequency of {f} Hz (it must be above 0 and at most 50 MHz)")));
        }
        if p.off != 0 && p.off != 1 {
            let o = p.off;
            return Err(bad(tr!("封波标志 off = {o}（只能是 0 或 1）", "off = {o} (it must be 0 or 1)")));
        }
        for (k, g) in self.lib.gates.iter().enumerate() {
            for &Pulse { on, off } in std::iter::once(&p.gate[k]).chain(&p.extra[k]) {
                if !((0.0..=1.0).contains(&on) && (0.0..=1.0).contains(&off)) {
                    return Err(bad(tr!("门极 {g} 的开通、关断时刻是 {on}、{off}（按周期的比例写，都要在 0 到 1 之间）", "on = {on}, off = {off} for gate {g} (fractions of the period, both between 0 and 1)")));
                }
            }
        }
        if p.off == 1 {
            for &g in &self.gates {
                sim.cancel_from(g, tk);
                sim.schedule(g, tk, false);
            }
        }
        let _ = write!(self.csv, "{t:.9}");
        for v in inp {
            self.csv.push(',');
            push_sci(&mut self.csv, v);
        }
        for v in &self.lib.vars {
            let (x, f) = v.get();
            if !x.is_finite() {
                let n = &v.name;
                return Err(tr!("t = {t:.9} s：C 变量 {n} = {x}，不是有限数，仿真停下", "t = {t:.9} s: the C variable {n} = {x} is not a finite number; simulation stopped"));
            }
            self.csv.push(',');
            self.csv.push_str(&num(x, f));
        }
        self.csv.push('\n');
        self.steps += 1;
        Ok(())
    }

    /// 一个 PWM 周期开始：装载新值，排这个周期的边沿
    fn load(&mut self, sim: &mut Sim, t0: i64) {
        let n = self.period();
        for (k, &g) in self.gates.iter().enumerate() {
            let pulses = std::iter::once(&self.shadow.gate[k]).chain(&self.shadow.extra[k]);
            let iv = if self.shadow.off == 1 { vec![] } else { intervals(pulses, n) };
            // 周期开始时的电平，再排周期里的边沿
            sim.schedule(g, t0, iv.first().is_some_and(|v| v.0 == 0));
            for (a, b) in iv {
                if a > 0 {
                    sim.schedule(g, t0 + a, true);
                }
                if b < n {
                    sim.schedule(g, t0 + b, false);
                }
            }
        }
        self.next_pwm = t0 + n;
    }
}

impl Controller for PwmCtl<'_> {
    fn next_sample(&self) -> i64 {
        self.next_pwm.min(self.next_isr)
    }

    fn step(&mut self, sim: &mut Sim) -> Result<(), String> {
        let t0 = self.next_sample();
        let pwm = t0 == self.next_pwm;
        if self.started && pwm {
            self.load(sim, t0);
        }
        if t0 == self.next_isr || (self.isr == 0 && pwm) {
            self.interrupt(sim)?;
            self.next_isr = self.next_isr.saturating_add(self.isr);
        }
        if !self.started {
            self.started = true;
            self.next_pwm = t0 + self.period();
        }
        Ok(())
    }
}
