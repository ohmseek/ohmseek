// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! C 控制代码驱动任意外部门极（接口第 2 版，见 `examples/ohmseek_ctl.h`），`ohmseek --ctl` 用。
//!
//! 相当于芯片里的一个 PWM 定时器加控制中断：
//! - 控制中断：`ohmseek_ctl_fs()` 大于 0 就按这个固定频率进，等于 0 就每个 PWM 周期开始时进一次；
//!   进中断时采样，C 代码把频率和每个门极的开关时刻写进 `ohmseek_pwm`；
//! - 新值在下一个 PWM 周期开始时一起生效（影子寄存器，计数到零装载）。同一时刻先装载、后进中断；
//! - `off = 1` 立刻关掉所有门极（封波），定时器照走；`off` 回到 0 后，从下一个 PWM 周期开始恢复；
//! - 比较器（`pwm->cmp`）在两次中断之间也盯着信号，触发的时刻由仿真内核精确求出（`Sim::cmps`），这里做动作：
//!   结束一个脉冲、结束并换另一只管子开通、立刻开始下一个 PWM 周期。配置也在 PWM 周期开始时装载；
//! - t = 0 先进一次中断，第一个 PWM 周期不发波，只用它给出的频率定周期长短。

use crate::cctl::{num, CmpCfg, CtlLib, Pulse, Pwm, CMP_OFF, CMP_RESTART, CMP_SWAP};
use crate::circuit::Circuit;
use crate::ctl::Controller;
use crate::numfmt::push_sci;
use crate::sim::{from_ticks, to_ticks, Cmp, Sim};
use crate::table::{Saved, Table};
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

/// 比较器触发了、还没到动作时刻（delay）的
struct Pending {
    at: i64,
    slot: usize,
    cfg: CmpCfg,
    /// 触发时 gate 上次翻转的刻度：动作前它又翻转过，说明已经不是那个脉冲了
    edge: i64,
}

/// 被提前结束的脉冲原本要跨到下个周期：下个周期开头那一截不能再开，换上的管子接着开
struct Carry {
    gate: usize,
    /// SWAP：另一只管子（C 代码里的下标）和它开通的刻度
    other: Option<(usize, i64)>,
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
    /// 这个 PWM 周期从哪个刻度开始
    period_start: i64,
    /// 本周期在用的比较器（槽号, 配置），和 `Sim::cmps` 一一对应
    live: Vec<(usize, CmpCfg)>,
    pending: Vec<Pending>,
    carry: Vec<Carry>,
    /// 每次控制计算一行：t_s、输入、登记表变量
    pub csv: String,
    /// 边算边写的文件（见 csv_to）；None = 整份留在 csv 里
    file: Option<Table>,
    /// 不要这张表
    pub no_csv: bool,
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
        Ok(PwmCtl { lib, probes, gates, isr, next_isr: if isr > 0 { 0 } else { i64::MAX }, next_pwm: 0, started: false, shadow: Pwm::default(), period_start: 0, live: vec![], pending: vec![], carry: vec![], csv, file: None, no_csv: false, steps: 0 })
    }

    /// 每次控制计算一行的表边算边写进 `path`，不堆在内存里，到 `cap` 字节就抽稀；跑完（或出错）后调 [`PwmCtl::csv_end`]
    pub fn csv_to(&mut self, path: &str, cap: Option<u64>) -> Result<(), String> {
        self.file = Some(Table::create(path, self.csv.trim_end(), cap)?);
        self.csv.clear();
        Ok(())
    }

    fn flush(&mut self) -> Result<(), String> {
        if let Some(f) = &mut self.file {
            self.csv.lines().try_for_each(|l| f.line(l))?;
            self.csv.clear();
        }
        Ok(())
    }

    /// 把还没写的行写完，关文件
    pub fn csv_end(&mut self) -> Result<Option<Saved>, String> {
        self.flush()?;
        self.file.take().map(Table::finish).transpose()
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
        for (k, c) in p.cmp.iter().enumerate().filter(|(_, c)| c.action != 0) {
            if let Some(m) = self.cmp_mistake(c) {
                return Err(bad(tr!("比较器 cmp[{k}] 的 {m}", "a bad comparator cmp[{k}]: {m}")));
            }
        }
        if p.off == 1 {
            sim.cmps.clear();
            self.live.clear();
            self.pending.clear();
            self.carry.clear();
            for &g in &self.gates {
                sim.cancel_from(g, tk);
                sim.schedule(g, tk, false);
            }
        }
        let row0 = self.csv.len();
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
        if self.no_csv {
            self.csv.truncate(row0);
        } else if let (Some(f), true) = (&self.file, self.csv.len() > 1 << 20) {
            crate::guard::disk(f.path().as_ref())?;
            self.flush()?;
        }
        self.steps += 1;
        Ok(())
    }

    /// 比较器配置写错了哪一项
    fn cmp_mistake(&self, c: &CmpCfg) -> Option<String> {
        let (ni, ng) = (self.probes.len(), self.gates.len());
        let idx = |v: i32, n: usize| (0..n as i32).contains(&v);
        if !(CMP_OFF..=CMP_RESTART).contains(&c.action) {
            return Some(format!("action = {}", c.action));
        }
        if !idx(c.input, ni) {
            return Some(tr!("in = {}（C 代码只读 {ni} 个信号，下标从 0 起）", "in = {} (the code reads {ni} signals, numbered from 0)", c.input));
        }
        if c.below != 0 && c.below != 1 {
            return Some(tr!("below = {}（只能是 0 或 1）", "below = {} (it must be 0 or 1)", c.below));
        }
        if !idx(c.gate, ng) {
            return Some(tr!("gate = {}（只有 {ng} 个门极，下标从 0 起）", "gate = {} (there are {ng} gates, numbered from 0)", c.gate));
        }
        if c.action == CMP_SWAP && (!idx(c.other, ng) || c.other == c.gate) {
            return Some(tr!("other = {}（要是 gate 以外的另一个门极，一共 {ng} 个，下标从 0 起）", "other = {} (it must be a gate other than `gate`; there are {ng}, numbered from 0)", c.other));
        }
        for (n, v) in [("level", c.level), ("slope", c.slope)] {
            if !v.is_finite() {
                return Some(tr!("{n} = {v}（不是有限数）", "{n} = {v} (not a finite number)"));
            }
        }
        for (n, v) in [("blank", c.blank), ("delay", c.delay), ("dead", c.dead)] {
            if !(0.0..=1.0).contains(&v) {
                return Some(tr!("{n} = {v}（单位是秒，要在 0 到 1 之间）", "{n} = {v} (in seconds, between 0 and 1)"));
            }
        }
        None
    }

    /// 提前结束 gate 正在进行的脉冲；SWAP 再让 other 过死区后开通
    fn end_pulse(&mut self, sim: &mut Sim, c: &CmpCfg, tk: i64) {
        let g = self.gates[c.gate as usize];
        let ends_here = sim.cancel_next(g, false).is_some();
        sim.schedule(g, tk, false);
        let other = (c.action == CMP_SWAP).then(|| {
            let (o, on) = (self.gates[c.other as usize], tk + to_ticks(c.dead));
            match sim.cancel_next(o, true) {
                Some(e) => sim.schedule(o, on.min(e), true),
                None if !sim.s.gate_on[o] && on < self.next_pwm => sim.schedule(o, on, true),
                None => {}
            }
            (c.other as usize, on)
        });
        if !ends_here {
            self.carry.push(Carry { gate: c.gate as usize, other });
        }
    }

    /// 一个 PWM 周期开始：装载新值，排这个周期的边沿
    fn load(&mut self, sim: &mut Sim, t0: i64) {
        let n = self.period();
        let off = self.shadow.off == 1;
        let pulses = |k: usize| std::iter::once(&self.shadow.gate[k]).chain(&self.shadow.extra[k]);
        let mut ivs: Vec<_> = (0..self.gates.len()).map(|k| if off { vec![] } else { intervals(pulses(k), n) }).collect();
        for c in std::mem::take(&mut self.carry) {
            if ivs[c.gate].first().is_some_and(|v| v.0 == 0) && pulses(c.gate).any(|p| p.on > p.off) {
                ivs[c.gate].remove(0);
                if let Some((o, on)) = c.other {
                    let on = (on - t0).max(0);
                    if let Some(v) = ivs[o].first_mut().filter(|v| on < v.1) {
                        v.0 = v.0.min(on);
                    }
                }
            }
        }
        self.shadow.last_period = from_ticks(t0 - self.period_start);
        self.period_start = t0;
        // 换了周期，还没动作的「开始下一个周期」作废；正在等延时的关断照旧
        self.pending.retain(|p| p.cfg.action != CMP_RESTART);
        self.live = self.shadow.cmp.iter().copied().enumerate().filter(|(_, c)| c.action != 0 && !off).collect();
        sim.cmps = self
            .live
            .iter()
            .map(|(_, c)| {
                let on = c.action != CMP_RESTART;
                Cmp {
                    probe: self.probes[c.input as usize],
                    below: c.below == 1,
                    level: c.level,
                    slope: c.slope,
                    blank: to_ticks(c.blank),
                    gate: self.gates[c.gate as usize],
                    on,
                    // RESTART 只看这个周期里结束的脉冲
                    since: if on { i64::MIN } else { t0 },
                    fired: false,
                }
            })
            .collect();
        for (&g, iv) in self.gates.iter().zip(ivs) {
            sim.cancel_from(g, t0); // 提前开始的周期：上个周期剩下的边沿都不要了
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
        self.pending.iter().map(|p| p.at).fold(self.next_pwm.min(self.next_isr), i64::min)
    }

    fn step(&mut self, sim: &mut Sim) -> Result<(), String> {
        let t0 = self.next_sample();
        let mut pwm = t0 == self.next_pwm;
        let (due, wait): (Vec<_>, Vec<_>) = std::mem::take(&mut self.pending).into_iter().partition(|p| p.at == t0);
        self.pending = wait;
        for p in due {
            let g = self.gates[p.cfg.gate as usize];
            if p.cfg.action == CMP_RESTART {
                if from_ticks(t0 - self.period_start) < 1.0 / F_MAX {
                    let (t, k) = (from_ticks(t0), p.slot);
                    return Err(tr!("t = {t:.9} s：比较器 cmp[{k}] 让 PWM 周期短到不足 20 ns，仿真停下；信号多半一直在门槛的触发侧，检查 level、below，或加大 blank", "t = {t:.9} s: comparator cmp[{k}] makes the PWM period shorter than 20 ns; simulation stopped. The signal probably stays on the tripping side of the threshold: check level and below, or increase blank"));
                }
                pwm = true;
            } else if sim.s.gate_on[g] && sim.s.edge_tk[g] == p.edge {
                self.end_pulse(sim, &p.cfg, t0);
            }
        }
        if self.started && pwm {
            self.load(sim, t0);
        }
        if t0 == self.next_isr || (self.isr == 0 && pwm) {
            self.interrupt(sim)?;
            self.next_isr = self.next_isr.saturating_add(self.isr);
        }
        if !self.started {
            self.started = true;
            self.period_start = t0;
            self.next_pwm = t0 + self.period();
        }
        Ok(())
    }

    fn trip(&mut self, sim: &mut Sim, k: usize) {
        let (slot, cfg) = self.live[k];
        let edge = sim.s.edge_tk[self.gates[cfg.gate as usize]];
        // 等延时的时候换了周期，比较器重新装载过，同一个脉冲会再触发一次：只算头一次
        if !self.pending.iter().any(|p| p.slot == slot && p.edge == edge) {
            self.pending.push(Pending { at: sim.s.tk + to_ticks(cfg.delay), slot, cfg, edge });
        }
    }
}
