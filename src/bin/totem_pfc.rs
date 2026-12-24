// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 例子：图腾柱 PFC 双闭环，控制算法是一份 C 代码（同一份可以放进 DSP 工程）。
//!
//!     totem_pfc [网表] [--ctl 控制.c] [--cc 编译器] [--tend 0.4] [--out pfc.csv] [--html pfc.html] [--trace t0 t1] [--lang zh|en]
//!
//! --ctl：用哪份 C 控制代码。每次运行都现编现载，改完 .c 重跑即生效，不用重编本程序。
//! `--ctl builtin` 或不给：用编在程序里的那份（和发布时的 `examples/totem_pfc.c` 相同）。不给 --ctl、网表旁边又有一份
//! 同名 .c 且内容和自带的不同时，报错停下，免得改了 .c 却没生效；也不自动编译它，网表可能是别人发来的。
//! 只编译命令行上明确给出的文件，网表里不能指定。网页「控制算法」面板显示这次真正用的那份 .c。
//! --cc：指定 C 编译器（否则依次找环境变量 OHMSEEK_CC、随包的 w64devkit、PATH 里的 gcc / cc）。
//!
//! 这里的 Rust 代码相当于芯片外设：每个周期开始时采样（ADC）、调一次 C 代码、把上一拍的占空比发成对称 PWM 加死区（ePWM）。
//!
//! CSV 每个控制周期一行：t_s, vac, iL, Vbus（采样值），后面是 C 代码登记表里的变量，按登记顺序。
//! --trace t0 t1：把 [t0, t1] 秒里每次开关动作都记下来（写成 <out>.trace.csv），网页改看这一段，电路图显示哪些管子在导通。

use ohmseek::cctl::CtlLib;
use ohmseek::circuit::{parse_num, Circuit};
use ohmseek::ctl::{run_controlled, Clock, Controller};
use ohmseek::html::Source;
use ohmseek::sim::{from_ticks, to_ticks, Sim};
use ohmseek::{lang, tr};
use std::fmt::Write as _;
use std::time::Instant;

const F_LINE: f64 = 50.0; // 工频 Hz，只用来算 PF / THD
const DEAD: f64 = 100e-9; // 死区 s（ePWM 配置）
const INPUTS: [&str; 3] = ["vac", "iL", "Vbus"];
const DEFAULT_C: &str = include_str!("../../examples/totem_pfc.c");

/// 外设：采样、调 C 代码、发 PWM
struct Periph<'l> {
    lib: &'l CtlLib,
    clk: Clock,
    hs: usize,
    ls: usize,
    p: [usize; 3],
    /// 上一拍算好、这一拍生效的占空比；None = 两管都关
    pending: Option<f64>,
    csv: String,
}

impl<'l> Periph<'l> {
    fn new(lib: &'l CtlLib, hs: usize, ls: usize, p: [usize; 3]) -> Periph<'l> {
        lib.init();
        let mut csv = String::from("t_s,vac,iL,Vbus");
        for v in &lib.vars {
            csv.push(',');
            csv.push_str(&v.name);
        }
        csv.push('\n');
        Periph { lib, clk: Clock::new(1.0 / lib.fs, 0.0), hs, ls, p, pending: None, csv }
    }

    /// 发波：上管脉冲放在周期正中，下管占两头，中间留死区
    fn output(&self, sim: &mut Sim, t0: i64) {
        let Some(m) = self.pending else {
            sim.schedule(self.hs, t0, false);
            sim.schedule(self.ls, t0, false);
            return;
        };
        let ts = 1.0 / self.lib.fs;
        let (a, b) = (0.5 * (1.0 - m) * ts, 0.5 * (1.0 + m) * ts);
        sim.schedule(self.ls, t0, true);
        sim.schedule(self.ls, t0 + to_ticks(a - DEAD / 2.0), false);
        sim.schedule(self.hs, t0 + to_ticks(a + DEAD / 2.0), true);
        sim.schedule(self.hs, t0 + to_ticks(b - DEAD / 2.0), false);
        sim.schedule(self.ls, t0 + to_ticks(b + DEAD / 2.0), true);
    }
}

/// CSV 里的数：float 变量按 f32 的最短写法，double 按 f64 的
fn num(v: f64, f: Option<f32>) -> String {
    let big = v != 0.0 && !(1e-4..1e9).contains(&v.abs());
    match (f, big) {
        (Some(x), false) => format!("{x}"),
        (Some(x), true) => format!("{x:e}"),
        (None, false) => format!("{v}"),
        (None, true) => format!("{v:e}"),
    }
}

impl Controller for Periph<'_> {
    fn next_sample(&self) -> i64 {
        self.clk.next
    }

    /// 每个控制周期开始时调用一次
    fn step(&mut self, sim: &mut Sim) -> Result<(), String> {
        let t0 = self.clk.next;
        let t = from_ticks(t0);
        // 1. 上一拍的占空比现在生效（一拍延迟）
        self.output(sim, t0);
        // 2. 采样：此刻在下管导通正中，电感电流正好等于周期平均值
        let inp = self.p.map(|k| sim.probe_val(k));
        // 3. C 代码算下一拍
        let mut out = [0.0; 2];
        self.lib.step(&inp, &mut out);
        let off = match out[1] {
            x if x == 0.0 => false,
            x if x == 1.0 => true,
            x => return Err(tr!("t = {t:.9} s：C 代码给出的封波标志 out[1] = {x}，只能是 0 或 1", "t = {t:.9} s: the C code returned out[1] = {x} as the off flag; it must be 0 or 1")),
        };
        let m = out[0];
        if !off && !(m.is_finite() && (0.0..=1.0).contains(&m)) {
            return Err(tr!("t = {t:.9} s：C 代码给出的占空比 {m} 不在 0 到 1 之间（或不是有限数），仿真停下", "t = {t:.9} s: the C code returned a duty of {m}, which is not a finite number between 0 and 1; simulation stopped"));
        }
        self.pending = (!off).then_some(m);
        let _ = write!(self.csv, "{t:.9},{:.5},{:.5},{:.5}", inp[0], inp[1], inp[2]);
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
        self.clk.tick();
        Ok(())
    }
}

/// 最后 n 个工频周期的（功率因数，电流总谐波畸变 %，输入功率 W，母线平均 V），用每控制周期一个点的数据算
fn line_metrics(csv: &str, n: usize, fs: f64) -> (f64, f64, f64, f64) {
    let rows: Vec<[f64; 4]> = csv
        .lines()
        .skip(1)
        .map(|l| {
            let v: Vec<f64> = l.split(',').take(4).map(|s| s.parse().unwrap_or(0.0)).collect();
            [v[0], v[1], v[2], v[3]]
        })
        .collect();
    let len = ((n as f64 * fs / F_LINE).round() as usize).min(rows.len());
    let r = &rows[rows.len() - len..];
    let k = len as f64;
    let mean = |f: &dyn Fn(&[f64; 4]) -> f64| r.iter().map(f).sum::<f64>() / k;
    let p = mean(&|x| x[1] * x[2]);
    let (vrms, irms) = (mean(&|x| x[1] * x[1]).sqrt(), mean(&|x| x[2] * x[2]).sqrt());
    let w = 2.0 * std::f64::consts::PI * F_LINE;
    let (a, b) = (2.0 * mean(&|x| x[2] * (w * x[0]).sin()), 2.0 * mean(&|x| x[2] * (w * x[0]).cos()));
    let i1 = ((a * a + b * b) / 2.0).sqrt();
    (p / (vrms * irms), 100.0 * (irms * irms - i1 * i1).max(0.0).sqrt() / i1, p, mean(&|x| x[3]))
}

type Traced<'c> = (String, f64, Sim<'c>, Option<Vec<ohmseek::sim::Row>>);

fn simulate<'c>(c: &'c Circuit, lib: &CtlLib, tend: f64, win: Option<(f64, f64)>) -> Result<Traced<'c>, String> {
    let mut sim = Sim::new(c, 2e-6)?;
    let gate = |s: &Sim, n: &str| s.gate_index(n).ok_or_else(|| tr!("网表里没有门极 {n}", "no gate {n} in the netlist"));
    let probe = |n: &str| c.probe_index(n).ok_or_else(|| tr!("网表里没有探针 {n}", "no probe {n} in the netlist"));
    let mut ctl = Periph::new(lib, gate(&sim, "HS")?, gate(&sim, "LS")?, [probe(INPUTS[0])?, probe(INPUTS[1])?, probe(INPUTS[2])?]);
    let t0 = Instant::now();
    let mut rows = None;
    if let Some((a, b)) = win {
        run_controlled(&mut sim, &mut ctl, to_ticks(a))?;
        sim.rec = Some(vec![]);
        run_controlled(&mut sim, &mut ctl, to_ticks(b))?;
        rows = sim.rec.take();
    }
    run_controlled(&mut sim, &mut ctl, to_ticks(tend))?;
    Ok((ctl.csv, t0.elapsed().as_secs_f64(), sim, rows))
}

/// 编译载入控制代码：`file` 为 None 时用自带的 totem_pfc.c。返回（库，显示名，源码文本）
fn load_ctl(c: &Circuit, file: Option<&str>, cc: Option<&str>) -> Result<(CtlLib, String, String), String> {
    let (bytes, shown, dir) = match file {
        Some(f) => {
            let b = std::fs::read(f).map_err(|e| tr!("读 {f}：{e}", "cannot read {f}: {e}"))?;
            let dir = std::path::Path::new(f).parent().filter(|p| !p.as_os_str().is_empty()).map(|p| p.to_path_buf());
            (b, f.to_string(), dir)
        }
        None => (DEFAULT_C.as_bytes().to_vec(), "totem_pfc.c".to_string(), None),
    };
    // 已经占用的列名：采样输入，以及电路探针（开关细节的波形表里有它们）
    let mut taken: Vec<&str> = INPUTS.to_vec();
    taken.extend(c.probes.iter().map(|p| p.name.as_str()));
    let lib = CtlLib::build(&bytes, &shown, dir.as_deref(), cc, &taken)?;
    if !lib.warnings.is_empty() {
        eprintln!("{}", tr!("C 编译器的警告（不影响运行）：\n{}", "C compiler warnings (the run continues):\n{}", lib.warnings));
    }
    let name = ohmseek::html::file_name(&shown);
    Ok((lib, name, String::from_utf8_lossy(&bytes).into_owned()))
}

/// 没给 --ctl 时查一下网表旁边的同名 .c：和自带的不同（换行符不算）就报错，不悄悄用自带的
fn check_ctl_beside(net: &str) -> Result<(), String> {
    let f = std::path::Path::new(net).with_extension("c");
    let Ok(b) = std::fs::read(&f) else { return Ok(()) };
    let lf = |b: &[u8]| String::from_utf8_lossy(b).replace("\r\n", "\n");
    if lf(&b) == lf(DEFAULT_C.as_bytes()) {
        return Ok(());
    }
    let f = f.display();
    Err(tr!(
        "网表旁边的 {f} 和程序自带的控制代码不同，但没有用 --ctl 指定用哪一份。\n  用旁边这份：加 --ctl \"{f}\"\n  用自带的：加 --ctl builtin",
        "{f}, next to the netlist, differs from the built-in control code, and --ctl does not say which one to use.\n  to use that file: add --ctl \"{f}\"\n  to use the built-in code: add --ctl builtin"
    ))
}

fn run() -> Result<(), String> {
    let args = lang::init(std::env::args().skip(1))?;
    let arg = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1).cloned());
    let path = args.first().filter(|a| !a.starts_with("--")).cloned();
    let net = match &path {
        Some(p) => std::fs::read_to_string(p).map_err(|e| tr!("读 {p}：{e}", "cannot read {p}: {e}"))?,
        None => include_str!("../../examples/totem_pfc.cir").to_string(),
    };
    let tend = arg("--tend").map(|s| parse_num(&s)).transpose()?.unwrap_or(0.4);
    let out = arg("--out").unwrap_or_else(|| "pfc.csv".into());
    let win = match args.iter().position(|a| a == "--trace") {
        None => None,
        Some(i) => {
            let g = |k: usize| args.get(i + k).ok_or_else(|| tr!("--trace 要两个数：t0 t1", "--trace needs two numbers: t0 t1")).and_then(|s| parse_num(s));
            let (a, b) = (g(1)?, g(2)?);
            if !(0.0 <= a && a < b && b <= tend) {
                return Err(tr!("--trace t0 t1 要 0 ≤ t0 < t1 ≤ tend", "--trace t0 t1 requires 0 <= t0 < t1 <= tend"));
            }
            Some((a, b))
        }
    };
    for k in ["--ctl", "--cc"] {
        if args.iter().any(|a| a == k) && arg(k).is_none() {
            return Err(tr!("{k} 后面要写文件", "{k} needs a file after it"));
        }
    }
    let c = Circuit::parse(&net)?;
    let ctl = arg("--ctl");
    if let (None, Some(p)) = (&ctl, &path) {
        check_ctl_beside(p)?;
    }
    let (lib, ctl_name, ctl_text) = load_ctl(&c, ctl.as_deref().filter(|f| *f != "builtin"), arg("--cc").as_deref())?;
    let (csv, wall, sim, rows) = simulate(&c, &lib, tend, win)?;
    std::fs::write(&out, &csv).map_err(|e| tr!("写 {out}：{e}", "cannot write {out}: {e}"))?;
    let traced = match &rows {
        Some(r) => Some(ohmseek::trace::write_files(&c, &sim, r, &out, path.as_deref().unwrap_or("totem_pfc.cir"), "")?.0),
        None => None,
    };
    if let Some(h) = arg("--html") {
        let circuit = match &path {
            Some(p) => ohmseek::layout::drawing_for(&c, p)?,
            None => ohmseek::layout::drawing(&c, Some(include_str!("../../examples/totem_pfc.layout")))?,
        };
        let name = path.as_deref().map_or("totem_pfc.cir".into(), ohmseek::html::file_name);
        // 看开关细节时波形表是逐次开关动作的，控制量另带窗口内的采样表（含窗口开始前的最后一拍）
        let fs = lib.fs;
        let samples = win.map_or(String::new(), |(a, b)| {
            let inside = |l: &&str| l.split(',').next().and_then(|t| t.parse::<f64>().ok()).is_some_and(|t| t > a - 1.0 / fs && t <= b);
            csv.lines().take(1).chain(csv.lines().skip(1).filter(inside)).flat_map(|l| [l, "\n"]).collect()
        });
        let vars: Vec<(String, String)> = lib.vars.iter().map(|v| (v.name.clone(), v.unit.clone())).collect();
        let src = [
            Source { name: &ctl_name, text: &ctl_text, control: true, samples: &samples, vars: &vars },
            Source { name: &name, text: &net, control: false, samples: "", vars: &[] },
        ];
        match &traced {
            Some(t) => ohmseek::html::write(&h, ["图腾柱 PFC（开关细节）", "Totem-pole PFC (switching detail)"], &std::fs::read_to_string(t).map_err(|e| tr!("读 {t}：{e}", "cannot read {t}: {e}"))?, &circuit, &src)?,
            None => ohmseek::html::write(&h, ["图腾柱 PFC", "Totem-pole PFC"], &csv, &circuit, &src)?,
        }
        println!("{}", tr!("网页：{h}", "page: {h}"));
    }
    println!("{}", tr!("仿真 {tend} s，用时 {wall:.2} s，波形：{out}", "simulated {tend} s in {wall:.2} s, waveforms: {out}"));
    if tend >= 0.1 {
        let (pf, thd, p, vb) = line_metrics(&csv, 2, lib.fs);
        println!("{}", tr!("最后 2 个工频周期（按每开关周期的平均电流算，不含开关纹波）：PF {pf:.4}，THD {thd:.2} %，输入 {p:.0} W，母线平均 {vb:.1} V", "last 2 line cycles (from per-switching-period average current, without switching ripple): PF {pf:.4}, THD {thd:.2} %, input {p:.0} W, mean bus voltage {vb:.1} V"));
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("{}", tr!("[totem_pfc] 错误：{e}", "[totem_pfc] error: {e}"));
        std::process::exit(2);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn regulates_and_shapes_current() {
        let c = ohmseek::circuit::Circuit::parse(include_str!("../../examples/totem_pfc.cir")).unwrap();
        let lib = super::load_ctl(&c, None, None).unwrap().0;
        let (csv, _, _, rows) = super::simulate(&c, &lib, 0.5, Some((0.3, 0.3001))).unwrap();
        // 中途记一段不影响结果：窗口边界会把一步切成两步，只允许 CSV 末位（1e-5）差 1；记下的行都在窗口里
        let plain = super::simulate(&c, &lib, 0.5, None).unwrap().0;
        assert_eq!(csv.lines().count(), plain.lines().count());
        for (a, b) in csv.lines().zip(plain.lines()).skip(1) {
            let near = a.split(',').zip(b.split(',')).all(|(x, y)| (x.parse::<f64>().unwrap() - y.parse::<f64>().unwrap()).abs() < 1.5e-5);
            assert!(near, "{a}\n{b}");
        }
        let rows = rows.unwrap();
        assert!(rows.len() > 100 && rows.iter().all(|r| r.t > 0.2999 && r.t < 0.3002));
        let (pf, thd, p, vb) = super::line_metrics(&csv, 2, lib.fs);
        assert!((vb - 400.0).abs() < 2.0, "母线 {vb}");
        assert!(pf > 0.99 && thd < 8.0, "PF {pf} THD {thd}");
        assert!(p > 1000.0 && p < 1060.0, "输入功率 {p}（负载 1000 W）");
    }

    #[test]
    fn csv_columns_unchanged() {
        let c = ohmseek::circuit::Circuit::parse(include_str!("../../examples/totem_pfc.cir")).unwrap();
        let lib = super::load_ctl(&c, None, None).unwrap().0;
        let csv = super::simulate(&c, &lib, 0.001, None).unwrap().0;
        assert_eq!(csv.lines().next().unwrap(), "t_s,vac,iL,Vbus,iref,duty,err_v,gi,g,err_i,ui,duty_on");
    }
}
