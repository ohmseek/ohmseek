// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 第 1 层：时域注入扫频（docs/ac.md §1）。
//!
//! 每个频点：注入频率吸附到 k/(M·T)，从不扰动的周期稳态出发，准牛顿求 M·T 窗口的周期稳态，
//! 窗口内均匀网格上 DFT 取注入频率分量。

use super::cx::Cx;
use super::sys::{mpow, spectral_radius, Comp, Ctl, DutyInj, Pt, Pwm, Rec, Sys};
use crate::circuit::Circuit;
use crate::sim::{from_ticks, to_ticks, Sim};
use std::f64::consts::PI;

#[derive(Clone, Debug, PartialEq)]
pub enum Inject {
    /// 开环占空比注入
    Duty,
    /// 闭环：施加的占空比 = 控制器输出 + 注入，测环路增益 T = −B/A
    Loop,
    /// 网表里的电压源叠加正弦
    Source(String),
}

#[derive(Clone, Debug)]
pub struct PwmCfg {
    pub gh: String,
    pub gl: Option<String>,
    pub dead: f64,
    pub d: f64,
    pub natural: bool,
    pub dmin: f64,
    pub dmax: f64,
}

#[derive(Clone, Debug)]
pub struct CtlCfg {
    pub probe: String,
    pub reference: f64,
    pub b: Vec<f64>,
    pub a: Vec<f64>,
    pub delay: usize,
}

#[derive(Clone, Debug)]
pub struct Cfg {
    /// 网表全文
    pub netlist: String,
    /// 基本周期（缺省取 .period 或第一个周期门极）
    pub period: Option<f64>,
    pub pwm: Option<PwmCfg>,
    pub ctl: Option<CtlCfg>,
    pub inject: Inject,
    /// 注入幅值（占空比绝对值 / 伏）
    pub amp: f64,
    pub outs: Vec<String>,
    pub freqs: Vec<f64>,
    pub samples: usize,
    pub warm: usize,
    pub tol: f64,
    pub ftol: f64,
    pub maxm: usize,
    pub max_it: usize,
}

impl Default for Cfg {
    fn default() -> Self {
        Cfg {
            netlist: String::new(),
            period: None,
            pwm: None,
            ctl: None,
            inject: Inject::Duty,
            amp: 1e-3,
            outs: vec![],
            freqs: vec![],
            samples: 128,
            warm: 50,
            tol: 1e-10,
            ftol: 2e-3,
            maxm: 20000,
            max_it: 30,
        }
    }
}

/// 一个频点的结果
#[derive(Clone, Debug)]
pub struct Point {
    pub f_req: f64,
    /// 实际注入频率 k/(M·T)
    pub f: f64,
    pub k: usize,
    pub m: usize,
    pub iters: usize,
    pub res: f64,
    /// 输入分量 U（注入信号本身或施加的占空比序列）
    pub u: Cx,
    /// 各输出连续傅里叶分量 / U
    pub g: Vec<Cx>,
    /// 各输出周期起点采样序列分量 / U
    pub gs: Vec<Cx>,
    /// 环路增益 −B/A（仅 inject = loop）
    pub t: Option<Cx>,
    pub clipped: u64,
    /// 不扰动系统（含控制器状态）单周期状态映射雅可比的谱半径：< 1 = 稳态渐近稳定
    pub rho: f64,
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// 注入频率吸附：f = k·fs/M（k、M 互质，k/M < 1/2），取相对误差 ≤ ftol 的最小 M
pub fn snap_freq(f: f64, fs: f64, ftol: f64, maxm: usize) -> Result<(usize, usize), String> {
    if !(f > 0.0 && f < fs / 2.0) {
        return Err(tr!("注入频率 {f} Hz 要在 (0, fs/2 = {}) 之间", "injection frequency {f} Hz must be in (0, fs/2 = {})", fs / 2.0));
    }
    for k in 1usize.. {
        let m = (k as f64 * fs / f).round() as usize;
        if m > maxm {
            break;
        }
        if m <= 2 * k || gcd(k, m) != 1 {
            continue;
        }
        if (k as f64 * fs / m as f64 - f).abs() <= ftol * f {
            return Ok((k, m));
        }
    }
    Err(tr!("注入频率 {f} Hz：窗口到 maxm = {maxm} 个周期也凑不到相对误差 {ftol} 以内", "injection frequency {f} Hz: no window of up to maxm = {maxm} periods matches it within a relative error of {ftol}"))
}

/// 基本周期：显式给的 > 网表 .period > 第一个周期门极
pub fn base_period(c: &Circuit, period: Option<f64>) -> Result<f64, String> {
    period
        .or(c.period)
        .or(c.gates.iter().find(|g| !g.ext).map(|g| g.period))
        .ok_or_else(|| tr!("没有基本周期：配置里给 period，或网表写 .period / 周期门极", "no base period: set period in the config, or .period / a periodic gate in the netlist"))
}

/// 把网表里名为 name 的直流电压源改写成叠加 amp·sin(2π f t + ph°) 的交流源
pub fn inject_source(net: &str, name: &str, amp: f64, f: f64, ph_deg: f64) -> Result<String, String> {
    let mut found = 0;
    let mut out = String::with_capacity(net.len() + 64);
    for line in net.lines() {
        let body = line.split(';').next().unwrap().trim();
        let tok: Vec<&str> = body.split_whitespace().collect();
        if tok.len() >= 2 && tok[0].eq_ignore_ascii_case("V") && tok[1] == name {
            if tok.iter().any(|t| t.to_ascii_lowercase().starts_with("amp=") || t.to_ascii_lowercase().starts_with("f=")) {
                return Err(tr!("电源 {name} 已经是交流源，不能再叠注入；另串一个 0 V 源注入", "source {name} is already an AC source, so nothing can be injected on top of it; add a 0 V source in series and inject there"));
            }
            found += 1;
            out.push_str(&format!("{body} amp={amp:e} f={f:e} ph={ph_deg:e}\n"));
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    match found {
        1 => Ok(out),
        0 => Err(tr!("网表里没有电压源 {name}", "no voltage source {name} in the netlist")),
        _ => Err(tr!("电压源 {name} 出现了 {found} 次", "voltage source {name} appears {found} times")),
    }
}

fn gate_idx(c: &Circuit, name: &str) -> Result<usize, String> {
    let i = c.gates.iter().position(|g| g.name == name).ok_or_else(|| tr!("网表里没有门极 {name}", "no gate {name} in the netlist"))?;
    if !c.gates[i].ext {
        return Err(tr!("门极 {name} 不是外部门极（PWM 要驱动 GATE {name} ext）", "gate {name} is not external (PWM needs GATE {name} ext)"));
    }
    Ok(i)
}

pub(crate) fn probe_idx(c: &Circuit, name: &str) -> Result<usize, String> {
    c.probe_index(name).ok_or_else(|| tr!("没有探针 {name}（v(节点)、i(元件) 或 .probe 名）", "no probe {name} (use v(node), i(element) or a .probe name)"))
}

/// 按配置建 PWM / 控制器
pub fn make_ctl(c: &Circuit, cfg: &Cfg, period: i64) -> Result<Option<Ctl>, String> {
    let Some(p) = &cfg.pwm else {
        if cfg.ctl.is_some() {
            return Err(tr!("ctl 要配合 pwm", "ctl needs pwm"));
        }
        return Ok(None);
    };
    let dead = to_ticks(p.dead);
    if dead < 0 || 2 * dead >= period {
        return Err(tr!("死区要 ≥ 0 且小于半个周期", "dead time must be >= 0 and less than half a period"));
    }
    let pwm = Pwm {
        gh: gate_idx(c, &p.gh)?,
        gl: p.gl.as_deref().map(|g| gate_idx(c, g)).transpose()?,
        dead,
        natural: p.natural,
        dmin: p.dmin,
        dmax: p.dmax,
    };
    let comp = cfg
        .ctl
        .as_ref()
        .map(|k| -> Result<Comp, String> {
            Ok(Comp { probe: probe_idx(c, &k.probe)?, reference: k.reference, b: k.b.clone(), a: k.a.clone(), delay: k.delay })
        })
        .transpose()?;
    Ok(Some(Ctl::new(pwm, p.d, comp)?))
}

/// DFT 累加器
struct Acc {
    w: f64,
    t0: i64,
    outs: Vec<usize>,
    /// 连续注入（电源 / 自然采样占空比）的幅值：U 在网格上对注入正弦本身做 DFT
    cont_amp: Option<f64>,
    y: Vec<Cx>,
    ys: Vec<Cx>,
    u: Cx,
    a: Cx,
    b: Cx,
    n: usize,
    nk: usize,
}

impl Acc {
    fn e(&self, t: i64) -> (f64, Cx) {
        let th = self.w * from_ticks(t - self.t0);
        (th, Cx::cis(-th))
    }
}

impl Rec for Acc {
    fn clear(&mut self) {
        self.y.iter_mut().chain(self.ys.iter_mut()).for_each(|v| *v = Cx::default());
        (self.u, self.a, self.b, self.n, self.nk) = (Cx::default(), Cx::default(), Cx::default(), 0, 0);
    }
    fn at(&mut self, sim: &mut Sim, pt: Pt, vals: &[f64]) {
        match pt {
            Pt::Bin(ta, tb) => {
                // 区间平均 × e^{−jω t_mid}：输入、输出经过同一个区间平均（sinc）滤波，比值里抵消
                let tha = self.w * from_ticks(ta - self.t0);
                let thb = self.w * from_ticks(tb - self.t0);
                let e = Cx::cis(-0.5 * (tha + thb));
                for i in 0..self.outs.len() {
                    self.y[i] += e * vals[i];
                }
                if let Some(a) = self.cont_amp {
                    self.u += e * (a * (tha.cos() - thb.cos()) / (thb - tha));
                }
                self.n += 1;
            }
            Pt::Start(t) => {
                let (_, e) = self.e(t);
                for i in 0..self.outs.len() {
                    self.ys[i] += e * sim.probe_val(self.outs[i]);
                }
                self.nk += 1;
            }
            Pt::Ctl(t, applied, ctrl) => {
                let (_, e) = self.e(t);
                self.a += e * applied;
                self.b += e * ctrl;
            }
        }
    }
}

/// 状态坐标一致性：电源改成交流源后，状态矩阵的电路块应和原网表完全相同（只多了输入列）
fn same_coords(c0: &Circuit, c1: &Circuit, bits: crate::circuit::Bits) -> Result<(), String> {
    let (m0, m1) = (c0.mode(bits)?, c1.mode(bits)?);
    let nd = c0.nd;
    if c1.nd != nd {
        return Err(tr!("注入后状态个数变了", "injection changed the number of states"));
    }
    let (n0, n1) = (m0.a.c, m1.a.c);
    let scale = m0.a.a.iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-300);
    for i in 0..nd {
        for j in 0..nd {
            if (m0.a.a[i * n0 + j] - m1.a.a[i * n1 + j]).abs() > 1e-12 * scale {
                return Err(tr!("注入后状态坐标和原网表不一致（状态矩阵电路块不同），不能移植稳态", "injection changed the state coordinates (the circuit blocks of the state matrix differ), so the steady state cannot be transferred"));
            }
        }
    }
    Ok(())
}

/// 长 h = T/S 的区间平均对 e^{jωt} 的增益 sin(ωh/2)/(ωh/2)
pub fn bin_sinc(w: f64, period: i64, samples: usize) -> f64 {
    let x = 0.5 * w * from_ticks(period) / samples as f64;
    if x.abs() < 1e-8 { 1.0 - x * x / 6.0 } else { x.sin() / x }
}

/// 扫频要周期稳态，传输线的历史波形不在状态里，还算不了
pub(crate) fn no_lines(c: &Circuit) -> Result<(), String> {
    match c.lines.first() {
        Some(l) => Err(tr!("扫频和小信号模型还不支持传输线（{}）", "frequency response does not support transmission lines ({}) yet", l.name)),
        None => Ok(()),
    }
}

/// 扫频。progress 每算完一个频点回调一次。
pub fn run(cfg: &Cfg, mut progress: impl FnMut(&Point)) -> Result<Vec<Point>, String> {
    let c0 = Circuit::parse(&cfg.netlist)?;
    no_lines(&c0)?;
    let pt = to_ticks(base_period(&c0, cfg.period)?);
    let fs = 1.0 / from_ticks(pt);
    match (&cfg.inject, &cfg.pwm, &cfg.ctl) {
        (Inject::Duty, None, _) => return Err(tr!("inject duty 要配 pwm", "inject duty needs pwm")),
        (Inject::Duty, _, Some(_)) => return Err(tr!("inject duty 是开环注入，不能带 ctl（闭环用 inject loop）", "inject duty is open-loop and cannot be combined with ctl (use inject loop for closed loop)")),
        (Inject::Loop, _, None) => return Err(tr!("inject loop 要配 ctl", "inject loop needs ctl")),
        (Inject::Loop, Some(p), _) if p.natural => return Err(tr!("inject loop 要规则采样（pwm mode=regular）", "inject loop needs regular sampling (pwm mode=regular)")),
        _ => {}
    }
    if cfg.outs.is_empty() && cfg.inject != Inject::Loop {
        return Err(tr!("没有输出（out …）", "no outputs (add an out line)"));
    }
    let outs: Vec<usize> = cfg.outs.iter().map(|o| probe_idx(&c0, o)).collect::<Result<_, _>>()?;
    let ctl0 = make_ctl(&c0, cfg, pt)?;
    let mut base = Sys::new(&c0, pt, cfg.samples, ctl0)?;
    let (_, _, j1) = base.pss(cfg.warm, cfg.tol)?;
    let rho = spectral_radius(&j1);
    let snap0 = base.snap();
    let t0 = snap0.s.tk;
    let natural = cfg.pwm.as_ref().is_some_and(|p| p.natural);
    let mut pts = vec![];
    for &f_req in &cfg.freqs {
        let (k, m) = snap_freq(f_req, fs, cfg.ftol, cfg.maxm)?;
        let f = k as f64 / from_ticks(pt * m as i64);
        let w = 2.0 * PI * f;
        let jw = mpow(&j1, m);
        let c1;
        let circ: &Circuit = match &cfg.inject {
            Inject::Source(name) => {
                // sin(ω(t − t0)) = sin(ωt + ph)
                let ph = (-(w * from_ticks(t0))).rem_euclid(2.0 * PI).to_degrees();
                c1 = Circuit::parse(&inject_source(&cfg.netlist, name, cfg.amp, f, ph)?)?;
                same_coords(&c0, &c1, snap0.s.bits)?;
                &c1
            }
            _ => &c0,
        };
        let mut sys = Sys::new(circ, pt, cfg.samples, None)?;
        sys.outs = outs.clone();
        sys.transplant(&snap0)?;
        if !matches!(cfg.inject, Inject::Source(_)) {
            sys.ctl.as_mut().unwrap().inj = Some(DutyInj { amp: cfg.amp, w, t0 });
        }
        let cont = match cfg.inject {
            Inject::Source(_) => true,
            Inject::Duty => natural,
            Inject::Loop => false,
        };
        let mut acc = Acc {
            w,
            t0,
            outs: outs.clone(),
            cont_amp: cont.then_some(cfg.amp),
            y: vec![Cx::default(); outs.len()],
            ys: vec![Cx::default(); outs.len()],
            u: Cx::default(),
            a: Cx::default(),
            b: Cx::default(),
            n: 0,
            nk: 0,
        };
        let (iters, res) = sys.pss_window(m, &jw, cfg.tol, cfg.max_it, &mut acc)
            .map_err(|e| tr!("{f_req} Hz：{e}", "{f_req} Hz: {e}"))?;
        // 区间平均对注入频率分量的增益 sinc(ωh/2)：输出、连续输入的区间 DFT 都带它，除掉得真分量；
        // 周期采样序列（占空比、@tk 输出）不带
        let sinc = bin_sinc(w, pt, cfg.samples);
        let u = if cont { acc.u / acc.n as f64 / sinc } else { acc.a / acc.nk as f64 };
        let g = acc.y.iter().map(|y| *y / acc.n as f64 / sinc / u).collect();
        let gs = acc.ys.iter().map(|y| *y / acc.nk as f64 / u).collect();
        let t = (cfg.inject == Inject::Loop).then(|| -acc.b / acc.a);
        let p = Point { f_req, f, k, m, iters, res, u, g, gs, t, clipped: sys.ctl.as_ref().map_or(0, |c| c.clipped), rho };
        progress(&p);
        pts.push(p);
    }
    Ok(pts)
}

/// 写 CSV：f_req,f,k,m,iters,res,clipped, 每个输出 名.re 名.im 名.db 名.deg、名@tk.…，环路再加 T.…
pub fn write_csv(path: &str, outs: &[String], pts: &[Point]) -> Result<(), String> {
    let mut s = String::from("f_req,f,k,m,iters,res,clipped,rho");
    let cols = |s: &mut String, n: &str| {
        for q in ["re", "im", "db", "deg"] {
            s.push_str(&format!(",{n}.{q}"));
        }
    };
    for o in outs {
        cols(&mut s, o);
    }
    for o in outs {
        cols(&mut s, &format!("{o}@tk"));
    }
    let has_t = pts.iter().any(|p| p.t.is_some());
    if has_t {
        cols(&mut s, "T");
    }
    s.push('\n');
    let val = |s: &mut String, v: Cx| s.push_str(&format!(",{:e},{:e},{:.6},{:.4}", v.re, v.im, v.db(), v.deg()));
    for p in pts {
        s.push_str(&format!("{:e},{:e},{},{},{},{:e},{},{:.9}", p.f_req, p.f, p.k, p.m, p.iters, p.res, p.clipped, p.rho));
        for v in p.g.iter().chain(&p.gs) {
            val(&mut s, *v);
        }
        if has_t {
            val(&mut s, p.t.unwrap_or_default());
        }
        s.push('\n');
    }
    std::fs::write(path, s).map_err(|e| tr!("写 {path}：{e}", "cannot write {path}: {e}"))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::ac::cx::{csolve, J};

    /// 同步 buck 12 V、D = 0.4、100 kHz；上下管 Ron 相等、死区 0（平均模型精确，docs/ac.md §1.5）
    pub const BUCK: &str = "V Vin vin 0 12
M Q1 vin sw gate=GH ron=10m rd=10m vf=0.7
M Q2 sw 0 gate=GL ron=10m rd=10m vf=0.7
L L1 sw x 22u
R RL x vo 20m
R Rc vo c 20m
C C1 c 0 100u
R Rload vo 0 2
GATE GH ext
GATE GL ext
";
    pub const BUCK_P: (f64, f64, f64, f64, f64, f64, f64, f64) = (12.0, 0.4, 22e-6, 20e-3, 100e-6, 20e-3, 2.0, 10e-3); // Vin D L rL C rc R ron

    /// buck 平均模型：开关节点电压 → (v(vo), i(L1)) 的传函（手写阻抗网络）
    pub fn buck_h(f: f64) -> (Cx, Cx) {
        let (_, _, l, rl, c, rc, r, ron) = BUCK_P;
        let s = J * (2.0 * PI * f);
        let zc = Cx::real(rc) + (s * c).inv();
        let zp = zc * r / (zc + Cx::real(r));
        let zs = Cx::real(ron + rl) + s * l;
        let i = (zs + zp).inv();
        (zp * i, i)
    }

    pub fn buck_cfg(inject: Inject, amp: f64, freqs: &[f64]) -> Cfg {
        Cfg {
            netlist: BUCK.into(),
            period: Some(10e-6),
            pwm: Some(PwmCfg { gh: "GH".into(), gl: Some("GL".into()), dead: 0.0, d: BUCK_P.1, natural: true, dmin: 0.0, dmax: 1.0 }),
            inject,
            amp,
            outs: vec!["v(vo)".into(), "i(L1)".into()],
            freqs: freqs.to_vec(),
            ..Default::default()
        }
    }

    fn rel(a: Cx, b: Cx) -> f64 {
        (a - b).abs() / b.abs()
    }

    #[test]
    fn snap_freq_basic() {
        assert_eq!(snap_freq(1e3, 100e3, 2e-3, 20000).unwrap(), (1, 100));
        let (k, m) = snap_freq(37e3, 100e3, 2e-3, 20000).unwrap();
        assert!((k as f64 * 100e3 / m as f64 - 37e3).abs() <= 2e-3 * 37e3 && 2 * k < m);
        assert!(snap_freq(60e3, 100e3, 2e-3, 20000).is_err());
        assert!(snap_freq(1.0, 100e3, 2e-3, 20000).is_err());
    }

    #[test]
    fn inject_source_rewrites_one_line() {
        let n = inject_source(BUCK, "Vin", 0.1, 1e3, 30.0).unwrap();
        assert!(n.lines().next().unwrap().starts_with("V Vin vin 0 12 amp=1e-1 f=1e3 ph=3e1"));
        assert!(inject_source(BUCK, "Vx", 0.1, 1e3, 0.0).is_err());
        assert!(inject_source(&n, "Vin", 0.1, 1e3, 0.0).is_err());
    }

    /// 同步 buck 开环 Gvd：和平均模型 Vin·H(jω) 在 fs/2 以下逐点比，复数相对误差 ≤ 1e-5（理由见 docs/ac.md §1.5）
    #[test]
    fn buck_gvd_exact_to_averaged() {
        let fr = [300.0, 2e3, 3.4e3, 1e4, 3e4, 4.5e4];
        let pts = run(&buck_cfg(Inject::Duty, 1e-3, &fr), |_| {}).unwrap();
        for p in &pts {
            let (hv, hi) = buck_h(p.f);
            let (ev, ei) = (rel(p.g[0], hv * BUCK_P.0), rel(p.g[1], hi * BUCK_P.0));
            eprintln!("buck Gvd f={:.1} v(vo) {:.3} dB {:.2}° 误差 {ev:.2e}；i(L1) 误差 {ei:.2e}；迭代 {}", p.f, p.g[0].db(), p.g[0].deg(), p.iters);
            assert!(ev < 1e-5 && ei < 1e-5, "f={} Gvd={:?} 平均模型 {:?}", p.f, p.g[0], hv * BUCK_P.0);
            assert_eq!(p.clipped, 0);
        }
    }

    /// 同步 buck 输入到输出 Gvg = D·H(jω)（电源注入，同样精确）
    #[test]
    fn buck_gvg_exact_to_averaged() {
        let pts = run(&buck_cfg(Inject::Source("Vin".into()), 0.05, &[500.0, 3e3, 2e4]), |_| {}).unwrap();
        for p in &pts {
            let (hv, _) = buck_h(p.f);
            let e = rel(p.g[0], hv * BUCK_P.1);
            eprintln!("buck Gvg f={:.1} 误差 {e:.2e}", p.f);
            assert!(e < 1e-5, "f={} Gvg={:?} 平均模型 {:?}", p.f, p.g[0], hv * BUCK_P.1);
        }
    }

    /// 同步 boost 12 V、D = 0.5、100 kHz
    pub const BOOST: &str = "V Vin vin 0 12
L L1 vin x 1m
R RL x sw 50m
M Q1 sw 0 gate=GH ron=20m rd=20m vf=0.7
M Q2 o sw gate=GL ron=20m rd=20m vf=0.7
R Rc o c 20m
C C1 c 0 100u
R Rload o 0 24
GATE GH ext
GATE GL ext
";

    /// boost 平均模型（手写非线性方程，数值线性化）：返回 (v(o), i(L1)) 对 d 的传函
    pub fn boost_avg(f: f64) -> (Cx, Cx) {
        let (vin, l, rl, ron, c, rc, r, d0) = (12.0, 1e-3, 50e-3, 20e-3, 100e-6, 20e-3, 24.0, 0.5);
        let vo = |x: [f64; 2], d: f64| r / (r + rc) * (x[1] + rc * (1.0 - d) * x[0]);
        let fx = |x: [f64; 2], d: f64| {
            let v = vo(x, d);
            [(vin - (rl + ron) * x[0] - (1.0 - d) * v) / l, (v - x[1]) / rc / c]
        };
        // 工作点：牛顿（有限差分雅可比）
        let mut x = [2.0, 24.0];
        let jac = |x: [f64; 2], d: f64| {
            let mut a = [[0.0; 2]; 2];
            for j in 0..2 {
                let h = 1e-6 * x[j].abs().max(1.0);
                let (mut xp, mut xm) = (x, x);
                xp[j] += h;
                xm[j] -= h;
                let (fp, fm) = (fx(xp, d), fx(xm, d));
                for i in 0..2 {
                    a[i][j] = (fp[i] - fm[i]) / (2.0 * h);
                }
            }
            a
        };
        for _ in 0..50 {
            let f0 = fx(x, d0);
            let a = jac(x, d0);
            let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
            x[0] -= (a[1][1] * f0[0] - a[0][1] * f0[1]) / det;
            x[1] -= (-a[1][0] * f0[0] + a[0][0] * f0[1]) / det;
        }
        let a = jac(x, d0);
        let h = 1e-7;
        let (fp, fm) = (fx(x, d0 + h), fx(x, d0 - h));
        let b = [(fp[0] - fm[0]) / (2.0 * h), (fp[1] - fm[1]) / (2.0 * h)];
        let mut cv = [0.0; 2];
        for j in 0..2 {
            let hh = 1e-6 * x[j].abs().max(1.0);
            let (mut xp, mut xm) = (x, x);
            xp[j] += hh;
            xm[j] -= hh;
            cv[j] = (vo(xp, d0) - vo(xm, d0)) / (2.0 * hh);
        }
        let dv = (vo(x, d0 + h) - vo(x, d0 - h)) / (2.0 * h);
        let s = J * (2.0 * PI * f);
        let m = vec![s - Cx::real(a[0][0]), Cx::real(-a[0][1]), Cx::real(-a[1][0]), s - Cx::real(a[1][1])];
        let dx = csolve(m, 2, vec![Cx::real(b[0]), Cx::real(b[1])]).unwrap();
        (dx[0] * cv[0] + dx[1] * cv[1] + Cx::real(dv), dx[0])
    }

    /// 同步 boost 开环 Gvd、Gid：fs/10 以内和平均模型比，幅值 ≤ 3 %、相位 ≤ 3°（平均模型本身的近似，docs/ac.md §1.5）
    #[test]
    fn boost_gvd_near_averaged() {
        let cfg = Cfg {
            netlist: BOOST.into(),
            period: Some(10e-6),
            pwm: Some(PwmCfg { gh: "GH".into(), gl: Some("GL".into()), dead: 0.0, d: 0.5, natural: true, dmin: 0.0, dmax: 1.0 }),
            outs: vec!["v(o)".into(), "i(L1)".into()],
            freqs: vec![200.0, 600.0, 2e3, 5e3, 1e4],
            ..Default::default()
        };
        let pts = run(&cfg, |_| {}).unwrap();
        for p in &pts {
            let (gv, gi) = boost_avg(p.f);
            for (got, want, nm) in [(p.g[0], gv, "v(o)"), (p.g[1], gi, "i(L1)")] {
                let dm = (got.abs() / want.abs() - 1.0).abs();
                let dp = ((got / want).deg()).abs();
                eprintln!("boost {nm} f={:.1} {:.3} dB {:.2}° 平均模型 {:.3} dB {:.2}° 幅差 {:.2} % 相差 {dp:.2}°",
                    p.f, got.db(), got.deg(), want.db(), want.deg(), dm * 100.0);
                assert!(dm < 0.03 && dp < 3.0, "boost {nm} f={}", p.f);
            }
        }
    }
}
