// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 第 2 层：周期小信号模型（docs/ac.md §2）。
//!
//! 一个开关周期的状态映射雅可比 Φ、占空比灵敏度 Γ、各输出区间平均的灵敏度（中心差分），
//! 由线性周期系统的稳态解直接算频率响应，不再逐频点仿真。

use super::cx::{csolve, Cx};
use super::sweep::{base_period, bin_sinc, make_ctl, probe_idx, Cfg, Inject, Point};
use super::sys::{spectral_radius, Pt, Rec, Sys};
use crate::circuit::Circuit;
use crate::dmat::DMat;
use crate::sim::{from_ticks, to_ticks, Sim};
use std::f64::consts::PI;

/// 线性周期模型
#[derive(Clone, Debug)]
pub struct LinModel {
    /// 周期（s）、周期刻度、区间数
    pub period: f64,
    pub period_tk: i64,
    pub samples: usize,
    pub natural: bool,
    /// 稳态关断时刻（相对周期起点，s）
    pub t_off: f64,
    pub nd: usize,
    /// Φ（nd×nd 行主序）、Γ（nd）
    pub phi: Vec<f64>,
    pub gam: Vec<f64>,
    /// 每个输出：区间平均对初态的灵敏度（S×nd 行主序）、对占空比的灵敏度（S）、周期起点采样对初态的灵敏度（nd）
    pub psi: Vec<Vec<f64>>,
    pub hy: Vec<Vec<f64>>,
    pub c0: Vec<Vec<f64>>,
    /// 区间中点（相对周期起点，s）
    pub tmid: Vec<f64>,
}

/// 记录一个周期：周期起点各输出、各区间平均
struct Cap {
    outs: Vec<usize>,
    start: Vec<f64>,
    bins: Vec<f64>,
}

impl Rec for Cap {
    fn clear(&mut self) {
        self.start.clear();
        self.bins.clear();
    }
    fn at(&mut self, sim: &mut Sim, pt: Pt, vals: &[f64]) {
        match pt {
            Pt::Start(_) => self.start = self.outs.iter().map(|&o| sim.probe_val(o)).collect(),
            Pt::Bin(..) => self.bins.extend_from_slice(vals),
            Pt::Ctl(..) => {}
        }
    }
}

/// 从稳态快照起跑一个周期：初态加 dz、占空比加 dd。返回 (记录, 周期末状态)
fn one_period(sys: &mut Sys, snap: &super::sys::Snap, dz: Option<(usize, f64)>, dd: f64) -> Result<(Cap, Vec<f64>), String> {
    sys.restore(snap);
    if let Some((j, d)) = dz {
        let mut z = sys.z();
        z[j] += d;
        sys.set_z(&z)?;
    }
    sys.ctl.as_mut().unwrap().d0 += dd;
    let mut cap = Cap { outs: sys.outs.clone(), start: vec![], bins: vec![] };
    sys.period_run(&mut cap)?;
    Ok((cap, sys.z()))
}

impl LinModel {
    pub fn build(cfg: &Cfg) -> Result<Self, String> {
        if cfg.inject != Inject::Duty || cfg.pwm.is_none() || cfg.ctl.is_some() {
            return Err(tr!("第 2 层只做开环占空比输入：要 pwm、inject duty、不带 ctl", "lin only handles an open-loop duty input: it needs pwm and inject duty, without ctl"));
        }
        let c = Circuit::parse(&cfg.netlist)?;
        super::sweep::no_lines(&c)?;
        let pt = to_ticks(base_period(&c, cfg.period)?);
        let outs: Vec<usize> = cfg.outs.iter().map(|o| probe_idx(&c, o)).collect::<Result<_, _>>()?;
        let mut sys = Sys::new(&c, pt, cfg.samples, make_ctl(&c, cfg, pt)?)?;
        sys.outs = outs.clone();
        sys.pss(cfg.warm, cfg.tol)?;
        let snap = sys.snap();
        let nd = sys.nd();
        if sys.nz() != nd {
            return Err(crate::cli::report::suspect(tr!("内部：开环 PWM 不该有控制器状态", "internal error: open-loop PWM should have no controller state")));
        }
        let z0 = sys.z();
        let zmax = z0.iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-9);
        let (no, ns) = (outs.len(), cfg.samples);
        let mut phi = vec![0.0; nd * nd];
        let mut psi = vec![vec![0.0; ns * nd]; no];
        let mut c0 = vec![vec![0.0; nd]; no];
        for j in 0..nd {
            let dx = 1e-6 * z0[j].abs().max(1e-3 * zmax);
            let (cp, zp) = one_period(&mut sys, &snap, Some((j, dx)), 0.0)?;
            let (cm, zm) = one_period(&mut sys, &snap, Some((j, -dx)), 0.0)?;
            for i in 0..nd {
                phi[i * nd + j] = (zp[i] - zm[i]) / (2.0 * dx);
            }
            for o in 0..no {
                c0[o][j] = (cp.start[o] - cm.start[o]) / (2.0 * dx);
                for b in 0..ns {
                    psi[o][b * nd + j] = (cp.bins[b * no + o] - cm.bins[b * no + o]) / (2.0 * dx);
                }
            }
        }
        // 占空比：边沿按刻度取整，分母用实际实现的偏移
        let d0 = sys.ctl.as_ref().unwrap().d0;
        let dd = 1e-5;
        let off = |d: f64| (d * pt as f64).round();
        let dd_eff = (off(d0 + dd) - off(d0 - dd)) / (2.0 * pt as f64);
        if dd_eff <= 0.0 {
            return Err(tr!("周期刻度太少，占空比差分分辨不出", "too few time ticks per period to resolve the duty perturbation"));
        }
        let (cp, zp) = one_period(&mut sys, &snap, None, dd)?;
        let (cm, zm) = one_period(&mut sys, &snap, None, -dd)?;
        let gam: Vec<f64> = (0..nd).map(|i| (zp[i] - zm[i]) / (2.0 * dd_eff)).collect();
        let hy: Vec<Vec<f64>> = (0..no)
            .map(|o| (0..ns).map(|b| (cp.bins[b * no + o] - cm.bins[b * no + o]) / (2.0 * dd_eff)).collect())
            .collect();
        let nsi = ns as i64;
        // 区间和 Sys::period_run 同一划分；中点用 f64 算，避免 (ta+tb)/2 的整数截断
        let tmid: Vec<f64> = (0..nsi).map(|i| 0.5 * (from_ticks(i * pt / nsi) + from_ticks((i + 1) * pt / nsi))).collect();
        Ok(LinModel {
            period: from_ticks(pt),
            period_tk: pt,
            samples: ns,
            natural: cfg.pwm.as_ref().unwrap().natural,
            t_off: from_ticks(off(d0) as i64),
            nd,
            phi,
            gam,
            psi,
            hy,
            c0,
            tmid,
        })
    }

    /// 输入相位因子 φ_in 和 p₀ = (e^{jωT} I − Φ)⁻¹ Γ φ_in
    fn p0(&self, w: f64) -> (Cx, Vec<Cx>) {
        let nd = self.nd;
        let fin = if self.natural { Cx::cis(w * self.t_off) } else { Cx::real(1.0) };
        let z = Cx::cis(w * self.period);
        let mut a = vec![Cx::default(); nd * nd];
        for i in 0..nd {
            for j in 0..nd {
                a[i * nd + j] = Cx::real(-self.phi[i * nd + j]);
            }
            a[i * nd + i] += z;
        }
        let rhs: Vec<Cx> = self.gam.iter().map(|&g| fin * g).collect();
        (fin, csolve(a, nd, rhs).expect("e^{jωT} is an eigenvalue of Φ (unstable or undamped steady state)"))
    }

    /// 频率 f 处 (各输出连续分量 / U, 各输出周期起点采样 / U)，U = 占空比注入
    pub fn eval(&self, f: f64) -> (Vec<Cx>, Vec<Cx>) {
        let w = 2.0 * PI * f;
        let (fin, p0) = self.p0(w);
        let nd = self.nd;
        let sinc = bin_sinc(w, self.period_tk, self.samples);
        let mut g = vec![];
        let mut gs = vec![];
        for o in 0..self.psi.len() {
            let mut y = Cx::default();
            for b in 0..self.samples {
                let row = &self.psi[o][b * nd..(b + 1) * nd];
                let mut v = fin * self.hy[o][b];
                for j in 0..nd {
                    v += p0[j] * row[j];
                }
                y += v * Cx::cis(-w * self.tmid[b]);
            }
            g.push(y / (self.samples as f64 * sinc));
            gs.push((0..nd).fold(Cx::default(), |acc, j| acc + p0[j] * self.c0[o][j]));
        }
        (g, gs)
    }
}

/// 按配置建模型并在 cfg.freqs 上求值（不吸附频率）
pub fn run(cfg: &Cfg) -> Result<Vec<Point>, String> {
    let m = LinModel::build(cfg)?;
    let fs = 1.0 / m.period;
    let rho = spectral_radius(&DMat { r: m.nd, c: m.nd, a: m.phi.clone() });
    cfg.freqs
        .iter()
        .map(|&f| {
            if !(f > 0.0 && f < fs / 2.0) {
                return Err(tr!("频率 {f} Hz 要在 (0, fs/2) 之间", "frequency {f} Hz must be in (0, fs/2)"));
            }
            let (g, gs) = m.eval(f);
            Ok(Point { f_req: f, f, k: 0, m: 0, iters: 0, res: 0.0, u: Cx::real(1.0), g, gs, t: None, clipped: 0, rho })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ac::sweep::tests::{boost_avg, buck_cfg, buck_h, BOOST, BUCK_P};
    use crate::ac::sweep::{self, PwmCfg};

    fn rel(a: Cx, b: Cx) -> f64 {
        (a - b).abs() / b.abs()
    }

    /// 第 2 层和第 1 层逐点核对（同一实际频率），门限 1e-4（docs/ac.md §2.2）
    fn cross_check(cfg: &Cfg, tag: &str) {
        let pts = sweep::run(cfg, |_| {}).unwrap();
        let mut c2 = cfg.clone();
        c2.freqs = pts.iter().map(|p| p.f).collect();
        let lin = run(&c2).unwrap();
        for (a, b) in pts.iter().zip(&lin) {
            for o in 0..cfg.outs.len() {
                let (e, es) = (rel(b.g[o], a.g[o]), rel(b.gs[o], a.gs[o]));
                eprintln!("{tag} {} f={:.1}：连续 {:.3} dB {:.2}° 差 {e:.2e}；@tk 差 {es:.2e}", cfg.outs[o], a.f, b.g[o].db(), b.g[o].deg());
                assert!(e < 1e-4 && es < 1e-4, "{tag} {} f={} 第 1 层 {:?}/{:?} 第 2 层 {:?}/{:?}", cfg.outs[o], a.f, a.g[o], a.gs[o], b.g[o], b.gs[o]);
            }
        }
    }

    #[test]
    fn lin_matches_sweep_buck_natural() {
        cross_check(&buck_cfg(Inject::Duty, 1e-3, &[300.0, 3.4e3, 1e4, 3e4, 4.5e4]), "buck 自然");
    }

    #[test]
    fn lin_matches_sweep_buck_regular() {
        let mut cfg = buck_cfg(Inject::Duty, 1e-3, &[300.0, 3.4e3, 1e4, 3e4, 4.5e4]);
        cfg.pwm.as_mut().unwrap().natural = false;
        cross_check(&cfg, "buck 规则");
    }

    #[test]
    fn lin_matches_sweep_boost() {
        let cfg = Cfg {
            netlist: BOOST.into(),
            period: Some(10e-6),
            pwm: Some(PwmCfg { gh: "GH".into(), gl: Some("GL".into()), dead: 0.0, d: 0.5, natural: true, dmin: 0.0, dmax: 1.0 }),
            outs: vec!["v(o)".into(), "i(L1)".into()],
            freqs: vec![200.0, 2e3, 1e4, 3e4, 4.5e4],
            ..Default::default()
        };
        cross_check(&cfg, "boost");
        // 顺带：低频段和平均模型（近似参照，门限同第 1 层）
        let lin = run(&Cfg { freqs: vec![600.0, 5e3], ..cfg }).unwrap();
        for p in &lin {
            let (gv, _) = boost_avg(p.f);
            assert!((p.g[0].abs() / gv.abs() - 1.0).abs() < 0.03 && (p.g[0] / gv).deg().abs() < 3.0);
        }
    }

    /// 同步 buck：第 2 层和平均模型（精确参照）直接比，门限 1e-5
    #[test]
    fn lin_buck_exact_to_averaged() {
        let lin = run(&buck_cfg(Inject::Duty, 1e-3, &[100.0, 1e3, 3.4e3, 2e4, 4.9e4])).unwrap();
        for p in &lin {
            let (hv, hi) = buck_h(p.f);
            let (ev, ei) = (rel(p.g[0], hv * BUCK_P.0), rel(p.g[1], hi * BUCK_P.0));
            eprintln!("buck 第 2 层 f={:.1} 误差 v {ev:.2e} i {ei:.2e}", p.f);
            assert!(ev < 1e-5 && ei < 1e-5, "f={}", p.f);
        }
    }
}
