// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 求解：牛顿迭代 + TR-BDF2 变步长。
//!
//! TR-BDF2 一步分两段：先梯形到 t+γh，再 BDF2 到 t+h。两段用同一个雅可比系数；
//! 二阶、L 稳定，开关沿之后不会像梯形法那样来回假振荡。误差用电荷 / 磁链的三阶项估。

use super::expr::exp_limit;
use super::lu::Lu;
use super::net::{Charge, Circuit, Diode};

/// 给定起点时电感旁边的电阻（Ω）、定电压用的电导（S）
const IC_R: f64 = 1e6;
const IC_G: f64 = 1e5;
/// 从给定起点出发的第一小步（s）
const START: f64 = 1e-14;

const GAMMA: f64 = 2.0 - std::f64::consts::SQRT_2;

#[derive(Clone, Debug)]
pub struct Opt {
    pub reltol: f64,
    pub vntol: f64,
    pub abstol: f64,
    pub chgtol: f64,
    pub gmin: f64,
}

impl Default for Opt {
    fn default() -> Self {
        Opt { reltol: 1e-3, vntol: 1e-6, abstol: 1e-9, chgtol: 1e-14, gmin: 1e-12 }
    }
}

#[derive(Default, Debug)]
pub struct Stats {
    pub steps: usize,
    pub newton: usize,
    pub rej_err: usize,
    pub rej_conv: usize,
}

pub struct Sim {
    pub c: Circuit,
    pub o: Opt,
    pub st: Stats,
    /// 打印每次迭代（查不收敛用）
    pub trace: bool,
    n: usize,
    lu: Lu,
    a: Vec<f64>,
    pat: Vec<bool>,
    f: Vec<f64>,
    q: Vec<f64>,
    dx: Vec<f64>,
    grad: Vec<f64>,
    dmem: Vec<f64>,
    scale: f64,
    /// 只在求起点时起作用：电感（支路下标）的电流、两节点之间的电压
    pub ic_i: Vec<(usize, f64)>,
    pub ic_v: Vec<(Option<usize>, Option<usize>, f64)>,
    /// 各未知量的大概值，求起点从这里出发；空 = 全 0
    pub guess: Vec<f64>,
}

/// 二极管：(电流, 电导, 电荷, 电容)
fn diode(d: &Diode, v: f64, mem: &mut f64, lim: &mut bool) -> (f64, f64, f64, f64) {
    let u = v / d.nvt;
    let l = exp_limit(u, *mem).min(600.0);
    *mem = l;
    if l != u {
        *lim = true;
    }
    let e = l.exp();
    let (mut i, mut g) = (d.is * (e * (1.0 + u - l) - 1.0), d.is * e / d.nvt);
    let (id, gd) = (i, g);
    if d.bv.is_finite() && v < 0.0 {
        let w = (-(d.bv + v) / d.nvb).min(60.0);
        let b = d.ibv * w.exp();
        i -= b;
        g += if w < 60.0 { b / d.nvb } else { 0.0 };
    }
    let (q, c) = if d.cjo <= 0.0 {
        (0.0, 0.0)
    } else if v < d.fc * d.vj {
        let s = 1.0 - v / d.vj;
        let p = s.powf(-d.m);
        (d.cjo * d.vj / (1.0 - d.m) * (1.0 - s * p), d.cjo * p)
    } else {
        let (f1, f2, f3) = (d.vj / (1.0 - d.m) * (1.0 - (1.0 - d.fc).powf(1.0 - d.m)), (1.0 - d.fc).powf(1.0 + d.m), 1.0 - d.fc * (1.0 + d.m));
        let x = d.fc * d.vj;
        (d.cjo * (f1 + (f3 * (v - x) + d.m / (2.0 * d.vj) * (v * v - x * x)) / f2), d.cjo / f2 * (f3 + d.m * v / d.vj))
    };
    (i, g, q + d.tt * id, c + d.tt * gd)
}

impl Sim {
    pub fn new(c: Circuit, o: Opt) -> Sim {
        let n = c.names.len();
        Sim {
            n,
            lu: Lu::default(),
            a: vec![0.0; n * n],
            pat: vec![false; n * n],
            f: vec![0.0; n],
            q: vec![0.0; c.charges.len()],
            dx: vec![0.0; n],
            grad: vec![],
            dmem: vec![0.0; c.diodes.len()],
            scale: 1.0,
            ic_i: c.ic_i.clone(),
            ic_v: c.ic_v.clone(),
            guess: vec![],
            st: Stats::default(),
            trace: std::env::var("OHMSEEK_SPICE_TRACE").is_ok_and(|v| v == "2"),
            c,
            o,
        }
    }

    fn jac(a: &mut [f64], pat: &mut [bool], n: usize, r: usize, c: usize, v: f64) {
        a[r * n + c] += v;
        pat[r * n + c] = true;
    }

    /// 残差 f、雅可比 a、电荷 q。电荷的导数 q̇ = alpha·q + hist。返回有没有 exp 被限幅
    fn eval(&mut self, x: &[f64], t: f64, alpha: f64, hist: &[f64], gmin: f64) -> bool {
        let n = self.n;
        let (a, pat, f) = (&mut self.a, &mut self.pat, &mut self.f);
        a.fill(0.0);
        f.fill(0.0);
        let mut lim = false;
        for &(r, c, v) in &self.c.g {
            f[r] += v * x[c];
            Self::jac(a, pat, n, r, c, v);
        }
        for i in 0..n {
            let g = if self.c.is_v[i] { gmin } else { 0.0 };
            // 求起点时 gmin 先放大再逐级减小，放大的那部分把电压往猜测值拉
            f[i] += g * x[i] - if g > self.o.gmin { self.guess.get(i).map_or(0.0, |v| (g - self.o.gmin) * v) } else { 0.0 };
            Self::jac(a, pat, n, i, i, g);
        }
        if alpha == 0.0 {
            // 电感当电流源（并一个大电阻，几只串在一起也解得出），给定的电压当小内阻电压源
            for &(k, i0) in &self.ic_i {
                f[k] += IC_R * (i0 - x[k]);
                Self::jac(a, pat, n, k, k, -IC_R);
            }
            for &(p, m, v0) in &self.ic_v {
                let v = |y: Option<usize>| y.map_or(0.0, |y| x[y]);
                let i = IC_G * (v(p) - v(m) - v0);
                for (y, s) in [(p, 1.0), (m, -1.0)] {
                    if let Some(y) = y {
                        f[y] += s * i;
                        for (z, r) in [(p, 1.0), (m, -1.0)] {
                            if let Some(z) = z {
                                Self::jac(a, pat, n, y, z, s * r * IC_G);
                            }
                        }
                    }
                }
            }
        }
        for (w, wv) in self.c.vw.iter().map(|&(b, k)| (b, k)) {
            f[w] -= self.c.waves[wv].1.at(t) * self.scale;
        }
        for &(p, m, k) in &self.c.iw {
            let i = self.c.waves[k].1.at(t) * self.scale;
            for (y, s) in [(p, 1.0), (m, -1.0)] {
                if let Some(y) = y {
                    f[y] += s * i;
                }
            }
        }
        for k in 0..self.c.isrc.len() {
            let (p, m, e) = self.c.isrc[k];
            let tp = &mut self.c.tapes[e];
            let v = tp.eval(x, t, &mut lim, Some(&mut self.grad));
            for (y, s) in [(p, 1.0), (m, -1.0)] {
                if let Some(y) = y {
                    f[y] += s * v;
                    for (&c, &g) in tp.vars.iter().zip(&self.grad) {
                        Self::jac(a, pat, n, y, c as usize, s * g);
                    }
                }
            }
        }
        for k in 0..self.c.vsrc.len() {
            let (b, e) = self.c.vsrc[k];
            let tp = &mut self.c.tapes[e];
            f[b] -= tp.eval(x, t, &mut lim, Some(&mut self.grad));
            for (&c, &g) in tp.vars.iter().zip(&self.grad) {
                Self::jac(a, pat, n, b, c as usize, -g);
            }
        }
        let df = |y: Option<usize>| y.map_or(0.0, |y| x[y]);
        for k in 0..self.c.charges.len() {
            match &self.c.charges[k] {
                Charge::Cap(p, m, c) => {
                    self.q[k] = c * (df(*p) - df(*m));
                    let qd = alpha * self.q[k] + hist[k];
                    for (y, s) in [(*p, 1.0), (*m, -1.0)] {
                        if let Some(y) = y {
                            f[y] += s * qd;
                            for (z, r) in [(*p, 1.0), (*m, -1.0)] {
                                if let Some(z) = z {
                                    Self::jac(a, pat, n, y, z, s * r * alpha * c);
                                }
                            }
                        }
                    }
                }
                Charge::Expr(p, m, e) => {
                    let (p, m) = (*p, *m);
                    let tp = &mut self.c.tapes[*e];
                    self.q[k] = tp.eval(x, t, &mut lim, Some(&mut self.grad));
                    let qd = alpha * self.q[k] + hist[k];
                    for (y, s) in [(p, 1.0), (m, -1.0)] {
                        if let Some(y) = y {
                            f[y] += s * qd;
                            for (&c, &g) in tp.vars.iter().zip(&self.grad) {
                                Self::jac(a, pat, n, y, c as usize, s * alpha * g);
                            }
                        }
                    }
                }
                Charge::Flux(r, v) => {
                    self.q[k] = v.iter().map(|&(i, l)| l * x[i]).sum();
                    f[*r] -= alpha * self.q[k] + hist[k];
                    for &(i, l) in v {
                        Self::jac(a, pat, n, *r, i, -alpha * l);
                    }
                }
                Charge::Diode(d) => {
                    let d_ = &self.c.diodes[*d];
                    let (i, g, q, c) = diode(d_, df(d_.p) - df(d_.n), &mut self.dmem[*d], &mut lim);
                    self.q[k] = q;
                    let (i, g) = (i + alpha * q + hist[k], g + alpha * c);
                    for (y, s) in [(d_.p, 1.0), (d_.n, -1.0)] {
                        if let Some(y) = y {
                            f[y] += s * i;
                            for (z, r) in [(d_.p, 1.0), (d_.n, -1.0)] {
                                if let Some(z) = z {
                                    Self::jac(a, pat, n, y, z, s * r * g);
                                }
                            }
                        }
                    }
                }
            }
        }
        lim
    }

    fn tol(&self, i: usize, a: f64, b: f64) -> f64 {
        self.o.reltol * 0.1 * a.abs().max(b.abs()) + if self.c.is_v[i] { self.o.vntol } else { self.o.abstol }
    }

    /// 牛顿迭代；成功时 x 是解、self.q 是解处的电荷
    fn newton(&mut self, x: &mut [f64], t: f64, alpha: f64, hist: &[f64], gmin: f64, maxit: usize) -> bool {
        let mut prev = f64::INFINITY;
        for it in 0..maxit {
            self.st.newton += 1;
            let lim = self.eval(x, t, alpha, hist, gmin);
            if self.f.iter().any(|v| !v.is_finite()) || !self.lu.factor(&self.a, &self.pat, self.n) {
                return false;
            }
            let (lu, f, dx) = (&mut self.lu, &self.f, &mut self.dx);
            lu.solve_refined(&self.a, f, dx);
            let mut e = 0.0f64;
            // 电荷的末位误差除以步长就是电流噪声，容差不能比它还小，否则步长越缩越不收敛
            let noise = 8.0 * f64::EPSILON * alpha * self.q.iter().fold(0.0f64, |m, q| m.max(q.abs()));
            let w: Vec<f64> = (0..self.n).map(|i| self.tol(i, x[i], x[i] - self.dx[i]) + if self.c.is_v[i] { 0.0 } else { noise }).collect();
            for i in 0..self.n {
                let y = x[i] - self.dx[i];
                if !y.is_finite() {
                    return false;
                }
                e = e.max(self.dx[i].abs() / w[i]);
            }
            if self.trace {
                let mut o: Vec<usize> = (0..self.n).collect();
                o.sort_by(|&i, &j| (self.dx[j].abs() / w[j]).total_cmp(&(self.dx[i].abs() / w[i])));
                let top: Vec<String> = o[..o.len().min(5)].iter().map(|&i| format!("{}={:.6e}({:+.1e})", self.c.names[i], x[i], -self.dx[i])).collect();
                eprintln!("  α{alpha:.1e} it{it} err{e:.1e} lim{lim} {}", top.join(" "));
            }
            // 模型公式有折点时会在两边来回跳：按老雅可比试算下一步的修正量，没变小就把步子减半
            let mut k = 1.0;
            if it > 7 && e > 1.0 && e > 0.3 * prev && !(it > 12 && e <= 10.0) {
                let x0 = x.to_vec();
                let d = self.dx.clone();
                for _ in 0..8 {
                    for i in 0..self.n {
                        x[i] = x0[i] - k * d[i];
                    }
                    let lim = self.eval(x, t, alpha, hist, gmin);
                    self.lu.solve(&self.f, &mut self.dx);
                    let e1 = self.dx.iter().zip(&w).fold(0.0f64, |m, (d, w)| m.max(d.abs() / w));
                    if lim || e1 <= (1.0 - 0.25 * k) * e {
                        break;
                    }
                    k *= 0.5;
                }
                prev = e;
                continue;
            }
            for (x, d) in x.iter_mut().zip(&self.dx) {
                *x -= d;
            }
            prev = e;
            // 迭代多次后停在容差附近不动，也是噪声（此时误差仍不超过 reltol）
            if (e <= 1.0 || (it > 12 && e <= 10.0)) && !lim {
                self.eval(x, t, alpha, hist, gmin);
                return true;
            }
        }
        false
    }

    /// 一次静态求解。电流没有去处时电压、电流会飞到天文数字，那里公式也可能碰巧收敛，不算数
    fn settle(&mut self, x: &mut [f64], t: f64, h: &[f64], gmin: f64) -> bool {
        self.newton(x, t, 0.0, h, gmin, 150) && x.iter().all(|x| x.abs() < 1e7)
    }

    /// 静态工作点：直接 → gmin 逐级减 → 电源逐级加
    pub fn op(&mut self, t: f64, x0: &[f64]) -> Result<Vec<f64>, String> {
        let h = vec![0.0; self.c.charges.len()];
        let g = self.o.gmin;
        let mut x = x0.to_vec();
        // 给了猜测值就从大 gmin 起：直接解的话，管子内部节点还没到位，电流没有去处，第一步就飞走
        if self.guess.is_empty() && self.settle(&mut x, t, &h, g) {
            return Ok(x);
        }
        for from in if self.guess.is_empty() { [1e-2, 1.0] } else { [1.0, 1e-2] } {
            x = x0.to_vec();
            let (mut gm, mut ok) = (from, true);
            let mut r = 10.0f64;
            let mut last = x.clone();
            let mut good = f64::INFINITY;
            while ok {
                if self.settle(&mut x, t, &h, gm) {
                    if gm <= g {
                        return Ok(x);
                    }
                    last.copy_from_slice(&x);
                    good = gm;
                    gm = (gm / r).max(g);
                } else {
                    r = r.sqrt();
                    ok = r > 1.05 && good.is_finite();
                    x.copy_from_slice(&last);
                    gm = good / r;
                }
            }
        }
        if !self.guess.is_empty() {
            x = x0.to_vec();
            if self.settle(&mut x, t, &h, g) {
                return Ok(x);
            }
        }
        x = vec![0.0; self.n];
        let (mut s, mut ds) = (0.0, 0.1);
        let mut last = x.clone();
        while ds > 1e-4 {
            self.scale = f64::min(s + ds, 1.0);
            if self.settle(&mut x, t, &h, g) {
                if self.scale >= 1.0 {
                    return Ok(x);
                }
                s = self.scale;
                last.copy_from_slice(&x);
                ds *= 2.0;
            } else {
                x.copy_from_slice(&last);
                ds *= 0.25;
            }
        }
        self.scale = 1.0;
        Err(tr!("静态工作点求不出来（几种起步办法都没收敛）", "no DC operating point was found (none of the starting methods converged)"))
    }

    /// 瞬态。`out(t, x)` 每个接受的时间点调一次
    pub fn tran(&mut self, stop: f64, hmax: f64, mut out: impl FnMut(f64, &[f64])) -> Result<(), String> {
        let nq = self.c.charges.len();
        let mut x = {
            let g = if self.guess.is_empty() { vec![0.0; self.n] } else { self.guess.clone() };
            self.op(0.0, &g)?
        };
        let mut q = self.q.clone();
        let mut qd = vec![0.0; nq];
        if self.trace {
            eprintln!("  OP {}", self.c.names.iter().zip(&x).map(|(n, v)| format!("{n}={v:.4e}")).collect::<Vec<_>>().join(" "));
        }
        if !(self.ic_i.is_empty() && self.ic_v.is_empty()) {
            // 起点是给定的、不是静态工作点：各电荷正在变，用极小的一步求出变化率
            let a = 1.0 / START;
            let hist: Vec<f64> = q.iter().map(|q| -a * q).collect();
            let mut y = x.clone();
            if self.newton(&mut y, 0.0, a, &hist, self.o.gmin, 50) {
                x = y;
                qd = self.q.iter().zip(&q).map(|(n, o)| (n - o) * a).collect();
                q.copy_from_slice(&self.q);
            }
        }
        let (mut t, mut h) = (0.0, hmax * 1e-4);
        let mut hist = vec![0.0; nq];
        let (mut xp, mut tp) = (x.clone(), -1.0);
        out(t, &x);
        let kk = (-3.0 * GAMMA * GAMMA + 4.0 * GAMMA - 2.0) / (12.0 * (2.0 - GAMMA));
        let (a2, b2, c2) = ((2.0 - GAMMA) / (1.0 - GAMMA), 1.0 / (GAMMA * (1.0 - GAMMA)), (1.0 - GAMMA) / GAMMA);
        let mut bp = 0.0;
        while t < stop * (1.0 - 1e-12) {
            if bp <= t {
                bp = self.c.waves.iter().map(|w| w.1.next(t)).fold(stop, f64::min);
            }
            let mut hit = false;
            h = h.min(hmax);
            if t + h >= bp * (1.0 - 1e-14) {
                h = bp - t;
                hit = true;
            } else if t + 2.0 * h > bp {
                h = (bp - t) / 2.0;
            }
            if h < 1e-20 + t * 1e-15 {
                if std::env::var_os("OHMSEEK_SPICE_TRACE").is_some() && !self.trace {
                    self.trace = true;
                    h = 1e-13;
                    continue;
                }
                let i = (0..self.n).max_by(|&i, &j| self.dx[i].abs().total_cmp(&self.dx[j].abs())).unwrap_or(0);
                return Err(tr!("t={t:.9e} 步长缩到头还不收敛，变化最大的是 {}", "no convergence at t={t:.9e} even with the smallest step; the worst signal is {}", self.c.names[i]));
            }
            // 第一段：梯形到 t+γh
            let alpha = 2.0 / (GAMMA * h);
            for k in 0..nq {
                hist[k] = -alpha * q[k] - qd[k];
            }
            let ex = if tp >= 0.0 && h < 3.0 * (t - tp) { GAMMA * h / (t - tp) } else { 0.0 };
            let mut xg: Vec<f64> = x.iter().zip(&xp).map(|(a, b)| a + (a - b) * ex).collect();
            let (gm, it) = (self.o.gmin, 25);
            let mut ok = self.newton(&mut xg, t + GAMMA * h, alpha, &hist, gm, it);
            let (mut qg, mut dg) = (vec![], vec![]);
            let mut x1 = vec![];
            if ok {
                qg = self.q.clone();
                dg = (0..nq).map(|k| alpha * qg[k] + hist[k]).collect();
                for k in 0..nq {
                    hist[k] = (c2 * q[k] - b2 * qg[k]) / h;
                }
                x1 = x.iter().zip(&xg).map(|(a, g)| a + (g - a) / GAMMA).collect();
                let tn = if hit { bp } else { t + h };
                ok = self.newton(&mut x1, tn, a2 / h, &hist, gm, it);
            }
            if !ok {
                self.st.rej_conv += 1;
                h *= 0.2;
                continue;
            }
            let (mut e, mut d1) = (0.0f64, vec![0.0; nq]);
            for k in 0..nq {
                d1[k] = a2 / h * self.q[k] + hist[k];
                let est = 2.0 * kk * h * (qd[k] / GAMMA - dg[k] / (GAMMA * (1.0 - GAMMA)) + d1[k] / (1.0 - GAMMA));
                let tol = self.o.reltol * self.q[k].abs().max(q[k].abs()).max(qg[k].abs()) + self.o.chgtol;
                e = e.max(est.abs() / tol);
            }
            let r = if e > 0.0 { (0.85 * e.powf(-1.0 / 3.0)).clamp(0.1, 5.0) } else { 5.0 };
            if e > 1.5 && h > 1e-16 {
                self.st.rej_err += 1;
                h *= r.min(0.5);
                continue;
            }
            self.st.steps += 1;
            (xp, tp) = (std::mem::replace(&mut x, x1), t);
            t = if hit { bp } else { t + h };
            q.copy_from_slice(&self.q);
            qd = d1;
            out(t, &x);
            h *= r;
            if hit {
                // 拐点之后从小步重新起
                h = h.min(hmax * 1e-3);
                tp = -1.0;
            }
        }
        Ok(())
    }

    /// 直流扫描某个电源；`cap` 给频率时同时算从每个支路看进去的电容（在被扫的源上加 1 V 小信号）
    pub fn dc(&mut self, src: &str, a: f64, b: f64, s: f64, cap: Option<f64>, mut out: impl FnMut(f64, &[f64], &[f64])) -> Result<(), String> {
        let n = ((b - a) / s + 1e-9).floor().abs() as usize;
        self.sweep(src, (0..=n).map(|i| a + s * i as f64), cap, |v, x, c| {
            out(v, x, c);
            true
        })
    }

    /// 同上，逐点给电压；`out` 返回 false 就停
    pub fn sweep(&mut self, src: &str, at: impl IntoIterator<Item = f64>, cap: Option<f64>, mut out: impl FnMut(f64, &[f64], &[f64]) -> bool) -> Result<(), String> {
        let w = self.c.waves.iter().position(|w| w.0 == src).ok_or_else(|| tr!("没有电源 {src}", "no source {src}"))?;
        let br = self.c.vw.iter().find(|x| x.1 == w).map(|x| x.0);
        let mut x = vec![0.0; self.n];
        for v in at {
            self.c.waves[w].1 = super::net::Wave::Dc(v);
            x = self.op(0.0, &x)?;
            let mut c = vec![];
            if let (Some(f), Some(br)) = (cap, br) {
                c = self.small(&x, f, br).ok_or_else(|| tr!("小信号矩阵奇异", "the small-signal matrix is singular"))?;
            }
            if !out(v, &x, &c) {
                break;
            }
        }
        Ok(())
    }

    /// 各未知量虚部 / ω（电源加 1 V），支路电流这样除出来就是电容
    fn small(&mut self, x: &[f64], f: f64, br: usize) -> Option<Vec<f64>> {
        let (n, h) = (self.n, vec![0.0; self.c.charges.len()]);
        self.eval(x, 0.0, 0.0, &h, self.o.gmin);
        let g = self.a.clone();
        // 直接按 ω 算，别用 1：大电导旁边减出来的小电容会丢有效位
        let w = std::f64::consts::TAU * f;
        self.eval(x, 0.0, w, &h, self.o.gmin);
        // (G + jwC)(p + jq) = e → 2n 阶实矩阵
        let m = 2 * n;
        let mut a = vec![0.0; m * (m + 1)];
        for i in 0..n {
            for j in 0..n {
                let (re, im) = (g[i * n + j], self.a[i * n + j] - g[i * n + j]);
                a[i * (m + 1) + j] = re;
                a[i * (m + 1) + n + j] = -im;
                a[(n + i) * (m + 1) + j] = im;
                a[(n + i) * (m + 1) + n + j] = re;
            }
        }
        a[br * (m + 1) + m] = 1.0;
        for r in 0..m {
            let s = (0..m).fold(0.0f64, |s, j| s.max(a[r * (m + 1) + j].abs()));
            (0..=m).for_each(|j| a[r * (m + 1) + j] /= s);
        }
        for k in 0..m {
            let p = (k..m).max_by(|&i, &j| a[i * (m + 1) + k].abs().total_cmp(&a[j * (m + 1) + k].abs()))?;
            if a[p * (m + 1) + k] == 0.0 {
                return None;
            }
            for j in 0..=m {
                a.swap(p * (m + 1) + j, k * (m + 1) + j);
            }
            for i in 0..m {
                if i != k && a[i * (m + 1) + k] != 0.0 {
                    let q = a[i * (m + 1) + k] / a[k * (m + 1) + k];
                    for j in k..=m {
                        a[i * (m + 1) + j] -= q * a[k * (m + 1) + j];
                    }
                }
            }
        }
        Some((0..n).map(|i| a[(n + i) * (m + 1) + m] / a[(n + i) * (m + 1) + n + i] / w).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sim(tag: &str, net: &str) -> Sim {
        let c = crate::spice::net::load_text(&format!("{tag}\n{net}\n.end\n"), std::path::Path::new("")).unwrap();
        Sim::new(c, Opt::default())
    }
    fn col(s: &Sim, n: &str) -> usize {
        s.c.names.iter().position(|x| x == n).unwrap()
    }
    fn end(tag: &str, net: &str, sig: &str, stop: f64) -> f64 {
        let mut s = sim(tag, net);
        let (k, mut v) = (col(&s, sig), 0.0);
        s.tran(stop, stop / 50.0, |_, x| v = x[k]).unwrap();
        v
    }
    /// 各扫描点的 −i(vd)
    fn dc(tag: &str, net: &str, src: &str, a: f64, b: f64, st: f64) -> Vec<f64> {
        let mut s = sim(tag, net);
        let (k, mut r) = (col(&s, "i(vd)"), vec![]);
        s.dc(src, a, b, st, None, |_, x, _| r.push(-x[k])).unwrap();
        r
    }
    fn close(a: &[f64], b: &[f64], tol: f64) {
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() <= tol * y.abs().max(1e-9), "{a:?} {b:?}");
        }
    }

    #[test]
    fn rc_and_lc_analytic() {
        let v = end("rc", "V1 a 0 PWL(0 0 1n 1)
R1 a b 1k
C1 b 0 1n", "v(b)", 1e-6);
        assert!((v - (1.0 - (-0.9995f64).exp())).abs() < 2e-4, "{v}");
        // LC 谐振一整周回到起点：查数值阻尼
        let t = std::f64::consts::TAU * (1e-6f64 * 1e-9).sqrt();
        let v = end("lc", "I1 0 b PWL(0 1 1f 0)
L1 b 0 1u
C1 b 0 1n", "i(l1)", t);
        assert!((v - 1.0).abs() < 2e-2, "{v}");
    }

    /// 数值和两套独立的程序核对过
    #[test]
    fn vdmos_reference_values() {
        let m = |p: &str, vg: f64| format!("Vd d 0 1
Vg g 0 {vg}
M1 d g 0 0 mm
.model mm VDMOS({p})");
        close(&dc("v1", &m("Vto=3 Kp=10 mtriode=2 ksubthres=0.2 lambda=0.05", 4.0), "vd", 0.5, 2.0, 0.5), &[5.139, 5.264, 5.389, 5.515], 2e-4);
        close(&dc("v2", &m("Vto=3 Kp=10 Rs=10m Rd=50m Rg=2 Rds=1k", 8.0), "vd", 2.0, 8.0, 2.0), &[24.30, 46.84, 66.67, 81.65], 2e-4);
        close(&dc("v3", &m("Vto=3 Kp=10 Is=1e-20 mtriode=0.7 ksubthres=0.1 lambda=0.1", 5.0), "vd", -0.8, -0.2, 0.2), &[-15.24, -10.64, -6.581, -3.042], 4e-4);
        close(&dc("v4", &m("pchan Vto=-3 Kp=10 lambda=0.05 ksubthres=0.1", -5.0), "vd", -4.0, -1.0, 1.0), &[-24.0, -23.0, -22.0, -15.75], 4e-4);
    }

    /// 极小电阻、极小步长下不能卡住（曾把电阻写成电导，电流噪声压过容差）
    #[test]
    fn micro_ohm_resistor_runs() {
        let v = end("ur", "V1 a 0 PULSE(0 40 10n 1n 1n 50n 100n)
R1 a b 0.05u
L1 b c 1n
D1 c d dd
C1 d 0 1n
R2 d 0 10
.model dd D(Is=1e-12 Rs=0.05u Cjo=5n)", "v(d)", 1e-6);
        assert!(v.is_finite() && v.abs() < 200.0, "{v}");
    }
}
