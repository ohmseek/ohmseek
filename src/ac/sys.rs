// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 被测系统：网表仿真 + 可选 PWM 调制器 / 数字控制器，按开关周期推进；周期稳态打靶（状态含控制器历史）。
//!
//! 时序见 docs/ac.md §1.1：周期起点 t_k 先采样（`Pt::Start`），控制器算占空比、排本周期的门极边沿（`Pt::Ctl`），
//! 再给出周期内 S 个等长区间上各输出的精确平均（`Pt::Bin`）。

use crate::circuit::Circuit;
use crate::dmat::{expm, solve, DMat};
use crate::sim::{from_ticks, Sim, State};
use std::collections::HashMap;

/// 锯齿载波后沿 PWM（驱动外部门极）
#[derive(Clone, Debug)]
pub struct Pwm {
    /// 主开关门极（占空比 d 的那只）
    pub gh: usize,
    /// 互补门极（可选）
    pub gl: Option<usize>,
    /// 死区（刻度），加在互补门极两侧
    pub dead: i64,
    /// 自然采样（关断时刻 = 载波与 d(t) 的交点）；否则规则采样（d 在周期起点取值）
    pub natural: bool,
    pub dmin: f64,
    pub dmax: f64,
}

/// 数字控制器：e = ref − y(t_k)，u_k = Σ b_i e_{k−i} − Σ_{i≥1} a_i u_{k−i}，占空比 = u_{k−delay}
#[derive(Clone, Debug)]
pub struct Comp {
    pub probe: usize,
    pub reference: f64,
    pub b: Vec<f64>,
    pub a: Vec<f64>,
    pub delay: usize,
}

/// 占空比侧注入：amp·sin(w·(t − t0))
#[derive(Clone, Copy, Debug)]
pub struct DutyInj {
    pub amp: f64,
    pub w: f64,
    pub t0: i64,
}

#[derive(Clone, Debug)]
pub struct Ctl {
    pub pwm: Pwm,
    /// 没有控制器时的占空比；有控制器时是历史值的初值
    pub d0: f64,
    pub comp: Option<Comp>,
    pub inj: Option<DutyInj>,
    e_hist: Vec<f64>,
    u_hist: Vec<f64>,
    dq: Vec<f64>,
    /// 本周期施加的占空比（含注入、限幅后）
    pub last_applied: f64,
    /// 本周期控制器给的占空比（注入前）
    pub last_ctrl: f64,
    /// 限幅触发次数（扫频时应为 0，否则不再是小信号）
    pub clipped: u64,
}

impl Ctl {
    pub fn new(pwm: Pwm, d0: f64, comp: Option<Comp>) -> Result<Self, String> {
        let comp = match comp {
            None => None,
            Some(mut c) => {
                if c.b.is_empty() || c.a.is_empty() || c.a[0] == 0.0 {
                    return Err(tr!("控制器系数：b 不能为空，a[0] 不能为 0", "controller coefficients: b must not be empty and a[0] must not be 0"));
                }
                let a0 = c.a[0];
                c.a.iter_mut().for_each(|v| *v /= a0);
                c.b.iter_mut().for_each(|v| *v /= a0);
                Some(c)
            }
        };
        let (ne, nu, nq) = comp.as_ref().map_or((0, 0, 0), |c| (c.b.len() - 1, c.a.len() - 1, c.delay));
        Ok(Ctl {
            pwm,
            d0,
            comp,
            inj: None,
            e_hist: vec![0.0; ne],
            u_hist: vec![d0; nu],
            dq: vec![d0; nq],
            last_applied: d0,
            last_ctrl: d0,
            clipped: 0,
        })
    }

    pub fn n_state(&self) -> usize {
        self.e_hist.len() + self.u_hist.len() + self.dq.len()
    }

    /// 控制器历史（打靶状态的一部分）：[e_{k−1}…, u_{k−1}…, 延迟队列]
    pub fn state(&self) -> Vec<f64> {
        [&self.e_hist[..], &self.u_hist[..], &self.dq[..]].concat()
    }

    pub fn set_state(&mut self, z: &[f64]) {
        let (ne, nu) = (self.e_hist.len(), self.u_hist.len());
        self.e_hist.copy_from_slice(&z[..ne]);
        self.u_hist.copy_from_slice(&z[ne..ne + nu]);
        let nq = self.dq.len();
        self.dq.copy_from_slice(&z[ne + nu..ne + nu + nq]);
    }

    /// 周期起点调用：算占空比、排本周期边沿
    pub fn step(&mut self, sim: &mut Sim, period: i64) -> Result<(), String> {
        let tk = sim.s.tk;
        let d_ctrl = match &self.comp {
            None => self.d0,
            Some(c) => {
                let e = c.reference - sim.probe_val(c.probe);
                let mut u = c.b[0] * e;
                for i in 1..c.b.len() {
                    u += c.b[i] * self.e_hist[i - 1];
                }
                for i in 1..c.a.len() {
                    u -= c.a[i] * self.u_hist[i - 1];
                }
                if !u.is_finite() {
                    return Err(tr!("控制器输出不是有限值（t={:e}）", "controller output is not finite (t={:e})", sim.s.t));
                }
                if !self.e_hist.is_empty() {
                    self.e_hist.rotate_right(1);
                    self.e_hist[0] = e;
                }
                if !self.u_hist.is_empty() {
                    self.u_hist.rotate_right(1);
                    self.u_hist[0] = u;
                }
                if self.dq.is_empty() {
                    u
                } else {
                    let d = self.dq.remove(0);
                    self.dq.push(u);
                    d
                }
            }
        };
        let (lo, hi) = (self.pwm.dmin, self.pwm.dmax);
        let tf = from_ticks(period);
        let (d, off) = match self.inj {
            Some(j) if self.pwm.natural => {
                // 关断时刻 τ：τ/T = clamp(d_ctrl + amp·sin(w·(t_k − t0 + τ)))，左端 < 0、右端 > 0，二分到 f64 分辨率
                let base = from_ticks(tk - j.t0);
                let dd = |tau: f64| d_ctrl + j.amp * (j.w * (base + tau)).sin();
                let g = |tau: f64| tau / tf - dd(tau).clamp(lo, hi);
                let tau = if g(0.0) >= 0.0 {
                    0.0
                } else if g(tf) <= 0.0 {
                    tf
                } else {
                    let (mut a, mut b) = (0.0, tf);
                    for _ in 0..200 {
                        let m = 0.5 * (a + b);
                        if m <= a || m >= b {
                            break;
                        }
                        if g(m) < 0.0 { a = m } else { b = m }
                    }
                    0.5 * (a + b)
                };
                let raw = dd(tau);
                if raw < lo || raw > hi {
                    self.clipped += 1;
                }
                (tau / tf, (tau / tf * period as f64).round() as i64)
            }
            inj => {
                let raw = d_ctrl + inj.map_or(0.0, |j| j.amp * (j.w * from_ticks(tk - j.t0)).sin());
                let d = raw.clamp(lo, hi);
                if d != raw {
                    self.clipped += 1;
                }
                (d, (d * period as f64).round() as i64)
            }
        };
        let off = tk + off.clamp(0, period);
        let p = &self.pwm;
        if off > tk {
            sim.schedule(p.gh, tk, true);
            sim.schedule(p.gh, off, false);
        }
        if let Some(gl) = p.gl {
            let (on, offl) = (off + p.dead, tk + period - p.dead);
            if on < offl {
                sim.schedule(gl, on, true);
                sim.schedule(gl, offl, false);
            }
        }
        self.last_applied = d;
        self.last_ctrl = d_ctrl;
        Ok(())
    }
}

/// 采样点
#[derive(Clone, Copy, Debug)]
pub enum Pt {
    /// 周期起点（门极边沿执行前）
    Start(i64),
    /// 控制器算完：(刻度, 施加的占空比, 控制器给的占空比)
    Ctl(i64, f64, f64),
    /// 周期内第 i 个均匀区间 [ta, tb)：vals = 各输出（Sys::outs）在区间上的精确平均值
    Bin(i64, i64),
}

pub trait Rec {
    /// 新一轮窗口开始（打靶迭代重跑时清掉上一轮）
    fn clear(&mut self) {}
    /// 要不要区间积分（不要时整周期一步跑完，打靶用）
    fn bins(&self) -> bool {
        true
    }
    /// vals：Bin 时是各输出的区间平均，其余为空
    fn at(&mut self, sim: &mut Sim, pt: Pt, vals: &[f64]);
}

pub struct NoRec;
impl Rec for NoRec {
    fn bins(&self) -> bool {
        false
    }
    fn at(&mut self, _: &mut Sim, _: Pt, _: &[f64]) {}
}

/// 区间积分缓存：每个开关组合、每个 2^k 刻度一对 (e^{A h}, P_outs·∫₀ʰ e^{As} ds)
#[derive(Default)]
struct IntCache {
    lv: HashMap<crate::circuit::Bits, Vec<Option<(DMat, DMat)>>>,
}

#[derive(Clone, Debug)]
pub struct Snap {
    pub s: State,
    pub ctl: Option<Ctl>,
}

pub struct Sys<'c> {
    pub sim: Sim<'c>,
    pub ctl: Option<Ctl>,
    /// 基本周期（刻度）
    pub period: i64,
    /// 每周期均匀区间数
    pub samples: usize,
    /// 要做区间积分的输出（探针下标）
    pub outs: Vec<usize>,
    cache: IntCache,
}

/// 窗口打靶停滞时可接受的最大相对残差（见 pss_window）
pub const STALL_MAX: f64 = 1e-6;

/// 打靶用的状态量级：max(|z_j|, 1e-3·max|z|, 1e-9)（同 Sim::pss）
fn scales(z: &[f64]) -> Vec<f64> {
    let zmax = z.iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-9);
    z.iter().map(|v| v.abs().max(1e-3 * zmax)).collect()
}

fn resid(r: &[f64], sc: &[f64]) -> f64 {
    r.iter().zip(sc).map(|(a, b)| a.abs() / b).fold(0.0, f64::max)
}

/// 谱半径估计 ρ(J) ≈ ‖J^(2^k)‖^(1/2^k)（k = 12，逐次平方并归一化防溢出）：周期映射的 ρ < 1 即该周期稳态渐近稳定
pub fn spectral_radius(j: &DMat) -> f64 {
    let k = 12;
    let mut m = j.clone();
    let mut ln_s = 0.0;
    for _ in 0..k {
        m = m.matmul(&m);
        ln_s *= 2.0;
        let s = m.norm1();
        if s == 0.0 {
            return 0.0;
        }
        m = m.scale(1.0 / s);
        ln_s += s.ln();
    }
    ((ln_s + m.norm1().ln()) / (1u64 << k) as f64).exp()
}

/// 矩阵整数次幂（二进制连乘）
pub fn mpow(j: &DMat, mut m: usize) -> DMat {
    let mut r = DMat::eye(j.r);
    let mut p = j.clone();
    while m > 0 {
        if m & 1 == 1 {
            r = r.matmul(&p);
        }
        m >>= 1;
        if m > 0 {
            p = p.matmul(&p);
        }
    }
    r
}

impl<'c> Sys<'c> {
    pub fn new(c: &'c Circuit, period: i64, samples: usize, ctl: Option<Ctl>) -> Result<Self, String> {
        if samples == 0 || period / samples as i64 <= 0 {
            return Err(tr!("每周期采样点数要 ≥ 1 且不超过周期刻度数", "samples per period must be >= 1 and not exceed the number of ticks in a period"));
        }
        let sim = Sim::new(c, from_ticks(period / samples as i64))?;
        Ok(Sys { sim, ctl, period, samples, outs: vec![], cache: IntCache::default() })
    }

    /// 开关组合 bits 下 2^k 刻度的 (e^{A h}, P_outs·∫₀ʰ e^{As} ds)：增广矩阵 [[A, I], [0, 0]] 的指数
    fn level(&mut self, bits: crate::circuit::Bits, k: usize) -> &(DMat, DMat) {
        let lv = self.cache.lv.entry(bits).or_insert_with(|| vec![None; crate::sim::LEVELS]);
        if lv[k].is_none() {
            let sys = self.sim.sys(bits);
            let n = sys.a.r;
            let mut g = DMat::zeros(2 * n, 2 * n);
            for i in 0..n {
                for j in 0..n {
                    g.set(i, j, sys.a.at(i, j));
                }
                g.set(i, n + i, 1.0);
            }
            let e2 = expm(&g, from_ticks(1i64 << k));
            let idx: Vec<usize> = (0..n).collect();
            let idq: Vec<usize> = (n..2 * n).collect();
            let e = e2.sub(&idx, &idx);
            let q = e2.sub(&idx, &idq);
            let po = sys.p.sub(&self.outs, &idx);
            lv[k] = Some((e, po.matmul(&q)));
        }
        lv[k].as_ref().unwrap()
    }

    /// 从当前状态起、开关组合不变地走 n 个刻度，各输出的积分（不推进仿真）
    fn seg_integral(&mut self, n: i64) -> Vec<f64> {
        let bits = self.sim.s.bits;
        let mut x = self.sim.s.x.clone();
        let mut acc = vec![0.0; self.outs.len()];
        let (mut m, mut k) = (n as u64, 0usize);
        while m != 0 {
            if m & 1 == 1 {
                let (e, pq) = self.level(bits, k);
                let v = pq.matvec(&x);
                x = e.matvec(&x);
                for (a, b) in acc.iter_mut().zip(v) {
                    *a += b;
                }
            }
            m >>= 1;
            k += 1;
        }
        acc
    }

    fn out_vals(&mut self) -> Vec<f64> {
        let outs = self.outs.clone();
        outs.iter().map(|&o| self.sim.probe_val(o)).collect()
    }

    /// 精确积分 [当前, b]（中间没有门极边沿）：段内出现二极管事件就退回、二分；
    /// 分到不足 min_len 刻度仍有事件，用梯形（只有断续模式会走到这里）
    fn integrate_to(&mut self, b: i64, min_len: i64, acc: &mut [f64]) -> Result<(), String> {
        let a = self.sim.s.tk;
        if b <= a {
            return Ok(());
        }
        let save = self.sim.s.clone();
        // 事件计数含非线性电容换段（换段后又换回来时 bits 相同，但段内积分已不是同一个 A）
        let evs = |s: &crate::sim::Stats| s.diode_events + s.cap_events;
        let (bits0, ev0) = (save.bits, evs(&self.sim.stats));
        let ya = self.out_vals();
        let v = self.seg_integral(b - a);
        self.sim.run_until_tk(b)?;
        if evs(&self.sim.stats) == ev0 && self.sim.s.bits == bits0 {
            for (s, x) in acc.iter_mut().zip(v) {
                *s += x;
            }
            return Ok(());
        }
        if b - a <= min_len {
            let yb = self.out_vals();
            let h = from_ticks(b - a);
            for i in 0..acc.len() {
                acc[i] += 0.5 * (ya[i] + yb[i]) * h;
            }
            return Ok(());
        }
        self.sim.s = save;
        let mid = a + (b - a) / 2;
        self.integrate_to(mid, min_len, acc)?;
        self.integrate_to(b, min_len, acc)
    }

    /// 走到 b，期间各输出的精确积分：在门极边沿处分段（边沿时刻先走 1 个刻度执行边沿，这 1 刻度按矩形计）
    fn integrate_bin(&mut self, b: i64) -> Result<Vec<f64>, String> {
        let mut acc = vec![0.0; self.outs.len()];
        let min_len = (self.period / self.samples as i64 / 1024).max(1);
        while self.sim.s.tk < b {
            let cur = self.sim.s.tk;
            let te = self.sim.s.next_edge.iter().map(|e| e.0).min().unwrap_or(i64::MAX);
            if te <= cur {
                let y = self.out_vals();
                self.sim.run_until_tk(cur + 1)?;
                let y1 = self.out_vals();
                for i in 0..acc.len() {
                    acc[i] += 0.5 * (y[i] + y1[i]) * from_ticks(1);
                }
                continue;
            }
            self.integrate_to(te.min(b), min_len, &mut acc)?;
        }
        Ok(acc)
    }

    pub fn nd(&self) -> usize {
        self.sim.c.nd
    }

    pub fn nz(&self) -> usize {
        self.nd() + self.ctl.as_ref().map_or(0, |c| c.n_state())
    }

    /// 打靶状态：电路状态 + 控制器历史
    pub fn z(&self) -> Vec<f64> {
        let mut z = self.sim.s.x[..self.nd()].to_vec();
        if let Some(c) = &self.ctl {
            z.extend(c.state());
        }
        z
    }

    pub fn set_z(&mut self, z: &[f64]) -> Result<(), String> {
        let nd = self.nd();
        self.sim.s.x[..nd].copy_from_slice(&z[..nd]);
        if let Some(c) = &mut self.ctl {
            c.set_state(&z[nd..]);
        }
        self.sim.resettle()
    }

    pub fn snap(&self) -> Snap {
        Snap { s: self.sim.s.clone(), ctl: self.ctl.clone() }
    }

    pub fn restore(&mut self, sn: &Snap) {
        self.sim.s = sn.s.clone();
        self.ctl = sn.ctl.clone();
    }

    /// 把另一个系统同一刻度的快照移植过来（网表可以只差在某个源改成了交流源）：
    /// 开关 / 门极 / 排程 / 控制器原样，电路状态取前 nd 个，交流源振荡器状态按当前时刻重算
    pub fn transplant(&mut self, src: &Snap) -> Result<(), String> {
        let c = self.sim.c;
        let nd = c.nd;
        if src.s.x.len() < nd || src.s.last_sign.len() != c.watch.len() || src.s.gate_on.len() != c.gates.len() {
            return Err(tr!("移植快照：两个网表的状态 / 门极 / watch 个数不一致", "snapshot transfer: the two netlists have different numbers of states, gates or watches"));
        }
        let mut s = src.s.clone();
        let t = s.t;
        let mut x = s.x[..nd].to_vec();
        x.push(1.0);
        for &w in &c.omega {
            x.push((w * t).sin());
            x.push((w * t).cos());
        }
        s.x = x;
        self.sim.s = s;
        self.ctl = src.ctl.clone();
        self.sim.resettle()
    }

    /// 跑一个基本周期（当前刻度须在周期起点）
    pub fn period_run(&mut self, rec: &mut dyn Rec) -> Result<(), String> {
        let tk = self.sim.s.tk;
        rec.at(&mut self.sim, Pt::Start(tk), &[]);
        if let Some(c) = &mut self.ctl {
            c.step(&mut self.sim, self.period)?;
            rec.at(&mut self.sim, Pt::Ctl(tk, c.last_applied, c.last_ctrl), &[]);
        }
        if !rec.bins() {
            return self.sim.run_until_tk(tk + self.period);
        }
        let ns = self.samples as i64;
        for i in 0..ns {
            let (ta, tb) = (tk + i * self.period / ns, tk + (i + 1) * self.period / ns);
            let mut v = self.integrate_bin(tb)?;
            let h = from_ticks(tb - ta);
            v.iter_mut().for_each(|x| *x /= h);
            rec.at(&mut self.sim, Pt::Bin(ta, tb), &v);
        }
        Ok(())
    }

    /// 基本周期稳态（打靶 + 有限差分雅可比）。返回 (迭代次数, 相对残差, 一个周期的状态映射雅可比 J_T)。
    /// 结束时停在稳态周期起点。
    pub fn pss(&mut self, warm: usize, tol: f64) -> Result<(usize, f64, DMat), String> {
        for _ in 0..warm {
            self.period_run(&mut NoRec)?;
        }
        let nz = self.nz();
        let mut jm: Option<DMat> = None;
        for it in 1..=30 {
            let base = self.snap();
            let z0 = self.z();
            self.period_run(&mut NoRec)?;
            let z1 = self.z();
            let sc = scales(&z0);
            let r: Vec<f64> = z1.iter().zip(&z0).map(|(a, b)| a - b).collect();
            let res = resid(&r, &sc);
            if res < tol && jm.is_some() {
                self.restore(&base);
                return Ok((it, res, jm.unwrap()));
            }
            let mut j = DMat::zeros(nz, nz);
            let nd = self.nd();
            for col in 0..nz {
                // 控制器状态改的是占空比，边沿按刻度取整：1e-6 × 量级的扰动只挪几个刻度，差分被取整误差淹没，
                // 控制器列用 1e-4（边沿挪上千刻度）
                let dx = if col < nd { 1e-6 } else { 1e-4 } * sc[col];
                self.restore(&base);
                let mut zp = z0.clone();
                zp[col] += dx;
                self.set_z(&zp)?;
                self.period_run(&mut NoRec)?;
                let zc = self.z();
                for i in 0..nz {
                    j.set(i, col, (zc[i] - z1[i]) / dx);
                }
            }
            jm = Some(j.clone());
            self.restore(&base);
            if res < tol {
                return Ok((it, res, j));
            }
            for i in 0..nz {
                j.add(i, i, -1.0);
            }
            let rhs = DMat { r: nz, c: 1, a: r.iter().map(|v| -v).collect() };
            let d = solve(&j, &rhs).ok_or_else(|| crate::cli::report::suspect(tr!("稳态打靶：雅可比 − I 奇异", "steady-state shooting: (Jacobian - I) is singular")))?;
            let zn: Vec<f64> = z0.iter().zip(&d.a).map(|(a, b)| a + b).collect();
            self.set_z(&zn)?;
        }
        Err(crate::cli::report::suspect(tr!("稳态打靶 30 次没收敛", "steady-state shooting did not converge in 30 iterations")))
    }

    /// m 个基本周期的窗口稳态：准牛顿 z ← z − (jw − I)⁻¹(F(z) − z)，jw 是窗口映射雅可比的近似（J_T^m）。
    /// 每次迭代整窗经 rec 记录（先 clear）；收敛时 rec 里就是稳态窗口。返回 (迭代次数, 相对残差)。
    pub fn pss_window(&mut self, m: usize, jw: &DMat, tol: f64, max_it: usize, rec: &mut dyn Rec) -> Result<(usize, f64), String> {
        let nz = self.nz();
        let mut jm1 = jw.clone();
        for i in 0..nz {
            jm1.add(i, i, -1.0);
        }
        let mut res = f64::INFINITY;
        let mut hist = vec![];
        let mut best: Option<(f64, Snap)> = None;
        for it in 1..=max_it {
            // 限幅计数只统计记录的这一窗（起机瞬态里的限幅不算）
            if let Some(c) = &mut self.ctl {
                c.clipped = 0;
            }
            let base = self.snap();
            let z0 = self.z();
            rec.clear();
            for _ in 0..m {
                self.period_run(rec)?;
            }
            let z1 = self.z();
            let r: Vec<f64> = z1.iter().zip(&z0).map(|(a, b)| a - b).collect();
            res = resid(&r, &scales(&z0));
            hist.push(res);
            if res < tol {
                return Ok((it, res));
            }
            if best.as_ref().map_or(true, |b| res < b.0) {
                best = Some((res, base.clone()));
            }
            // 闭环时边沿时刻依赖状态、按刻度取整，窗口映射有台阶，残差会停在取整噪声上（1 个刻度 ≈ 占空比 1e-10 量级）。
            // 连续 5 次没比之前最好的再降一半、且最好的 < STALL_MAX：从最好的那次起点重跑记录，返回它的残差（CSV res 列可查）
            if it >= 8 {
                let (old, new) = hist.split_at(it - 5);
                let old_min = old.iter().fold(f64::INFINITY, |a, &v| a.min(v));
                let new_min = new.iter().fold(f64::INFINITY, |a, &v| a.min(v));
                let (bres, bsnap) = best.clone().unwrap();
                if new_min > 0.5 * old_min && bres < STALL_MAX {
                    self.restore(&bsnap);
                    if let Some(c) = &mut self.ctl {
                        c.clipped = 0;
                    }
                    rec.clear();
                    for _ in 0..m {
                        self.period_run(rec)?;
                    }
                    let z1 = self.z();
                    let z0 = bsnap.s.x[..self.nd()].iter().copied().chain(bsnap.ctl.as_ref().map_or(vec![], |c| c.state())).collect::<Vec<_>>();
                    let r: Vec<f64> = z1.iter().zip(&z0).map(|(a, b)| a - b).collect();
                    return Ok((it + 1, resid(&r, &scales(&z0))));
                }
            }
            let rhs = DMat { r: nz, c: 1, a: r.iter().map(|v| -v).collect() };
            let d = solve(&jm1, &rhs).ok_or_else(|| crate::cli::report::suspect(tr!("窗口稳态：雅可比 − I 奇异", "window steady state: (Jacobian - I) is singular")))?;
            let zn: Vec<f64> = z0.iter().zip(&d.a).map(|(a, b)| a + b).collect();
            self.restore(&base);
            self.set_z(&zn)?;
        }
        let h: Vec<String> = hist.iter().map(|v| format!("{v:.1e}")).collect();
        Err(crate::cli::report::suspect(tr!("窗口稳态 {max_it} 次没收敛（残差 {res:e}；各次 {}）", "window steady state did not converge in {max_it} iterations (residual {res:e}; history {})", h.join(" "))))
    }
}
