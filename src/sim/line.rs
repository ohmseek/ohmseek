// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 无损传输线（网表的 `W`）。
//!
//! 特征线法：每个端口往线里送一个波 w = v + Z0·i（i 流进线里），经过延时 Td 到对面，对面端口看到的就是
//! 「电压源 w(t − Td) 串 Z0」。所以一条线把电路切成两块，两块之间只隔着 Td 之前的历史。
//!
//! 到达的波是已知的时间函数，当外部输入处理，和正弦源同一套：每个端口四个输入状态，表示一段三次多项式，
//! 跟着电路一起进 e^{Ah}。这一段之内电路仍是精确解，近似只在「用三次多项式代表历史波形」这一处：
//! - 送出的波在每个子步两端记值和斜率。子步中点的真值和三次插值差得多就把子步减半；
//! - 到达的波每次装一段，中点和历史差得多就把这一段减半；
//! - 台阶和折角（开关动作、别的线上的波到了）不插值：左右两侧各记一次，Td 之后当成事件，正好停在那个刻度上。
//!   比 TOL 还小的台阶不单独停，多次反射以后越来越小的回波不会把步子拖到没有尽头；
//! - 线段多、长短不一时，回波的个数按组合增长，1 ns 里能有几十万个。小于 BIG 的台阶隔得比 `res`（最多约 0.1 ps）
//!   还近就并在一起：差别只在这不到 0.1 ps 里，回波稀的电路用不到这一条。

use super::{from_ticks, Sim};
use crate::circuit::Bits;
use crate::dmat::{DMat, Op};
use std::collections::VecDeque;

/// 插值允许的误差，相对于到目前为止最大的波
const TOL: f64 = 1e-6;
/// 斜率的折角 × 子步长超过最大的波的这么多倍，才当成要停的点；更小的由减半去处理
const KINK: f64 = 1e-4;
/// 小于最大的波的这么多倍的台阶，密到一定程度就不再一个个停
const BIG: f64 = 1e-3;
/// 小台阶最密隔这么多刻度（约 0.11 ps）停一次；最短的线不到它的 64 倍时按最短的线的 1/64
const RES: i64 = 128;
/// 减半到这么多刻度（约 14 fs）为止
const MIN_STEP: i64 = 16;

/// 历史波形上的一个点：左、右两侧的（值, 斜率）
#[derive(Clone, Copy, Debug)]
struct Knot {
    tk: i64,
    l: (f64, f64),
    r: (f64, f64),
}

/// 一段三次 Hermite 在 s（0..1）处的（值, 斜率）；h = 段长（s）
fn hermite(a: (f64, f64), b: (f64, f64), h: f64, s: f64) -> (f64, f64) {
    let (ma, mb, dv) = (a.1 * h, b.1 * h, b.0 - a.0);
    let (c2, c3) = (3.0 * dv - 2.0 * ma - mb, ma + mb - 2.0 * dv);
    (a.0 + s * (ma + s * (c2 + s * c3)), (ma + s * (2.0 * c2 + 3.0 * s * c3)) / h)
}

/// 所有传输线的历史。端口 2k、2k+1 是第 k 条线的两端
pub(super) struct Lines {
    /// 端口 j 送出的波
    hist: Vec<VecDeque<Knot>>,
    /// 端口 j 送出的波里要停的点：到达对面的刻度（升序）、是不是大台阶
    brk: Vec<VecDeque<(i64, bool)>>,
    td: Vec<i64>,
    td_min: i64,
    res: i64,
    /// 装进输入状态的那一段到这个刻度为止
    pub(super) until: i64,
    /// 送出的波容许的子步，2 的幂
    pub(super) step: i64,
    /// 上一次装的段长
    seg: i64,
    /// 到目前为止最大的波
    peak: f64,
    /// 上一个子步的长度（s）
    last: f64,
}

/// 不大于 n 的 2 的幂：这样走一步只要一次矩阵乘
fn pow2(n: i64) -> i64 {
    1 << (63 - n.max(1).leading_zeros())
}

impl Lines {
    /// 端口 j 送出的波在刻度 tk 的（值, 斜率）；right = 取右侧
    fn at(&self, j: usize, tk: i64, right: bool) -> (f64, f64) {
        let h = &self.hist[j];
        if tk < h[0].tk {
            return (h[0].l.0, 0.0);
        }
        let k = h.partition_point(|p| p.tk <= tk);
        let a = &h[k - 1];
        if a.tk == tk {
            return if right { a.r } else { a.l };
        }
        // 已经走到的时刻才会来查，后面总有点；万一没有就按最后一点保持
        let Some(b) = h.get(k) else { return (a.r.0, 0.0) };
        let n = b.tk - a.tk;
        hermite(a.r, b.l, from_ticks(n), (tk - a.tk) as f64 / n as f64)
    }
}

impl<'c> Sim<'c> {
    pub(super) fn lines_init(&mut self) -> Result<(), String> {
        let c = self.c;
        if c.lines.is_empty() {
            return Ok(());
        }
        let td: Vec<i64> = c.lines.iter().map(|l| super::to_ticks(l.td)).collect();
        let td_min = *td.iter().min().unwrap();
        let peak = c.lines.iter().map(|l| l.ic.abs()).fold(1e-9, f64::max);
        // t = 0 以前两个方向都是 ic：线上电压均匀、没有电流
        let hist = c.lines.iter().flat_map(|l| [l.ic; 2]).map(|v| VecDeque::from([Knot { tk: 0, l: (v, 0.0), r: (v, 0.0) }])).collect();
        self.lines = Some(Lines { hist, brk: vec![VecDeque::new(); 2 * td.len()], td, td_min, res: (td_min / 64).clamp(MIN_STEP, RES), until: 0, step: pow2(td_min), seg: pow2(td_min), peak, last: from_ticks(td_min) });
        self.lines_mark();
        Ok(())
    }

    /// 各端口送出的波对 [x;u] 的行，和它的变化率的行
    pub(super) fn wave_rows(&self, z: &DMat, a: &DMat) -> Option<(Op, Op)> {
        let c = self.c;
        if c.lines.is_empty() {
            return None;
        }
        let mut w = DMat::zeros(2 * c.lines.len(), z.c);
        for (j, p) in c.lines.iter().flat_map(|l| l.ports.iter().map(move |p| (l.z0, p))).enumerate() {
            let (z0, &(na, nb, br)) = p;
            for k in 0..z.c {
                let v = |n: usize| if n == 0 { 0.0 } else { z.at(n - 1, k) };
                w.set(j, k, v(na) - v(nb) + z0 * z.at(br, k));
            }
        }
        let d = w.matmul(a);
        Some((Op::sparse(&w), Op::sparse(&d)))
    }

    /// 状态 x 下各端口送出的（值, 斜率）
    fn waves(&self, bits: Bits, x: &[f64]) -> Vec<(f64, f64)> {
        let (w, d) = self.modes[&bits].wave.as_ref().expect("the circuit has transmission lines");
        w.matvec(x).into_iter().zip(d.matvec(x)).collect()
    }

    /// 记下现在送出的波。同一时刻记第二次（开关动作以后、换了一段输入以后）就是右侧的值
    pub(super) fn lines_mark(&mut self) {
        if self.lines.is_none() {
            return;
        }
        let (tk, now) = (self.s.tk, self.waves(self.s.bits, &self.s.x));
        let ls = self.lines.as_mut().unwrap();
        for (j, &w) in now.iter().enumerate() {
            ls.peak = ls.peak.max(w.0.abs());
            let h = &mut ls.hist[j];
            let last = h.back_mut().expect("never empty");
            if last.tk < tk {
                ls.last = from_ticks(tk - last.tk);
                h.push_back(Knot { tk, l: w, r: w });
                continue;
            }
            last.r = w;
            let big = (w.0 - last.l.0).abs() > BIG * ls.peak;
            let jump = (w.0 - last.l.0).abs() > TOL * ls.peak || (w.1 - last.l.1).abs() * ls.last > KINK * ls.peak;
            let arrive = tk + ls.td[j / 2];
            let b = &mut ls.brk[j];
            match b.back_mut() {
                Some(q) if q.0 == arrive => q.1 |= big,
                _ if jump => b.push_back((arrive, big)),
                _ => {}
            }
        }
    }

    /// 从 x 走 n 个刻度到 x1：送出的波能不能用两端的值和斜率代表
    pub(super) fn lines_ok(&mut self, bits: Bits, n: i64, x: &[f64], x1: &[f64]) -> bool {
        if self.lines.is_none() || n <= MIN_STEP {
            return true;
        }
        let m = n / 2;
        let xm = self.advance(bits, m, x);
        let (a, b, mid) = (self.waves(bits, x), self.waves(bits, x1), self.waves(bits, &xm));
        let ls = self.lines.as_mut().unwrap();
        let (h, s) = (from_ticks(n), m as f64 / n as f64);
        let top = mid.iter().chain(&b).fold(ls.peak, |p, w| p.max(w.0.abs()));
        let tol = if n <= ls.res { BIG } else { TOL } * top;
        let ok = (0..a.len()).all(|j| (hermite(a[j], b[j], h, s).0 - mid[j].0).abs() <= tol);
        ls.step = if ok { (2 * pow2(n)).max(ls.step).min(ls.td_min) } else { pow2(n) / 2 };
        ok
    }

    /// 到了这一段的末尾：装下一段到达的波。有台阶到达就按事件处理
    pub(super) fn lines_load(&mut self) -> Result<(), String> {
        let c = self.c;
        let tk = self.s.tk;
        let ls = self.lines.as_mut().unwrap();
        let mut hit = false;
        let mut cap = ls.td_min;
        for (j, b) in ls.brk.iter_mut().enumerate() {
            while let Some(&(t, big)) = b.front() {
                if t > tk && (big || t >= tk + ls.res) {
                    break;
                }
                hit |= t == tk;
                b.pop_front();
            }
            if let Some(&(t, _)) = b.front() {
                cap = cap.min(t - tk);
            }
            // 用过的历史只留到覆盖现在的那一点
            let from = tk - ls.td[j / 2];
            while ls.hist[j].len() > 2 && ls.hist[j][1].tk <= from {
                ls.hist[j].pop_front();
            }
        }
        // 端口 j 收到的是同一条线另一端（j ^ 1）在 Td 之前送出的
        let np = ls.hist.len();
        let ends = |ls: &Lines, n: i64| -> Vec<((f64, f64), (f64, f64))> {
            (0..np).map(|j| (ls.at(j ^ 1, tk - ls.td[j / 2], true), ls.at(j ^ 1, tk + n - ls.td[j / 2], false))).collect()
        };
        let mut n = if 2 * ls.seg >= pow2(cap) { cap } else { 2 * ls.seg };
        let e = loop {
            let e = ends(ls, n);
            let m = n / 2;
            let (h, s) = (from_ticks(n), m as f64 / n as f64);
            if n <= MIN_STEP || (0..np).all(|j| (hermite(e[j].0, e[j].1, h, s).0 - ls.at(j ^ 1, tk + m - ls.td[j / 2], true).0).abs() <= if n <= ls.res { BIG } else { TOL } * ls.peak) {
                break e;
            }
            n = if n == pow2(n) { n / 2 } else { pow2(n) };
        };
        ls.seg = pow2(n);
        ls.until = tk + n;
        if hit {
            self.record(1, -1);
        }
        let h = from_ticks(n);
        let r = c.wave_h / h;
        for (j, &(a, b)) in e.iter().enumerate() {
            let (ma, mb, dv) = (a.1 * h, b.1 * h, b.0 - a.0);
            let k = c.nd + c.wave0 + 4 * j;
            self.s.x[k..k + 4].copy_from_slice(&[a.0, ma * r, (3.0 * dv - 2.0 * ma - mb) * r * r, (ma + mb - 2.0 * dv) * r * r * r]);
        }
        self.settle()?;
        self.lines_mark();
        if hit {
            self.reset_signs()?;
            self.stats.line_events += 1;
            self.record(2, -1);
            self.post_h = super::to_ticks(super::POST_H0);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::{from_ticks, to_ticks, Sim, TICK};
    use crate::circuit::Circuit;

    /// 跑到 tend，返回探针在各时刻的值（时刻升序；正好落在台阶上时是台阶之前的值）
    fn sample(net: &str, hmax: f64, probe: &str, ts: &[f64]) -> Vec<f64> {
        let c = Circuit::parse(net).unwrap();
        let k = c.probe_index(probe).unwrap();
        let mut s = Sim::new(&c, hmax).unwrap();
        ts.iter().map(|&t| { s.run_until(t).unwrap(); s.probe_val(k) }).collect()
    }

    /// 10 V、25 Ω 源经 62 Ω、1 ns 的线接电阻负载，反射逐次相加（格子图）
    fn lattice(rl: f64, k: usize) -> f64 {
        let (rs, z0) = (25.0, 62.0);
        let (gs, gl) = ((rs - z0) / (rs + z0), if rl.is_infinite() { 1.0 } else { (rl - z0) / (rl + z0) });
        let v1 = 10.0 * z0 / (rs + z0);
        (0..k).map(|n| v1 * (1.0 + gl) * (gs * gl as f64).powi(n as i32)).sum()
    }

    /// 开路、短路、匹配、一般负载：每个台阶的高度和到达时刻
    #[test]
    fn step_reflections() {
        for rl in [1e9, 1e-3, 62.0, 200.0] {
            let net = format!("V V1 s 0 10\nR Rs s a 25\nW T1 a 0 b 0 z0=62 td=1n\nR RL b 0 {rl:e}\n");
            for k in 0..12 {
                // 负载端第 k 个台阶在 (2k+1) ns（延时取整到刻度），前后各一个刻度
                let t = from_ticks((2 * k + 1) as i64 * to_ticks(1e-9));
                let v = sample(&net, 1e-6, "v(b)", &[t - TICK, t + TICK]);
                for (v, n) in [(v[0], k), (v[1], k + 1)] {
                    assert!((v - lattice(rl, n)).abs() < 1e-9, "RL={rl:e} 台阶 {k}：{v} 应为 {}", lattice(rl, n));
                }
            }
        }
    }

    /// 末端接电容：v = 2·V1·(1 − e^{−t/τ})，τ = Z0·C，源端匹配，只有一次反射。电流也对得上
    #[test]
    fn capacitor_load() {
        let net = "V V1 s 0 10\nR Rs s a 50\nW T1 a 0 b 0 z0=50 td=300p\nC C1 b 0 2p\n";
        let tau = 100e-12;
        let since = |t: f64, k: i64| from_ticks(to_ticks(t) - k * to_ticks(300e-12)); // 延时、时刻都取整到刻度
        let ts: Vec<f64> = (1..40).map(|k| 300e-12 + k as f64 * 25e-12).collect();
        for (t, v) in ts.iter().zip(sample(net, 1e-6, "v(b)", &ts)) {
            let want = 10.0 * (1.0 - (-since(*t, 1) / tau).exp());
            assert!((v - want).abs() < 1e-10, "t={t:e}：{v} 应为 {want}");
        }
        // 反射回到源端：源端电流 = (10 − v(a))/50
        let ts: Vec<f64> = (1..40).map(|k| 600e-12 + k as f64 * 25e-12).collect();
        for (t, i) in ts.iter().zip(sample(net, 1e-6, "i(T1.1)", &ts)) {
            let want = 0.2 * (-since(*t, 2) / tau).exp();
            assert!((i - want).abs() < 2e-7, "t={t:e}：{i} 应为 {want}");
        }
    }

    /// 一段线拆成长短不一的几段，结果不变
    #[test]
    fn splitting_a_line_changes_nothing() {
        let ends = "V V1 s 0 3\nR Rs s a 20\nC Ca a 0 1p\nC Cb b 0 3p\nR Rb b 0 300\n";
        let td = |n: i64| format!("{:e}", from_ticks(n)); // 整数刻度，拆开以后总延时不变
        let one = format!("{ends}W T1 a 0 b 0 z0=55 td={}\n", td(562950));
        let five = format!("{ends}W T1 a 0 m1 0 z0=55 td={}\nW T2 m1 0 m2 0 z0=55 td={}\nW T3 m2 0 m3 0 z0=55 td={}\nW T4 m3 0 m4 0 z0=55 td={}\nW T5 m4 0 b 0 z0=55 td={}\n",
            td(8219), td(114731), td(37267), td(394301), td(8432));
        let ts: Vec<f64> = (1..60).map(|k| k as f64 * 97e-12).collect();
        for p in ["v(a)", "v(b)"] {
            for (x, y) in sample(&one, 1e-6, p, &ts).iter().zip(sample(&five, 1e-6, p, &ts)) {
                assert!((x - y).abs() < 3e-6, "{p}：{x} 和 {y}");
            }
        }
    }

    /// 十几段长短不一、阻抗不同的线：台阶的回波按组合增长，步数要有上限
    #[test]
    fn dense_echoes_stay_affordable() {
        let segs = [(50, 21.3), (62, 7.7), (55, 143.9), (48, 11.1), (62, 88.3), (45, 26.7), (62, 97.1), (48, 11.1), (62, 13.9), (45, 26.7), (62, 57.7)];
        let mut net = String::from("V V1 s 0 1
R Rs s n0 20
R RL n11 0 60
C C1 n4 0 1p
");
        for (k, (z0, td)) in segs.iter().enumerate() {
            net += &format!("W T{k} n{k} 0 n{} 0 z0={z0} td={td}p
", k + 1);
        }
        let c = Circuit::parse(&net).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.run_until(3e-9).unwrap();
        assert!(s.stats.substeps < 60_000, "{}", s.stats.substeps); // 每 0.11 ps 停一次是 2.7 万
        s.run_until(8e-9).unwrap();
        let v = s.probe_val(c.probe_index("v(n11)").unwrap());
        assert!((v - 0.75).abs() < 1e-3, "{v}"); // 直流：60/(20+60)
    }

    /// 分叉处的反射系数：Z0 分成两根 Z0 是 −1/3，透射 2/3
    #[test]
    fn branch() {
        let net = "V V1 s 0 9\nR Rs s a 50\nW T0 a 0 j 0 z0=50 td=1n\nW T1 j 0 x 0 z0=50 td=2n\nW T2 j 0 y 0 z0=50 td=3n\nR Rx x 0 50\nR Ry y 0 50\n";
        assert!((sample(net, 1e-6, "v(j)", &[1.5e-9])[0] - 3.0).abs() < 1e-12);
        let v = sample(net, 1e-6, "v(a)", &[1.9e-9, 2.1e-9, 9e-9]);
        assert!((v[0] - 4.5).abs() < 1e-12 && (v[1] - 3.0).abs() < 1e-12 && (v[2] - 3.0).abs() < 1e-12, "{v:?}");
    }

    /// 正弦源的稳态：输入阻抗 Zin = Z0·(ZL + j·Z0·tan βl)/(Z0 + j·ZL·tan βl)
    #[test]
    fn sine_steady_state() {
        let (rs, z0, rl, f, td) = (30.0, 75.0, 200.0, 170e6, 1.3e-9);
        let net = format!("V V1 s 0 0 amp=1 f={f}\nR Rs s a {rs}\nW T1 a 0 b 0 z0={z0} td={td:e}\nR RL b 0 {rl}\n");
        let t = (2.0 * std::f64::consts::PI * f * td).tan();
        // v(a) = Zin/(Zin+Rs)，复数运算展开
        let (nr, ni, dr, di) = (z0 * rl, z0 * z0 * t, z0, rl * t);
        let q = dr * dr + di * di;
        let (zr, zi) = ((nr * dr + ni * di) / q, (ni * dr - nr * di) / q);
        let q = (zr + rs).powi(2) + zi * zi;
        let (vr, vi) = ((zr * (zr + rs) + zi * zi) / q, (zi * (zr + rs) - zr * zi) / q);
        for k in 0..20 {
            let t = 100e-9 + k as f64 * 0.37e-9;
            let w = 2.0 * std::f64::consts::PI * f * t;
            let want = vr * w.sin() + vi * w.cos();
            let v = sample(&net, 1e-7, "v(a)", &[t])[0];
            assert!((v - want).abs() < 1e-6, "t={t:e}：{v} 应为 {want}");
        }
    }

    /// 充了电的线对匹配负载放电：一半电压、持续 2·Td 的方波（经典脉冲形成线）；开关在 1 ns 接通
    #[test]
    fn charged_line_makes_a_pulse() {
        let net = "GATE G period=1u on=1n off=900n\nR Ro a 0 1g\nW T1 a 0 b 0 z0=50 td=5n ic=100\nS S1 b c gate=G\nR RL c 0 50\n";
        let v = sample(net, 1e-6, "v(c)", &[0.9e-9, 1.1e-9, 10.9e-9, 11.1e-9]);
        for (v, want) in v.iter().zip([0.0, 50.0, 50.0, 0.0]) {
            assert!((v - want).abs() < 1e-5, "{v} 应为 {want}");
        }
    }

    /// 末端二极管钳位：线上的波让二极管在台阶到达的刻度导通，过冲被削掉
    #[test]
    fn diode_clamp() {
        let net = "V V1 s 0 3.3\nR Rs s a 10\nW T1 a 0 b 0 z0=50 td=1n\nD D1 b c vf=0.5 ron=1\nV V2 c 0 3.3\nR RL b 0 10k\n";
        let v = sample(net, 1e-6, "v(b)", &[1.5e-9])[0];
        // 到达的波 2·V1 = 2·3.3·50/60 串 50 Ω，二极管 3.8 V 串 1 Ω，另有 10 kΩ
        let want = (5.5 / 50.0 + 3.8) / (1.0 / 50.0 + 1.0 + 1e-4);
        assert!((v - want).abs() < 1e-9, "{v} 应为 {want}");
    }

    /// 结果和子步上限无关；分几次跑和一次跑完一样
    #[test]
    fn independent_of_hmax_and_calls() {
        let net = "GATE G period=8n on=1n off=5n\nV V1 s 0 1.35\nS S1 s d gate=G ron=1\nR Rd d 0 60\nR Rs d a 25\nC C0 a 0 1p\nW T1 a 0 j 0 z0=62 td=211p\nW T2 j 0 x 0 z0=50 td=37p\nW T3 j 0 y 0 z0=62 td=123p\nC Cx x 0 1.2p\nC Cy y 0 1.2p\nR Ry y 0 50\n";
        let ts: Vec<f64> = (1..50).map(|k| k as f64 * 0.41e-9).collect();
        let a = sample(net, 1e-6, "v(y)", &ts);
        let b = sample(net, 3e-12, "v(y)", &ts);
        let c = sample(net, 1e-6, "v(y)", &ts[48..]);
        for (x, y) in a.iter().zip(&b) {
            assert!((x - y).abs() < 2e-6, "{x} 和 {y}");
        }
        assert!((a[48] - c[0]).abs() < 1e-6, "{} 和 {}", a[48], c[0]);
    }

    #[test]
    fn mistakes_are_reported() {
        let e = |l: &str| Circuit::parse(&format!("V V1 a 0 1\nR R1 b 0 1\n{l}\n")).err().unwrap_or_default();
        assert!(e("W T1 a 0 b 0 z0=50").contains("td="));
        assert!(e("W T1 a 0 b 0 z0=0 td=1n").contains("z0="));
        assert!(e("W T1 a 0 b 0 z0=50 td=0").contains("td="));
        assert!(e("W T1 a 0 b z0=50 td=1n").contains("W"));
        let c = Circuit::parse("V V1 a 0 1\nR R1 a b 1\nW T1 b 0 c 0 z0=50 td=1n\nR R2 c 0 1\n.period 1u\n").unwrap();
        assert!(Sim::new(&c, 1e-8).unwrap().pss(1e-6, 1, 1e-9).is_err());
    }
}
