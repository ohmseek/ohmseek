// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 运行时 / 输入检查：
//! - 时间刻度范围（hmax、结束时刻、门极时刻）：超出幂表或 i64 刻度能表示的范围时明确报错，不再越界 panic 或静默截断；
//! - 状态出现 NaN / Inf 立即报错（指出时刻和首个非有限的量）；
//! - 周期稳态打靶前检查各门极周期、交流源频率和打靶周期是否整除；
//! - 周期稳态打靶的收敛判据：相对残差 < tol，或停滞在刻度量化 / 舍入的残差底（PssMonitor）；
//! - 电感电流没有续流通路、被投影强制改变（清零）时计数并累计丢弃的储能（stats + 首次告警）。

use super::{from_ticks, to_ticks, Sim, G_FLOAT, LEVELS, TICK};
use crate::circuit::Bits;

/// 能表示的最长时间（刻度）：2^62 个刻度 ≈ 4096 s。
/// hmax 必须小于它（幂表 0..LEVELS−1 级只覆盖 n < 2^62）；结束时刻、门极周期 / 时刻不超过它，
/// 门极下一个边沿 p + k·period 就不会接近 i64 上限。
pub const MAX_TICKS: i64 = 1i64 << LEVELS;

/// 可表示的最长时间（s）
pub fn t_max() -> f64 {
    from_ticks(MAX_TICKS)
}

/// 时间 → 刻度，带检查：非有限、为负、超过 MAX_TICKS 都报错（to_ticks 是饱和转换，越界会静默截断）
pub fn ticks_checked(what: &str, t: f64) -> Result<i64, String> {
    if !t.is_finite() || t < 0.0 {
        return Err(tr!("{what} = {t} 不是有效时间（要有限且 ≥ 0）", "{what} = {t} is not a valid time (must be finite and >= 0)"));
    }
    if t > t_max() {
        return Err(tr!("{what} = {t:e} s 超出可表示的上限 {:.0} s（2^{LEVELS} 个刻度）", "{what} = {t:e} s is beyond the representable limit of {:.0} s (2^{LEVELS} ticks)", t_max()));
    }
    Ok(to_ticks(t))
}

/// hmax → 刻度：0、NaN、负、小于 1 个刻度、不小于上限都报错
pub(super) fn hmax_ticks(hmax: f64) -> Result<i64, String> {
    if !(hmax.is_finite() && hmax >= TICK) {
        return Err(tr!("hmax = {hmax:e} s 无效：要是有限值且不小于 1 个时间刻度（{TICK:e} s）", "hmax = {hmax:e} s is invalid: it must be finite and at least one time tick ({TICK:e} s)"));
    }
    let n = ticks_checked("hmax", hmax)?;
    if n >= MAX_TICKS {
        return Err(tr!("hmax = {hmax:e} s 太大：要小于 {:.0} s（2^{LEVELS} 个刻度）", "hmax = {hmax:e} s is too large: it must be below {:.0} s (2^{LEVELS} ticks)", t_max()));
    }
    Ok(n)
}

/// 门极时刻表换成刻度前的范围检查（只管溢出；周期为 0、on == off 之类的语义检查在网表解析里）
pub(super) fn check_gate_times(c: &crate::circuit::Circuit) -> Result<(), String> {
    for g in c.gates.iter().filter(|g| !g.ext) {
        for (k, v) in [("period", g.period), ("on", g.on), ("off", g.off)] {
            if !v.is_finite() || v.abs() > t_max() {
                return Err(tr!("门极 {} 的 {k} = {v:e} s 超出可表示范围（|t| ≤ {:.0} s）", "gate {}: {k} = {v:e} s is outside the representable range (|t| <= {:.0} s)", g.name, t_max()));
            }
        }
    }
    Ok(())
}

/// 打靶停滞：连续这么多次迭代，残差都没降到此前最好值的一半以下
pub(super) const PSS_STALL: usize = 4;
/// 打靶残差底：事件时刻（门极边沿、二极管过零）只能求到 1 个刻度，周期里每个事件差 ±1 刻度，
/// x(T) 就沿轨迹方向差几个 |ẋⱼ|·TICK——牛顿把残差压到这里以后只是在量化噪声里来回跳。
/// 例：LLC 400 V → 24 V（谐振电容 dv/dt ≈ 2e9 V/s），残差停在 ±1.9e-6 V ≈ 1 个刻度 × ẋ。
const PSS_FLOOR_K: f64 = 8.0;
/// 再加浮点舍入（相对最大状态量）
const PSS_FP: f64 = 64.0 * f64::EPSILON;

/// 分量 j 的残差底（绝对量）：xd = 周期起点的 ẋⱼ，xmax = max|x|
pub(super) fn pss_floor(xd: f64, xmax: f64) -> f64 {
    PSS_FLOOR_K * xd.abs() * TICK + PSS_FP * xmax
}

/// 周期稳态打靶的结果
#[derive(Clone, Debug)]
pub struct PssResult {
    /// 牛顿迭代次数（每次 = 跑一个周期算残差）
    pub iters: usize,
    /// 最终状态（收敛那次 / 残差最小那次）的相对残差
    pub residual: f64,
    /// 那次离残差底几倍：maxⱼ |rⱼ| / floorⱼ（≤ 1 = 每个分量都在残差底以内）
    pub floor_ratio: f64,
    /// 残差 < tol，或停滞在残差底以内
    pub converged: bool,
    /// 收敛是因为停滞在残差底（残差 ≥ tol：tol 比仿真器能分辨的还小）
    pub floor_limited: bool,
    /// 没收敛时：最后几次迭代残差已停滞（在残差底以上，再迭代也没用）；false = 迭代次数用完时还在下降
    pub stalled: bool,
    /// 每次迭代的相对残差
    pub history: Vec<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PssStep {
    Continue,
    /// 残差 < tol
    Converged,
    /// 停滞，残差最小那次每个分量都在残差底以内：算收敛
    AtFloor,
    /// 迭代次数用完，最后几次停滞在残差底以上：没收敛
    Stalled,
    /// 迭代次数用完：没收敛
    MaxIter,
}

/// 打靶收敛判据（只看残差序列，和仿真解耦，方便单测）
pub(super) struct PssMonitor {
    tol: f64,
    maxit: usize,
    hist: Vec<f64>,
    best: f64,
    best_at_floor: bool,
}

impl PssMonitor {
    pub(super) fn new(tol: f64, maxit: usize) -> Self {
        PssMonitor { tol, maxit, hist: vec![], best: f64::INFINITY, best_at_floor: false }
    }
    pub(super) fn iters(&self) -> usize {
        self.hist.len()
    }
    pub(super) fn best(&self) -> f64 {
        self.best
    }
    pub(super) fn history(&self) -> &[f64] {
        &self.hist
    }
    /// 记一次迭代：res = 相对残差，at_floor = 这次每个分量都在残差底以内
    pub(super) fn step(&mut self, res: f64, at_floor: bool) -> PssStep {
        self.hist.push(res);
        if res < self.best {
            self.best = res;
            self.best_at_floor = at_floor;
        }
        if res < self.tol {
            return PssStep::Converged;
        }
        let n = self.hist.len();
        let stalled = n > PSS_STALL && {
            let before = self.hist[..n - PSS_STALL].iter().copied().fold(f64::INFINITY, f64::min);
            let recent = self.hist[n - PSS_STALL..].iter().copied().fold(f64::INFINITY, f64::min);
            !(recent < 0.5 * before)
        };
        if stalled && self.best_at_floor {
            return PssStep::AtFloor;
        }
        // 停滞在残差底以上不提前停：离解远时无阻尼牛顿可能先徘徊几步，给满 maxit 次
        if n >= self.maxit {
            return if stalled { PssStep::Stalled } else { PssStep::MaxIter };
        }
        PssStep::Continue
    }
}

/// 投影后电感储能下降超过它（相对投影前电感储能）才算「电感电流被强制改变」：
/// 电容并联合并（Coss 硬开通）这类投影只动电容电荷，电感储能只差舍入。
const CUT_REL: f64 = 1e-9;

impl<'c> Sim<'c> {
    /// 状态有限性检查：出现 NaN / Inf 返回 Err，带时刻、开关组合和首个非有限的量
    /// （优先报电感电流、电容节点电压这类储能量的探针名，找不到就报状态下标）。
    pub fn check_finite(&mut self) -> Result<(), String> {
        let Some(k) = self.s.x.iter().position(|v| !v.is_finite()) else { return Ok(()) };
        let bits = self.s.bits;
        let c = self.c;
        let mut what = tr!("状态 x[{k}] = {}", "state x[{k}] = {}", self.s.x[k]);
        if self.ensure(bits).is_ok() {
            let vals = self.sys(bits).p.matvec(&self.s.x);
            let mut order: Vec<usize> = vec![];
            for el in &c.elems {
                match el.kind {
                    'L' => order.extend(c.probe_index(&format!("i({})", el.name))),
                    'C' => {
                        for nd in [el.a, el.b] {
                            if nd > 0 {
                                order.push(nd - 1); // 节点电压探针按节点顺序排在最前
                            }
                        }
                    }
                    _ => {}
                }
            }
            order.extend(0..c.probes.len());
            if let Some(&p) = order.iter().find(|&&p| p < vals.len() && !vals[p].is_finite()) {
                what = tr!("{} = {}（状态 x[{k}]）", "{} = {} (state x[{k}])", c.probes[p].name, vals[p]);
            }
        }
        Err(tr!(
            "t={:.9e}：状态出现非有限值（NaN / Inf），首个：{what}；开关 [{}]。电路在发散（负电阻、元件值为 0 或网表写错？），停止仿真", "t={:.9e}: non-finite state (NaN / Inf), first one: {what}; switches [{}]. The circuit is diverging (negative resistance, zero element value or a netlist mistake?); simulation stopped",
            self.s.t,
            c.describe_bits(bits)
        ))
    }

    /// 周期稳态打靶前的检查：各周期门极的周期、交流源的周期都要整除打靶周期，否则 x(T) = x(0) 不是稳态。
    /// 门极允许每个门极周期 ±0.5 刻度的取整误差。
    pub fn check_pss_period(&self, period: f64) -> Result<(), String> {
        let pt = ticks_checked(crate::lang::pick("稳态周期", "steady-state period"), period)?;
        if pt <= 0 {
            return Err(tr!("稳态周期 = {period:e} s 必须大于 0", "steady-state period = {period:e} s must be greater than 0"));
        }
        for (g, gt) in self.c.gates.iter().zip(&self.gtk) {
            if gt.ext {
                continue; // 外部门极由控制器驱动，不在网表时刻表里
            }
            let gp = gt.period;
            let k = if gp > 0 { (pt + gp / 2) / gp } else { 0 };
            let ok = k >= 1 && k.checked_mul(gp).is_some_and(|kg| (pt - kg).abs() <= k);
            if !ok {
                return Err(tr!(
                    "稳态周期 {period:e} s 不是门极 {} 周期 {:e} s 的整数倍（比值 {:.6}）：打靶的 x(T) = x(0) 不是周期稳态。\
                     用 .period 给出所有门极周期和交流源周期的公倍数", "the steady-state period {period:e} s is not a multiple of the period of gate {}, {:e} s (ratio {:.6}): x(T) = x(0) would not be a periodic steady state. Set .period to a common multiple of all gate and AC source periods",
                    g.name,
                    g.period,
                    period / g.period
                ));
            }
        }
        let tp = from_ticks(pt);
        for &w in &self.c.omega {
            let f = w / (2.0 * std::f64::consts::PI);
            let r = f * tp;
            let n = r.round();
            if n < 1.0 || (r - n).abs() > 1e-9 * n {
                return Err(tr!(
                    "稳态周期 {period:e} s 不是交流源周期 {:e} s（{f} Hz）的整数倍（比值 {r:.9}）：打靶的 x(T) = x(0) 不是周期稳态", "the steady-state period {period:e} s is not a multiple of the AC source period {:e} s ({f} Hz) (ratio {r:.9}): x(T) = x(0) would not be a periodic steady state",
                    1.0 / f
                ));
            }
        }
        Ok(())
    }

    /// settle 里的强制换流投影（让路失败、约束残差是物理量级）：计数；电感储能下降的另记一次「电感电流被强制清零」
    /// 和丢弃的储能（J）。首次发生时不管 OHMSEEK_TRACE 都打一行警告，之后只计数（stats，命令行结束时汇总）。
    pub(super) fn note_forced(&mut self, bits: Bits, xp: &[f64]) {
        self.stats.forced_commutations += 1;
        let c = self.c;
        let p = &self.sys(bits).p;
        let (mut e0, mut e1, mut step) = (0.0, 0.0, 0.0f64);
        for el in c.elems.iter().filter(|e| e.kind == 'L') {
            if let Some(k) = c.probe_index(&format!("i({})", el.name)) {
                let sat = c.sats.iter().find(|s| s.name == el.name);
                let cur = |x: &[f64]| sat.map_or_else(|| p.row_dot(k, x), |s| s.current(x));
                let (i0, i1) = (cur(&self.s.x), cur(xp));
                e0 += c.inductor_energy(el, i0, &self.s.x);
                e1 += c.inductor_energy(el, i1, xp);
                step = step.max((i0 - i1).abs());
            }
        }
        let lost = e0 - e1;
        if !(lost > CUT_REL * e0) {
            return;
        }
        // 上一个开关组合有悬空节点时，断开的开关各带 G_FLOAT 的漏电，电感里就留着这么一点电流：不是真的被切断
        if step <= c.switches.len() as f64 * G_FLOAT * self.quiet_volts(&self.sys(bits).z, &self.s.x) {
            return;
        }
        let st = &mut self.stats;
        st.inductor_cuts += 1;
        st.inductor_cut_j += lost;
        if st.inductor_cut_first.is_none() {
            st.inductor_cut_first = Some(self.s.t);
            eprintln!("{}", tr!(
                "[ohmseek] 警告：t={:.9e} 电感电流没有续流通路，被强制投影（丢弃电感储能 {lost:.3e} J，开关 [{}]）。\
                 物理上是无穷大电压尖峰，网表可能缺续流二极管 / 缓冲电容；之后只计数（stats.inductor_cuts）", "[ohmseek] warning: t={:.9e} an inductor current has no path and was forced to change ({lost:.3e} J of inductor energy discarded, switches [{}]). Physically this is an unbounded voltage spike; the netlist may lack a freewheeling diode or snubber capacitor. Further cases are only counted (stats.inductor_cuts)",
                self.s.t,
                c.describe_bits(bits)
            ));
        }
    }

    /// 结束时的汇总警告（没有就是空）：电感电流被强制清零的次数和累计丢弃储能
    pub fn warnings(&self) -> Vec<String> {
        let st = &self.stats;
        let mut w = vec![];
        if st.inductor_cuts > 0 {
            w.push(tr!(
                "电感电流因无续流通路被强制投影 {} 次（首次 t={:.9e}），累计丢弃电感储能 {:.6e} J", "inductor currents without a path were forced to change {} times (first at t={:.9e}); {:.6e} J of inductor energy discarded in total",
                st.inductor_cuts,
                st.inductor_cut_first.unwrap_or(f64::NAN),
                st.inductor_cut_j
            ));
        }
        w
    }
}

#[cfg(test)]
mod tests {
    use crate::circuit::Circuit;
    use crate::sim::{Sim, TICK};

    /// LLC 400 V → 24 V 半桥（谐振 Lr 57.8 µH / Cr 30 nF / Lm 227 µH，n = 9），Io ≈ 16 A
    pub(crate) const LLC_24V: &str = "V Vdc p 0 4.020000000000e+02
GATE GL period=9.688778344111e-06 on=4.500000000000e-07 off=4.844389172056e-06
GATE GH period=9.688778344111e-06 on=5.294389172056e-06 off=0
M Qh p sw gate=GH ron=1u vf=0 rd=1u
M Ql sw 0 gate=GL ron=1u vf=0 rd=1u
R Rcsw sw csw 1m
C Csw csw 0 4.500000000000e-10
R Rp sw x1 1.200000000000e+00
L Lr x1 x2 5.780000000000e-05
C Cr x2 a 3.000000000000e-08
L Lm a 0 2.270000000000e-04
C Cp a 0 2.200000000000e-10
K T 9.000000000000e+00:1 a 0 s1 s2
R Rs s1 s1r 1.500000000000e-02
D D1 s1r op
D D2 s2 op
D D3 neg s1r
D D4 neg s2
V Vout op neg 2.410000000000e+01
R Rg1 s2 0 1g
R Rg2 neg 0 1g
.ic v(a)=0 v(x2)=2.010000000000e+02
.period 9.688778344111e-06
";

    /// 负电阻让状态指数发散，到 Inf / NaN 时要报错停下，不能静默跑到结束
    #[test]
    fn nan_state_stops() {
        let c = Circuit::parse("C C1 a 0 1u ic=1\nR R1 a 0 -1\nD D1 0 a\nR R2 a 0 1meg\n").unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        let e = s.run_until(2e-3).expect_err("发散到 NaN 还返回成功");
        assert!(e.contains("non-finite") && e.contains("v(a)"), "{e}");
        // 停在发散处（~0.71 ms），没有跑到结束
        assert!(s.s.t < 1e-3, "t={}", s.s.t);
    }

    /// 打靶周期不是门极周期 / 交流源周期的整数倍时报错
    #[test]
    fn pss_period_must_divide() {
        let buck = "V V1 a 0 10\nS S1 a b gate=G ron=1\nL L1 b c 1m\nR R1 c 0 1\nD D1 0 b\nGATE G period=10u on=0 off=4u\n";
        let c = Circuit::parse(buck).unwrap();
        let s = Sim::new(&c, 1e-7).unwrap();
        assert!(s.check_pss_period(10e-6).is_ok());
        assert!(s.check_pss_period(30e-6).is_ok());
        assert!(s.check_pss_period(15e-6).is_err());
        assert!(s.check_pss_period(5e-6).is_err());
        let mut s = Sim::new(&c, 1e-7).unwrap();
        assert!(s.pss(15e-6, 2, 1e-9).is_err());
        // 门极周期不是刻度整数倍时（1/3 µs），3 个周期的取整误差不算不整除
        let c = Circuit::parse(&buck.replace("period=10u on=0 off=4u", "period=3.3333333333333335e-7 on=0 off=1e-7")).unwrap();
        let s = Sim::new(&c, 1e-8).unwrap();
        assert!(s.check_pss_period(1e-6).is_ok());
        // 交流源 50 Hz：20 ms 整除，15 ms 不整除
        let c = Circuit::parse("V V1 a 0 0 amp=10 f=50\nR R1 a b 1\nC C1 b 0 1m\n").unwrap();
        let s = Sim::new(&c, 1e-4).unwrap();
        assert!(s.check_pss_period(20e-3).is_ok());
        assert!(s.check_pss_period(40e-3).is_ok());
        assert!(s.check_pss_period(15e-3).is_err());
    }

    /// 打靶判据。真不收敛（停滞在残差底以上 / 次数用完还在降）不能算收敛；
    /// 停在刻度量化残差底的（LLC 400 V → 24 V 的实测残差序列）算收敛并提前停。
    #[test]
    fn pss_monitor_verdicts() {
        use crate::sim::checks::{PssMonitor, PssStep};
        let feed = |tol: f64, maxit: usize, seq: &[(f64, bool)]| {
            let mut m = PssMonitor::new(tol, maxit);
            for (k, &(r, f)) in seq.iter().enumerate() {
                let s = m.step(r, f);
                if s != PssStep::Continue {
                    return (s, k + 1, m.best());
                }
            }
            (PssStep::Continue, seq.len(), m.best())
        };
        // 实测：二次收敛到 ~3e-9 后在 2.4e-9 ~ 5.5e-9 之间来回跳（每个分量 ≈ 1 刻度 × |ẋ|），第 4 次起都在残差底以内
        let llc = [5.89e-4, 1.88e-5, 2.87e-8, 4.19e-9, 2.50e-9, 5.49e-9, 2.63e-9, 4.26e-9, 3.02e-9, 5.07e-9];
        let seq: Vec<(f64, bool)> = llc.iter().enumerate().map(|(k, &r)| (r, k >= 3)).collect();
        assert_eq!(feed(1e-9, 30, &seq), (PssStep::AtFloor, 8, 2.50e-9));
        // 同一序列 tol 够松：第 3 次就收敛
        assert_eq!(feed(1e-7, 30, &seq).0, PssStep::Converged);
        // 同样的停滞，但残差在残差底以上（比如周期映射在不动点附近不连续）：跑满 maxit，判没收敛
        let seq: Vec<(f64, bool)> = llc.iter().map(|&r| (r * 1e5, false)).cycle().take(30).collect();
        assert_eq!(feed(1e-9, 30, &seq).0, PssStep::Stalled);
        // 线性收敛（每次 ×0.6）不算停滞：次数用完时判没收敛（MaxIter），不提前停
        let seq: Vec<(f64, bool)> = (0..30).map(|k| (0.6f64.powi(k), false)).collect();
        assert_eq!(feed(1e-12, 30, &seq).0, PssStep::MaxIter);
        assert_eq!(feed(1e-12, 30, &seq[..29]).0, PssStep::Continue);
        // 停滞前几次在残差底以内、最好的一次不在：不算收敛
        let seq = [(1e-3, false), (1e-8, false), (2e-8, true), (3e-8, true), (2e-8, true), (2e-8, true)];
        assert_eq!(feed(1e-9, 6, &seq).0, PssStep::Stalled);
    }

    /// LLC 400 V → 24 V、16 A（hmax = T/4000）的打靶，残差停在刻度量化底（1e-9 上下跳，tol 取 1e-11 保证够不着）：
    /// 判收敛（floor_limited），状态停在残差最小那次；只给 3 次迭代时判没收敛。
    #[test]
    fn pss_floor_limited_llc() {
        let c = Circuit::parse(LLC_24V).unwrap();
        let p = c.period.unwrap();
        let mut s = Sim::new(&c, p / 4000.0).unwrap();
        let r = s.pss(p, 20, 1e-11).unwrap();
        assert!(r.converged && r.floor_limited, "{r:?}");
        assert!(r.residual >= 1e-11 && r.residual < 1e-8 && r.floor_ratio <= 1.0, "{r:?}");
        assert!(r.iters < 30, "停在残差底要提前停：{r:?}");
        let mut s = Sim::new(&c, p / 4000.0).unwrap();
        let r = s.pss_with(p, 20, 1e-9, 3).unwrap();
        assert!(!r.converged && !r.floor_limited && r.iters == 3, "{r:?}");
    }

    /// hmax、结束时刻越界明确报错（以前 hmax ≥ 4096 s 越界 panic、tend > 8192 s 静默截断）
    #[test]
    fn tick_range_checked() {
        let c = Circuit::parse("V V1 a 0 1\nR R1 a b 1k\nC C1 b 0 1u\n").unwrap();
        for h in [0.0, f64::NAN, -1e-6, f64::INFINITY, 0.4 * TICK, 1e4, 4096.0] {
            assert!(Sim::new(&c, h).is_err(), "hmax={h} 应报错");
        }
        let mut s = Sim::new(&c, 1.0).unwrap();
        let e = s.run_until(1e4).expect_err("tend 1e4 s 超出刻度上限");
        assert!(e.contains("limit"), "{e}");
        assert_eq!(s.s.tk, 0, "报错前不该开始跑");
        assert!(s.run_until(f64::NAN).is_err());
        assert!(s.run_until_tk(i64::MAX).is_err());
        // 上限以内的大步长（以前 hmax ≥ 4096 s 时幂表下标 62 越界 panic）
        let mut s = Sim::new(&c, 4000.0).unwrap();
        s.run_until(4090.0).unwrap();
        assert!((s.s.t - 4090.0).abs() < 1e-9);
    }

    /// 门极周期 / 时刻超出刻度范围报错（门极边沿 p + k·period 不再有溢出回绕的可能）
    #[test]
    fn gate_time_range_checked() {
        let c = Circuit::parse("V V1 a 0 1\nS S1 a b gate=G\nR R1 b 0 1\nGATE G period=1e5 on=0 off=1\n").unwrap();
        assert!(Sim::new(&c, 1e-3).is_err());
    }

    /// 电感经理想开关切断、无续流，电流被投影清零：要计数并累计丢弃的储能
    #[test]
    fn inductor_cut_counted() {
        let c = Circuit::parse("V V1 a 0 10\nL L1 a b 1m ic=5\nS S1 b 0 gate=G\nGATE G period=10u on=0 off=5u\n").unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.energy_start().unwrap();
        s.run_until(24e-6).unwrap();
        let r = s.energy_stop().unwrap();
        // 每个周期在 5 µs 关断一次：5、15 µs 两次
        assert_eq!(s.stats.inductor_cuts, 2, "{:?}", s.stats);
        // 第一次关断时 i = 5 + 10/1m·5µs = 5.05 A，½LI² = 12.75 mJ
        let e1 = 0.5 * 1e-3 * 5.05f64.powi(2);
        let e2 = 0.5 * 1e-3 * 0.05f64.powi(2);
        assert!((s.stats.inductor_cut_j - (e1 + e2)).abs() < 1e-9, "{:?}", s.stats);
        assert!((s.stats.inductor_cut_first.unwrap() - 5e-6).abs() < 1e-12);
        assert_eq!(s.warnings().len(), 1);
        // 能量对账：电感清零的部分单列，且包含在跳变损耗里
        assert_eq!(r.inductor_cuts, 2);
        assert!((r.inductor_cut_loss - (e1 + e2)).abs() < 1e-9, "{r:?}");
        assert!(r.inductor_cut_loss <= r.jump_loss + 1e-12, "{r:?}");
        assert!(r.balance.abs() < 1e-9, "{r:?}");
    }

    /// 电容并联合并（理想开关硬开通）是正常的电荷守恒投影，不算电感清零
    #[test]
    fn cap_merge_not_counted_as_cut() {
        let c = Circuit::parse("C C1 a 0 1u ic=10\nS S1 a b gate=G ron=0\nC C2 b 0 1u ic=0\nL L1 b d 1m ic=1\nR R1 d 0 1\nGATE G period=1 on=1u off=0.5\n").unwrap();
        let mut s = Sim::new(&c, 2e-7).unwrap();
        s.run_until(2e-6).unwrap();
        assert_eq!(s.stats.forced_commutations, 1, "{:?}", s.stats);
        assert_eq!(s.stats.inductor_cuts, 0, "{:?}", s.stats);
        assert!(s.warnings().is_empty());
    }
}
