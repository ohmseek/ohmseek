// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 电压相关电容 C(v)（MOSFET 非线性 Coss，网表 `M … cossv=V1:C1,V2:C2,…`）。
//!
//! ## 为什么网表给 C(V) 表、内核按 Q(v) 算
//!
//! - 手册给的是 Coss(V) 曲线（对数纵轴，全电压范围）；Qoss 一般只给一个点、Eoss 曲线也不是每本都有。
//!   C(V) 表照曲线描点就能写，不用使用者自己积分。
//! - 内核真正守恒的是电荷：表在相邻两点之间按**对数插值**（C 在 V 上指数变化，和手册对数纵轴上的直线一致），
//!   解析积分出每个子区间的电荷 ΔQ，子区间内的电容取 ΔQ/ΔV。于是 Q(v) 是**连续的分段线性**函数，
//!   在每个子区间端点和表的对数插值积分逐位一致（只差舍入）；段内 dQ/dt = C_k·dv/dt 精确成立，
//!   不是 C(v)·dv/dt 那种段内电容随 v 变、能量不守恒的写法。
//! - 段内电容是常数，所以两次事件之间电路仍是线性定常的，矩阵指数一步跨过的做法不变。
//!   v 穿过段边界是一个事件（和二极管过零一样在精确解上按刻度二分求根），过界后换下一段的电容：
//!   节点电压连续、电荷连续，状态不跳。
//!
//! ## 低压段陡变
//!
//! 超结管低压段 Coss 几伏之内变几十倍。表的相邻两点电容比超过 SEG_RATIO 就在中间按等电压间隔细分
//! （对数插值下等间隔 = 每个子区间电容比相同），保证每段内电容最多差 SEG_RATIO 倍。
//! 段边界的电荷是精确的，电流恒定时到达每个边界的时刻也就是精确的；误差只在段内的波形形状。
//!
//! ## 表外
//!
//! 第一段向下延伸到 −∞、最后一段向上延伸到 +∞（表头、表尾不设边界：表头常写 0 V，导通时 Vds 在 0 附近来回，
//! 设边界会每周期白白多出事件；稳态 Vds 也常正好等于表尾电压）。体二极管导通时的负压段按第一段电容算。
//!
//! 能量：W(v) = ∫₀ᵛ u dQ(u)（= 手册 Eoss 的定义），段内 dW/dt = v·i 精确成立，能量对账（energy_start）用它。

use crate::circuit::Bits;

/// 相邻两段的电容比上限（表的相邻两点超过它就细分）
/// （1.25 时超结管形状的 Eoss(400 V) 比表的解析积分大 0.8 %，1.1 时降到 0.3 % 左右；电荷在段边界上总是精确的）
pub const SEG_RATIO: f64 = 1.1;
/// 段数上限（位图里每颗非线性电容占 ceil(log2 段数) 位）
pub const MAX_SEG: usize = 4096;

/// 解析 `V1:C1,V2:C2,…`（数值可带后缀）。V 严格递增，C > 0。
pub fn parse_table(s: &str) -> Result<Vec<(f64, f64)>, String> {
    let mut pts: Vec<(f64, f64)> = vec![];
    for item in s.split(',') {
        let item = item.trim();
        if item.is_empty() {
            return Err(tr!("cossv= 的表「{s}」里有空项（写成 电压:电容,电压:电容…，中间不要空格）", "the cossv= table '{s}' has an empty item (write VOLTAGE:CAPACITANCE,VOLTAGE:CAPACITANCE,... without spaces)"));
        }
        let (v, c) = item.split_once(':').ok_or_else(|| tr!("cossv= 的「{item}」要写成 电压:电容", "in cossv=, write '{item}' as VOLTAGE:CAPACITANCE"))?;
        let v = crate::circuit::parse_num(v)?;
        let c = crate::circuit::parse_num(c)?;
        if !v.is_finite() || !(c > 0.0 && c.is_finite()) {
            return Err(tr!("cossv= 的「{item}」：电容要大于 0", "in cossv=, '{item}': the capacitance must be positive"));
        }
        if let Some(&(v0, _)) = pts.last() {
            if v <= v0 {
                return Err(tr!("cossv= 的电压要逐个增大（{v0} 之后是 {v}）", "in cossv= the voltages must increase ({v} follows {v0})"));
            }
        }
        pts.push((v, c));
    }
    if pts.is_empty() {
        return Err(tr!("cossv= 的表是空的", "the cossv= table is empty"));
    }
    Ok(pts)
}

/// 表的第 i 个区间 [V_i, V_{i+1}] 上的对数插值 C(v) = C_i·e^{k(v−V_i)}：返回 k
fn log_slope(p0: (f64, f64), p1: (f64, f64)) -> f64 {
    (p1.1 / p0.1).ln() / (p1.0 - p0.0)
}

/// C = c0·e^{k(v−v0)} 在 [x0, x1] 上的 (∫C dv, ∫v·C dv)
fn exp_piece(c0: f64, v0: f64, k: f64, x0: f64, x1: f64) -> (f64, f64) {
    if (k * (x1 - x0)).abs() < 1e-12 && (k * (x0 - v0)).abs() < 1e-12 {
        return (c0 * (x1 - x0), 0.5 * c0 * (x1 * x1 - x0 * x0));
    }
    let e0 = (k * (x0 - v0)).exp();
    // ∫C = c0·e0·(e^{kΔ}−1)/k，用 expm1 免得小 kΔ 时相消
    let q = c0 * e0 * (k * (x1 - x0)).exp_m1() / k;
    let prim = |x: f64| c0 * (k * (x - v0)).exp() * (x / k - 1.0 / (k * k));
    (q, prim(x1) - prim(x0))
}

/// 表本身（对数插值，表外按首尾电容常数外推）从 0 到 v 的 (Q, W) = (∫₀ᵛ C dv, ∫₀ᵛ v·C dv)。
/// 解析积分，做测试的裁判、给报告算手册意义上的 Qoss / Eoss。
pub fn table_qw(pts: &[(f64, f64)], v: f64) -> (f64, f64) {
    // [lo, hi] 上的积分，再按方向给符号
    let (lo, hi, sg) = if v >= 0.0 { (0.0, v, 1.0) } else { (v, 0.0, -1.0) };
    let mut q = 0.0;
    let mut w = 0.0;
    let mut add = |a: f64, b: f64, f: &dyn Fn(f64, f64) -> (f64, f64)| {
        let (a, b) = (a.max(lo), b.min(hi));
        if b > a {
            let (dq, dw) = f(a, b);
            q += dq;
            w += dw;
        }
    };
    let (vf, cf) = pts[0];
    let (vl, cl) = *pts.last().unwrap();
    add(f64::NEG_INFINITY, vf, &|a, b| (cf * (b - a), 0.5 * cf * (b * b - a * a)));
    for p in pts.windows(2) {
        let k = log_slope(p[0], p[1]);
        add(p[0].0, p[1].0, &|a, b| exp_piece(p[0].1, p[0].0, k, a, b));
    }
    add(vl, f64::INFINITY, &|a, b| (cl * (b - a), 0.5 * cl * (b * b - a * a)));
    (sg * q, sg * w)
}

/// 一颗非线性电容：分段常数电容 + 段边界
#[derive(Clone, Debug)]
pub struct NlCap {
    pub name: String,
    pub a: usize,
    pub b: usize,
    /// 网表原表 (V, C)
    pub table: Vec<(f64, f64)>,
    /// 段边界（升序），段 k 覆盖 [vb[k−1], vb[k])，vb[−1] = −∞、vb[段数−1] = +∞
    pub vb: Vec<f64>,
    /// 各段电容（段数 = vb.len() + 1）
    pub cs: Vec<f64>,
    /// 段边界处的 Q、W 原函数（以 vb[0] 为零点）
    qb: Vec<f64>,
    wb: Vec<f64>,
    /// 原函数在 v = 0 的值（Q(0) = W(0) = 0 的平移量）
    q0: f64,
    w0: f64,
    /// 段号在开关组合位图里的位置：bits >> shift 的低 width 位
    pub shift: u32,
    pub width: u32,
}

impl NlCap {
    /// 由 (V, C) 表建分段模型（a、b 是节点号，shift 由 Circuit 分配）
    pub fn from_table(name: &str, a: usize, b: usize, pts: &[(f64, f64)]) -> Result<NlCap, String> {
        if pts.is_empty() {
            return Err(tr!("{name}：cossv= 的表是空的", "{name}: the cossv= table is empty"));
        }
        // 1) 细分：每个表区间按电容比切成等电压间隔的子区间，子区间电容 = 解析 ΔQ / ΔV
        let mut edges: Vec<f64> = vec![]; // 子区间端点（含表头表尾）
        let mut caps: Vec<f64> = vec![]; // 子区间电容
        edges.push(pts[0].0);
        for p in pts.windows(2) {
            let r = (p[1].1 / p[0].1).abs().ln().abs();
            let m = ((r / SEG_RATIO.ln()) - 1e-9).ceil().max(1.0) as usize;
            if caps.len() + m > MAX_SEG {
                return Err(tr!("{name}：cossv= 的表要分成 {MAX_SEG} 段以上，相邻两点的电容差得太多", "{name}: the cossv= table needs more than {MAX_SEG} segments; adjacent capacitances differ too much"));
            }
            let k = log_slope(p[0], p[1]);
            let h = (p[1].0 - p[0].0) / m as f64;
            for j in 0..m {
                let x0 = p[0].0 + j as f64 * h;
                let x1 = if j + 1 == m { p[1].0 } else { p[0].0 + (j + 1) as f64 * h };
                if p[0].1 == p[1].1 {
                    caps.push(p[0].1); // 常数区间：原值照抄（常数表要和 coss= 逐位一致）
                } else {
                    let (dq, _) = exp_piece(p[0].1, p[0].0, k, x0, x1);
                    caps.push(dq / (x1 - x0));
                }
                edges.push(x1);
            }
        }
        if caps.is_empty() {
            caps.push(pts[0].1); // 单点表 = 常数电容
        }
        // 2) 内部边界 = 子区间之间的端点（不含表头表尾：首尾段向外延伸）；相邻两段电容相同就合并
        let mut vb: Vec<f64> = vec![];
        let mut cs: Vec<f64> = vec![caps[0]];
        for (i, &c) in caps.iter().enumerate().skip(1) {
            let last = *cs.last().unwrap();
            if (c - last).abs() <= 1e-12 * c.abs().max(last.abs()) {
                continue;
            }
            vb.push(edges[i]);
            cs.push(c);
        }
        // 3) 原函数
        let mut qb = vec![0.0; vb.len()];
        let mut wb = vec![0.0; vb.len()];
        for i in 1..vb.len() {
            qb[i] = qb[i - 1] + cs[i] * (vb[i] - vb[i - 1]);
            wb[i] = wb[i - 1] + 0.5 * cs[i] * (vb[i] * vb[i] - vb[i - 1] * vb[i - 1]);
        }
        let nseg = cs.len();
        let width = if nseg <= 1 { 0 } else { usize::BITS - (nseg - 1).leading_zeros() };
        let mut nc = NlCap { name: name.into(), a, b, table: pts.to_vec(), vb, cs, qb, wb, q0: 0.0, w0: 0.0, shift: 0, width };
        nc.q0 = nc.prim(0.0).0;
        nc.w0 = nc.prim(0.0).1;
        Ok(nc)
    }

    pub fn nseg(&self) -> usize {
        self.cs.len()
    }

    /// v 所在的段（边界上的点归上面那段）
    pub fn seg_of(&self, v: f64) -> usize {
        self.vb.partition_point(|&b| b <= v)
    }

    /// 位图里的段号
    #[inline]
    pub fn seg_in(&self, bits: Bits) -> usize {
        if self.width == 0 { 0 } else { (bits >> self.shift & (((1 as Bits) << self.width) - 1)) as usize }
    }

    /// 把段号 k 写进位图
    #[inline]
    pub fn with_seg(&self, bits: Bits, k: usize) -> Bits {
        if self.width == 0 {
            return bits;
        }
        let m = (((1 as Bits) << self.width) - 1) << self.shift;
        (bits & !m) | ((k as Bits) << self.shift)
    }

    /// 段 k 的电压范围 [lo, hi)（首段 lo = −∞，末段 hi = +∞）
    pub fn bounds(&self, k: usize) -> (f64, f64) {
        let lo = if k == 0 { f64::NEG_INFINITY } else { self.vb[k - 1] };
        let hi = if k == self.vb.len() { f64::INFINITY } else { self.vb[k] };
        (lo, hi)
    }

    /// 段边界判据的容差（V）：越过边界这么多才算事件 / 才重新定段（舍入量级，不影响精度）
    pub fn tol(&self, bound: f64) -> f64 {
        1e-9f64.max(1e-12 * bound.abs())
    }

    /// 小信号电容 dQ/dv（分段常数）
    pub fn c_of(&self, v: f64) -> f64 {
        self.cs[self.seg_of(v)]
    }

    /// 原函数 (Q, W)，零点在 vb[0]（没有边界时在 0）
    fn prim(&self, v: f64) -> (f64, f64) {
        if self.vb.is_empty() {
            let c = self.cs[0];
            return (c * v, 0.5 * c * v * v);
        }
        let k = self.seg_of(v);
        let (i, c) = if k == 0 { (0, self.cs[0]) } else { (k - 1, self.cs[k]) };
        let x = self.vb[i];
        (self.qb[i] + c * (v - x), self.wb[i] + 0.5 * c * (v * v - x * x))
    }

    /// 电荷 Q(v) = ∫₀ᵛ C dv（模型本身的，分段线性）
    pub fn q(&self, v: f64) -> f64 {
        self.prim(v).0 - self.q0
    }

    /// 储能 W(v) = ∫₀ᵛ v dQ（模型本身的；= 手册 Eoss 的定义）
    pub fn w(&self, v: f64) -> f64 {
        self.prim(v).1 - self.w0
    }

    /// 能量等效电容 2W(v)/v²、电荷等效电容 Q(v)/v（手册 Co(er)、Co(tr) 的定义；v ≠ 0）
    pub fn c_er(&self, v: f64) -> f64 {
        2.0 * self.w(v) / (v * v)
    }
    pub fn c_tr(&self, v: f64) -> f64 {
        self.q(v) / v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 超结管量级的形状：0 V 几 nF，几十伏掉到几十 pF
    const SJ: &str = "0:3n,10:1.5n,20:600p,30:150p,40:60p,60:45p,100:40p,200:32p,400:28p";

    #[test]
    fn parse_and_reject() {
        let t = parse_table("0:1n,10:500p,400:50p").unwrap();
        assert_eq!(t, vec![(0.0, 1e-9), (10.0, 500e-12), (400.0, 50e-12)]);
        for bad in ["", "0:1n,,10:2n", "0-1n", "0:1n,0:2n", "10:1n,5:2n", "0:0", "0:-1p"] {
            assert!(parse_table(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn constant_table_is_one_segment() {
        let c = NlCap::from_table("x", 1, 0, &parse_table("0:200p,100:200p,400:200p").unwrap()).unwrap();
        assert_eq!(c.nseg(), 1);
        assert_eq!(c.width, 0);
        assert_eq!(c.cs[0], 200e-12);
        assert!((c.q(400.0) - 200e-12 * 400.0).abs() < 1e-24);
        assert!((c.w(-3.0) - 0.5 * 200e-12 * 9.0).abs() < 1e-24);
        let c1 = NlCap::from_table("x", 1, 0, &[(0.0, 47e-12)]).unwrap();
        assert_eq!((c1.nseg(), c1.cs[0]), (1, 47e-12));
    }

    /// 段边界上的电荷 = 表的对数插值解析积分；每段电容比不超过 SEG_RATIO
    #[test]
    fn charge_exact_at_breakpoints() {
        let pts = parse_table(SJ).unwrap();
        let c = NlCap::from_table("x", 1, 0, &pts).unwrap();
        assert!(c.nseg() > 20 && c.nseg() <= 64, "nseg={}", c.nseg());
        for w in c.cs.windows(2) {
            assert!(w[0] / w[1] <= SEG_RATIO * (1.0 + 1e-9) && w[1] / w[0] <= SEG_RATIO * (1.0 + 1e-9));
        }
        for &v in &c.vb {
            let (qt, _) = table_qw(&pts, v);
            assert!((c.q(v) / qt - 1.0).abs() < 1e-12, "v={v} q={} 表={qt}", c.q(v));
        }
        // 表头 0 V 以上第一段：Q(0) = 0；表尾 400 V 也是子区间端点
        assert_eq!(c.q(0.0), 0.0);
        assert!((c.q(400.0) / table_qw(&pts, 400.0).0 - 1.0).abs() < 1e-12);
        // 段内 Q 线性、能量 = ∫v dQ：数值积分对照
        let n = 200_000;
        let (mut q, mut w) = (0.0, 0.0);
        for i in 0..n {
            let (v0, v1) = (400.0 * i as f64 / n as f64, 400.0 * (i + 1) as f64 / n as f64);
            let dq = c.q(v1) - c.q(v0);
            q += dq;
            w += 0.5 * (v0 + v1) * dq;
        }
        assert!((q / c.q(400.0) - 1.0).abs() < 1e-12);
        assert!((w / c.w(400.0) - 1.0).abs() < 1e-9, "w={w} W={}", c.w(400.0));
        // 模型能量 vs 表的解析 Eoss：段内电容取平均造成的差（电荷在边界上精确，能量差在段内形状）
        let (_, wt) = table_qw(&pts, 400.0);
        assert!((c.w(400.0) / wt - 1.0).abs() < 4e-3, "W 模型 {} 表 {wt} 差 {:e}", c.w(400.0), c.w(400.0) / wt - 1.0);
    }

    #[test]
    fn table_integral_exact_for_exponential() {
        // 两点表 = 一条指数：∫₀¹⁰ 1n·e^{−v ln2/10} dv = 1n·10/ln2·(1 − 1/2)
        let pts = [(0.0, 1e-9), (10.0, 0.5e-9)];
        let (q, _) = table_qw(&pts, 10.0);
        let want = 1e-9 * 10.0 / 2f64.ln() * 0.5;
        assert!((q / want - 1.0).abs() < 1e-14, "{q} {want}");
        // 表外常数外推
        let (q2, w2) = table_qw(&pts, 20.0);
        assert!((q2 - want - 0.5e-9 * 10.0).abs() < 1e-22);
        assert!(w2 > 0.0);
        let (qn, wn) = table_qw(&pts, -2.0);
        assert!((qn + 2e-9).abs() < 1e-22 && (wn - 0.5 * 1e-9 * 4.0).abs() < 1e-22);
    }

    #[test]
    fn segment_bits_roundtrip() {
        let mut c = NlCap::from_table("x", 1, 0, &parse_table(SJ).unwrap()).unwrap();
        c.shift = 7;
        let bits = 0b101 as Bits | 1 << 63;
        for k in 0..c.nseg() {
            let b2 = c.with_seg(bits, k);
            assert_eq!(c.seg_in(b2), k);
            assert_eq!(b2 & 0x7f, 0b101);
            assert_eq!(b2 >> 63, 1);
        }
        // seg_of 和 bounds 一致
        for k in 0..c.nseg() {
            let (lo, hi) = c.bounds(k);
            let v = if lo.is_finite() && hi.is_finite() { 0.5 * (lo + hi) } else if lo.is_finite() { lo + 1.0 } else { hi - 1.0 };
            assert_eq!(c.seg_of(v), k);
        }
    }
}
