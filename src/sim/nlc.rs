// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 随电压变化的电容（cossv=）在仿真里的部分：段边界判据、换段事件、按电压重新定段。
//!
//! 段号编在开关组合位图的高位（见 circuit.rs 文件头）。判据是电压离当前段上界 / 下界的距离（≥ 0 在界内），
//! 和二极管判据一起查越界、求根、查「出界又回来」。越界后段号 ±1，电压、电荷都连续，状态 x 不变，只换 E。
//! 容差 NlCap::tol 是舍入量级：越过边界这么多才算事件。

use super::{earlier, hermite_peak, Guard, Sim};
use crate::circuit::Bits;

impl<'c> Sim<'c> {
    /// 电容 j 两端的电压。x 换成 dx/dt 就是电压的变化率
    fn cap_v(&self, bits: Bits, j: usize, x: &[f64]) -> f64 {
        let (z, nc) = (&self.sys(bits).z, &self.c.nlcaps[j]);
        let at = |n: usize| if n == 0 { 0.0 } else { z.row_dot(n - 1, x) };
        at(nc.a) - at(nc.b)
    }

    /// 离上界（up）/ 下界的距离，≥ 0 在界内；没有这条边界时 +∞
    pub(super) fn cap_margin(&self, bits: Bits, j: usize, up: bool, x: &[f64]) -> f64 {
        let nc = &self.c.nlcaps[j];
        let (lo, hi) = nc.bounds(nc.seg_in(bits));
        let v = self.cap_v(bits, j, x);
        if up { hi - v } else { v - lo }
    }

    /// guard_rates 的最后一段：每颗两格 [离上界, 离下界]，值和变化率（没有边界的格填 0）
    pub(super) fn cap_rates(&self, bits: Bits, x: &[f64], d: &[f64], g: &mut Vec<f64>, m: &mut Vec<f64>) {
        for (j, nc) in self.c.nlcaps.iter().enumerate() {
            let (mut gs, mut ms) = ([0.0; 2], [0.0; 2]);
            if nc.nseg() > 1 {
                let (lo, hi) = nc.bounds(nc.seg_in(bits));
                let (v, dv) = (self.cap_v(bits, j, x), self.cap_v(bits, j, d));
                if hi.is_finite() {
                    (gs[0], ms[0]) = (hi - v, -dv);
                }
                if lo.is_finite() {
                    (gs[1], ms[1]) = (v - lo, dv);
                }
            }
            g.extend(gs);
            m.extend(ms);
        }
    }

    /// 电压越过了当前段的哪一边（超出容差）：Some(true) = 上界
    fn cap_out(&self, bits: Bits, j: usize, x: &[f64]) -> Option<bool> {
        let nc = &self.c.nlcaps[j];
        if nc.nseg() <= 1 {
            return None;
        }
        let (lo, hi) = nc.bounds(nc.seg_in(bits));
        let v = self.cap_v(bits, j, x);
        if v > hi + nc.tol(hi) {
            Some(true)
        } else if v < lo - nc.tol(lo) {
            Some(false)
        } else {
            None
        }
    }

    /// 子步终点越过段边界的，加进候选
    pub(super) fn cap_cands(&self, bits: Bits, x1: &[f64], cands: &mut Vec<Guard>) {
        cands.extend((0..self.c.nlcaps.len()).filter_map(|j| self.cap_out(bits, j, x1).map(|up| Guard::Cap(j, up))));
    }

    /// 子步两端都在段内、中间越过段边界又回来（电压振铃贴着边界）：最早的位置 s∈(0,1)
    pub(super) fn cap_excursion(&self, bits: Bits, g0v: &[f64], m0v: &[f64], g1v: &[f64], m1v: &[f64], h: f64) -> Option<f64> {
        let n0 = self.c.switches.len() + self.c.knees.len() + self.c.limits.len();
        let mut best = None;
        for (j, nc) in self.c.nlcaps.iter().enumerate().filter(|(_, nc)| nc.nseg() > 1) {
            let (lo, hi) = nc.bounds(nc.seg_in(bits));
            for (e, b) in [(n0 + 2 * j, hi), (n0 + 2 * j + 1, lo)] {
                if b.is_finite() {
                    let (g0, g1) = (-g0v[e], -g1v[e]);
                    best = earlier(best, hermite_peak(g0, -m0v[e] * h, g1, -m1v[e] * h, nc.tol(b).max(g0).max(g1)));
                }
            }
        }
        best
    }

    /// 段号和电压对不上的按电压重新定段；改了返回 true
    pub(super) fn reseg(&mut self, bits: Bits) -> bool {
        let nb = (0..self.c.nlcaps.len()).filter(|&j| self.cap_out(bits, j, &self.s.x).is_some()).fold(bits, |b, j| {
            let nc = &self.c.nlcaps[j];
            nc.with_seg(b, nc.seg_of(self.cap_v(bits, j, &self.s.x)))
        });
        self.s.bits = nb;
        nb != bits
    }

    /// 换段事件：段号 ±1；一个刻度跨过几段时直接按电压定
    pub(super) fn cap_step(&mut self, bits: Bits, j: usize, up: bool) {
        let nc = &self.c.nlcaps[j];
        let (k, kv) = (nc.seg_in(bits), nc.seg_of(self.cap_v(bits, j, &self.s.x)));
        let nk = if up { (k + 1).max(kv) } else { k.saturating_sub(1).min(kv) };
        self.s.bits = nc.with_seg(self.s.bits, nk.min(nc.nseg() - 1));
    }
}

#[cfg(test)]
mod tests {
    use crate::circuit::Circuit;
    use crate::nlcap::{parse_table, table_qw};
    use crate::sim::Sim;

    /// 超结管量级的 Coss 形状（0 V 几 nF、几十伏掉到几十 pF）
    const SJ: &str = "0:3n,10:1.5n,20:600p,30:150p,40:60p,60:45p,100:40p,200:32p,400:28p";

    fn llc(coss: &str) -> String {
        std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/examples/llc_400v12v.cir"))
            .unwrap()
            .replace("coss=150p", coss)
    }

    fn rows(net: &str, t_end: f64) -> Vec<crate::sim::Row> {
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.rec = Some(vec![]);
        s.run_until(t_end).unwrap();
        s.rec.take().unwrap()
    }

    /// ① 常数表 = 线性 coss=：逐点逐位一致（含只在工作范围外才变的多段表：段号位有了但不换段）
    #[test]
    fn constant_table_matches_linear_bitwise() {
        let base = rows(&llc("coss=150p"), 60e-6);
        assert!(base.len() > 500);
        for tab in ["cossv=0:150p,400:150p", "cossv=0:150p", "cossv=0:150p,500:150p,600:50p"] {
            let net = llc(tab);
            let c = Circuit::parse(&net).unwrap();
            let r = rows(&net, 60e-6);
            assert_eq!(r.len(), base.len(), "{tab}");
            for (a, b) in base.iter().zip(&r) {
                assert!(a.t == b.t && a.kind == b.kind && a.bits == b.bits && a.gates == b.gates && a.vals == b.vals,
                    "{tab}: t={} vs {}", a.t, b.t);
            }
            if tab.contains("600") {
                assert!(c.nlcaps.iter().all(|nc| nc.nseg() > 1 && nc.width > 0), "{tab} 应是多段");
            } else {
                assert!(c.nlcaps.iter().all(|nc| nc.nseg() == 1), "{tab} 应是一段");
            }
        }
    }

    /// ② 近似理想电流源（1 kH 电感带 1 A 初始电流，充电过程中电流变化 < 1e-7）给 C(v) 充电：
    /// 任一时刻 Q(v(t)) = I·t；到表尾 400 V 的时刻 = Qoss_表(400)/I（表的对数插值解析积分）；
    /// 电容储能 = W(v) = 电感放出的能量，能量对账闭合
    #[test]
    fn current_source_charges_nonlinear_cap() {
        let net = format!("L LI 0 n 1k ic=1\nM Q1 n 0 gate=G ron=1 vf=0.7 cossv={SJ}\nGATE G period=1 on=0 off=0\n");
        let c = Circuit::parse(&net).unwrap();
        let nc = &c.nlcaps[0];
        let pts = parse_table(SJ).unwrap();
        let (q400, w400) = table_qw(&pts, 400.0);
        let t400 = q400 / 1.0;
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.energy_start().unwrap();
        let (pv, pi) = (c.probe_index("v(n)").unwrap(), c.probe_index("i(LI)").unwrap());
        // 中途若干时刻：电荷守恒
        for k in 1..=20 {
            let t = t400 * k as f64 / 20.0;
            s.run_until(t).unwrap();
            let v = s.probe_val(pv);
            let q = nc.q(v);
            assert!((q / (1.0 * s.s.t) - 1.0).abs() < 1e-6, "t={} v={v} Q={q} I·t={}", s.s.t, s.s.t);
        }
        let v = s.probe_val(pv);
        assert!((v / 400.0 - 1.0).abs() < 1e-6, "Qoss(400)/I 时刻 v={v}");
        assert!(s.stats.cap_events as usize >= nc.nseg() - 2, "换段 {} 次，段数 {}", s.stats.cap_events, nc.nseg());
        // 能量：电感放出 ½L(i0² − i1²) = L·Δi·(i0+i1)/2 = 电容储能 W(v)
        let i1 = s.probe_val(pi);
        let e_l = 1e3 * (1.0 - i1) * (1.0 + i1) / 2.0;
        let r = s.energy_stop().unwrap();
        let st = r.stored.iter().find(|x| x.0 == "Q1.coss").unwrap();
        assert!((st.2 - nc.w(v)).abs() < 1e-12 * st.2 && st.1 == 0.0, "{st:?}");
        assert!((e_l / st.2 - 1.0).abs() < 1e-6, "电感放能 {e_l} 电容储能 {}", st.2);
        // 对账残差的舍入参照是电感的 500 J 储能（Δ储能是两个 500 J 相减）
        assert!(r.balance.abs() < 1e-13 * 500.0, "对账残差 {}", r.balance);
        // 模型储能 vs 表的解析 Eoss：段内电容取平均的差 < 0.4 %
        assert!((st.2 / w400 - 1.0).abs() < 4e-3, "W 模型 {} 表 {w400}", st.2);
    }

    /// 整机 LLC 换上超结管形状的 C(v)：几千次换段后能量对账仍闭合（储能用 W(v)，段内 dW/dt = v·i）
    #[test]
    fn llc_nonlinear_energy_balance() {
        let net = llc(&format!("cossv={SJ}"));
        let c = Circuit::parse(&net).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.run_until(20e-6).unwrap();
        s.energy_start().unwrap();
        s.run_until(60e-6).unwrap();
        let r = s.energy_stop().unwrap();
        let src: f64 = r.terms.iter().filter(|t| t.1).map(|t| t.2).sum();
        assert!(s.stats.cap_events > 1000, "{:?}", s.stats);
        assert!(r.balance.abs() < 1e-7 * src, "残差 {:e}，源 {src:e}", r.balance);
    }

    /// ③ 半桥 ZVS 换流：下管关断后恒流 I 给开关节点充电，上管 Coss 放电、下管 Coss 充电。
    /// 电荷平衡：I·(t − t_off) = [Q(v) − Q(Vin − v)] − [Q(v0) − Q(Vin − v0)]；
    /// v 到 Vin（上管体二极管 vf=0 开通）用时 ≈ 2·Qoss(Vin)/I
    #[test]
    fn half_bridge_zvs_charge_balance() {
        let i0 = 2.0;
        let net = format!(
            "V Vg vin 0 400\nM Q1 vin sw gate=HS ron=1m vf=0 rd=1m cossv={SJ}\nM Q2 sw 0 gate=LS ron=1m vf=0 rd=1m cossv={SJ}\n\
             L LR 0 sw 1k ic={i0}\nGATE HS period=1 on=0 off=0\nGATE LS period=1 on=0 off=1u\n.ic v(sw)=0\n"
        );
        let c = Circuit::parse(&net).unwrap();
        let nc = &c.nlcaps[0];
        let f = |v: f64| nc.q(v) - nc.q(400.0 - v);
        let mut s = Sim::new(&c, 1e-7).unwrap();
        s.rec = Some(vec![]);
        let pv = c.probe_index("v(sw)").unwrap();
        s.run_until(1e-6).unwrap();
        let t_off = s.s.t;
        let v0 = s.probe_val(pv); // 下管导通压降 I·Ron
        assert!((v0 - i0 * 1e-3).abs() < 1e-6, "v0={v0}");
        let t_hand = (f(400.0) - f(v0)) / i0;
        // 换流途中：电荷平衡逐点成立
        for k in 1..10 {
            s.run_until(t_off + t_hand * k as f64 / 10.0).unwrap();
            let v = s.probe_val(pv);
            let q = i0 * (s.s.t - t_off);
            assert!(((f(v) - f(v0)) / q - 1.0).abs() < 1e-6, "t={} v={v}", s.s.t);
        }
        s.run_until(t_off + 1.5 * t_hand).unwrap();
        // 上管体二极管开通时刻 = 换流结束
        let d1 = c.switches.iter().position(|x| x.name == "Q1.d").unwrap();
        let rows = s.rec.take().unwrap();
        let t_end = rows.iter().find(|r| r.kind == 2 && r.bits >> d1 & 1 == 1).expect("上管体二极管没开通").t;
        let t_sim = t_end - t_off;
        assert!((t_sim / t_hand - 1.0).abs() < 1e-6, "仿真 {t_sim:e} s，手算 {t_hand:e} s");
        // 和表的解析 Qoss：2·Qoss(400)/I（只差 v0 那一点点）
        let pts = parse_table(SJ).unwrap();
        let t_tab = 2.0 * table_qw(&pts, 400.0).0 / i0;
        assert!((t_sim / t_tab - 1.0).abs() < 3e-4, "仿真 {t_sim:e} s，2Qoss/I {t_tab:e} s");
        assert!(s.stats.cap_events > 40, "{:?}", s.stats);
    }
}
