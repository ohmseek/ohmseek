// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 能量对账（Sim::energy_start / energy_stop）。
//!
//! 打开后每个提交的子步都按「精确状态 + 分段 Simpson」积分各元件功率：子步从起点按 1, 1, 2, 4, 8 … 个刻度
//! 倍增分段（事件后 Ron·Coss 几 ps 的放电尖峰也分得开），剩下的按二进制位从高到低分段；每段 4 格 Simpson，
//! 格点状态用 e^{A·TICK·2^k} 精确推进（和 advance 同一套缓存矩阵）。
//! 指数 2 组合进入时的投影（理想开关把电容强行并联 / 把电感强行串联）没有电阻可算，按储能突降记为「跳变损耗」。
//! 对账：Σ源 − Σ损耗 − 跳变损耗 − Δ储能 ≈ 0（EnergyReport::balance）。

use super::{from_ticks, FastMap, Sim};
use crate::circuit::Bits;
use crate::dmat::DMat;

#[derive(Clone, Debug)]
pub(super) struct ETerm {
    name: String,
    src: bool,
    a: usize,
    b: Option<usize>,
    w: f64,
    lin: bool,
}

pub(super) struct Energy {
    exprs: Vec<Vec<(usize, f64)>>,
    terms: Vec<ETerm>,
    /// (元件, 表达式, 系数, 会饱和的电感在 Circuit::sats 里的下标, 随电压变化的电容在 Circuit::nlcaps 里的下标)
    stored: Vec<(String, usize, f64, Option<usize>, Option<usize>)>,
    rows: FastMap<Bits, DMat>,
    acc: Vec<f64>,
    t0: f64,
    stored0: Vec<f64>,
    jump_loss: f64,
    jumps: u64,
    jump_list: Vec<(f64, f64, Bits)>,
    /// 上一子步终点（开关组合, 状态）：下一子步起点和它的储能差 = 子步之间的跳变
    last: Option<(Bits, Vec<f64>)>,
    gap: f64,
    gap_list: Vec<(f64, f64, Bits, Bits)>,
    /// 每个开关组合里子步内的对账残差（源 − 损耗 − Δ储能）和子步数
    per_mode: FastMap<Bits, (f64, u64)>,
    /// energy_start 时的 (stats.inductor_cuts, stats.inductor_cut_j)：结束时取差
    cut0: (u64, f64),
}

/// 能量对账结果（单位 J；除以 t1 − t0 得平均功率）
#[derive(Clone, Debug)]
pub struct EnergyReport {
    pub t0: f64,
    pub t1: f64,
    /// (元件, 是否为源, 能量)：源 = 送出的能量；其余 = 消耗（电阻 R·i²、开关 Ron·i²，Vf·i 单列为「名字:vf」）
    pub terms: Vec<(String, bool, f64)>,
    /// (储能元件, 起点, 终点)
    pub stored: Vec<(String, f64, f64)>,
    pub jump_loss: f64,
    pub jumps: u64,
    /// 跳变损耗最大的若干次：(时刻, 储能突降, 开关组合)
    pub jump_top: Vec<(f64, f64, String)>,
    /// 跳变损耗里「电感电流没有续流通路、被强制清零 / 改变」的部分：次数和丢弃的电感储能（已含在 jump_loss 里）
    pub inductor_cuts: u64,
    pub inductor_cut_loss: f64,
    /// Σ源 − Σ损耗 − 跳变损耗 − Δ储能（应 ≈ 0）
    pub balance: f64,
    /// 子步之间的储能跳变总和（含投影；排查用）和最大的几次 (时刻, 跳变, 前组合, 后组合)
    pub gap: f64,
    pub gap_top: Vec<(f64, f64, String, String)>,
    /// 子步内残差最大的开关组合 (组合, 残差, 子步数)
    pub mode_resid: Vec<(String, f64, u64)>,
}

impl EnergyReport {
    pub fn to_json(&self) -> String {
        let q = |s: &str| format!("\"{}\"", s.replace('"', "'"));
        let terms: Vec<String> = self.terms.iter()
            .map(|(n, s, e)| format!("{{\"name\":{},\"src\":{s},\"J\":{e:e}}}", q(n))).collect();
        let st: Vec<String> = self.stored.iter()
            .map(|(n, a, b)| format!("{{\"name\":{},\"J0\":{a:e},\"J1\":{b:e}}}", q(n))).collect();
        let jt: Vec<String> = self.jump_top.iter()
            .map(|(t, d, b)| format!("{{\"t\":{t:e},\"dE\":{d:e},\"bits\":{}}}", q(b))).collect();
        let gt: Vec<String> = self.gap_top.iter()
            .map(|(t, d, a, b)| format!("{{\"t\":{t:e},\"dE\":{d:e},\"from\":{},\"to\":{}}}", q(a), q(b))).collect();
        let mr: Vec<String> = self.mode_resid.iter()
            .map(|(b, r, n)| format!("{{\"bits\":{},\"resid\":{r:e},\"steps\":{n}}}", q(b))).collect();
        format!(
            "{{\"t0\":{:e},\"t1\":{:e},\"terms\":[{}],\"stored\":[{}],\"jump_loss\":{:e},\"jumps\":{},\"jump_top\":[{}],\"inductor_cuts\":{},\"inductor_cut_loss\":{:e},\"balance\":{:e},\"gap\":{:e},\"gap_top\":[{}],\"mode_resid\":[{}]}}",
            self.t0, self.t1, terms.join(","), st.join(","), self.jump_loss, self.jumps, jt.join(","),
            self.inductor_cuts, self.inductor_cut_loss, self.balance,
            self.gap, gt.join(","), mr.join(",")
        )
    }
}

impl<'c> Sim<'c> {
    /// 从当前时刻开始能量对账
    pub fn energy_start(&mut self) -> Result<(), String> {
        let c = self.c;
        if !c.lines.is_empty() {
            return Err(tr!("能量对账还不支持传输线", "the energy balance does not support transmission lines yet"));
        }
        let mut exprs: Vec<Vec<(usize, f64)>> = vec![];
        let pidx = |nm: &str| c.probe_index(nm).ok_or_else(|| tr!("能量对账：没有探针 {nm}", "energy balance: no probe {nm}"));
        // 节点电压探针按节点顺序排在最前：v(节点 k) = 探针 k − 1
        let vab = |a: usize, b: usize| {
            let mut e = vec![];
            if a > 0 {
                e.push((a - 1, 1.0));
            }
            if b > 0 {
                e.push((b - 1, -1.0));
            }
            e
        };
        let mut terms = vec![];
        let mut stored = vec![];
        for el in &c.elems {
            let ii = format!("i({})", el.name);
            match el.kind {
                'R' => {
                    exprs.push(vec![(pidx(&ii)?, 1.0)]);
                    terms.push(ETerm { name: el.name.clone(), src: false, a: exprs.len() - 1, b: None, w: el.v, lin: false });
                }
                'C' => {
                    exprs.push(vab(el.a, el.b));
                    stored.push((el.name.clone(), exprs.len() - 1, 0.5 * el.v, None, el.nl));
                }
                'L' => {
                    exprs.push(vec![(pidx(&ii)?, 1.0)]);
                    let sat = c.sats.iter().position(|s| s.name == el.name);
                    stored.push((el.name.clone(), exprs.len() - 1, 0.5 * el.v, sat, None));
                }
                'V' | 'E' | 'G' => {
                    exprs.push(vab(el.a, el.b));
                    exprs.push(vec![(pidx(&ii)?, 1.0)]);
                    let k = exprs.len();
                    // G 的电流从 a 经过它流向 b，送出的功率是负的
                    let w = if el.kind == 'G' { -1.0 } else { 1.0 };
                    terms.push(ETerm { name: el.name.clone(), src: true, a: k - 2, b: Some(k - 1), w, lin: false });
                }
                _ => {}
            }
        }
        for sw in &c.switches {
            exprs.push(vec![(pidx(&format!("i({})", sw.name))?, 1.0)]);
            let k = exprs.len() - 1;
            if sw.ron != 0.0 {
                terms.push(ETerm { name: sw.name.clone(), src: false, a: k, b: None, w: sw.ron, lin: false });
            }
            if sw.vf != 0.0 {
                terms.push(ETerm { name: format!("{}:vf", sw.name), src: false, a: k, b: None, w: sw.vf, lin: true });
            }
        }
        let nt = terms.len();
        self.energy = Some(Energy {
            exprs, terms, stored, rows: FastMap::default(), acc: vec![0.0; nt], t0: self.s.t, stored0: vec![],
            jump_loss: 0.0, jumps: 0, jump_list: vec![], last: None, gap: 0.0, gap_list: vec![],
            per_mode: FastMap::default(), cut0: (self.stats.inductor_cuts, self.stats.inductor_cut_j),
        });
        let x = self.s.x.clone();
        let s0 = self.stored_parts(self.s.bits, &x);
        self.energy.as_mut().unwrap().stored0 = s0;
        Ok(())
    }

    /// 结束能量对账，返回结果（没开过返回 None）
    pub fn energy_stop(&mut self) -> Option<EnergyReport> {
        self.energy.as_ref()?;
        let x = self.s.x.clone();
        let s1 = self.stored_parts(self.s.bits, &x);
        let e = self.energy.take().unwrap();
        let terms: Vec<(String, bool, f64)> = e.terms.iter().zip(&e.acc).map(|(t, &v)| (t.name.clone(), t.src, v)).collect();
        let src: f64 = terms.iter().filter(|t| t.1).map(|t| t.2).sum();
        let loss: f64 = terms.iter().filter(|t| !t.1).map(|t| t.2).sum();
        let d_st: f64 = s1.iter().sum::<f64>() - e.stored0.iter().sum::<f64>();
        let mut top = e.jump_list.clone();
        top.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
        top.truncate(20);
        Some(EnergyReport {
            t0: e.t0,
            t1: self.s.t,
            terms,
            stored: e.stored.iter().enumerate().map(|(i, st)| (st.0.clone(), e.stored0[i], s1[i])).collect(),
            jump_loss: e.jump_loss,
            jumps: e.jumps,
            jump_top: top.into_iter().map(|(t, d, b)| (t, d, self.c.describe_bits(b))).collect(),
            inductor_cuts: self.stats.inductor_cuts - e.cut0.0,
            inductor_cut_loss: self.stats.inductor_cut_j - e.cut0.1,
            balance: src - loss - e.jump_loss - d_st,
            gap: e.gap,
            gap_top: {
                let mut g = e.gap_list.clone();
                g.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
                g.truncate(20);
                g.into_iter().map(|(t, d, b0, b1)| (t, d, self.c.describe_bits(b0), self.c.describe_bits(b1))).collect()
            },
            mode_resid: {
                let mut m: Vec<(Bits, f64, u64)> = e.per_mode.iter().map(|(&b, &(r, n))| (b, r, n)).collect();
                m.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
                m.truncate(20);
                m.into_iter().map(|(b, r, n)| (self.c.describe_bits(b), r, n)).collect()
            },
        })
    }

    fn energy_rows(&mut self, bits: Bits) -> DMat {
        let _ = self.ensure(bits);
        let e = self.energy.as_ref().unwrap();
        if let Some(r) = e.rows.get(&bits) {
            return r.clone();
        }
        let p = &self.modes[&bits].sys.p;
        let mut m = DMat::zeros(e.exprs.len(), p.c);
        for (i, ex) in e.exprs.iter().enumerate() {
            for &(k, w) in ex {
                for j in 0..p.c {
                    m.add(i, j, w * p.at(k, j));
                }
            }
        }
        self.energy.as_mut().unwrap().rows.insert(bits, m.clone());
        m
    }

    fn stored_parts(&mut self, bits: Bits, x: &[f64]) -> Vec<f64> {
        let rows = self.energy_rows(bits);
        let y = rows.matvec(x);
        let c = self.c;
        self.energy.as_ref().unwrap().stored.iter().map(|&(_, k, cf, sat, nl)| match (sat, nl) {
            (Some(e), _) => c.sats[e].energy(x),
            (_, Some(j)) => c.nlcaps[j].w(y[k]),
            _ => cf * y[k] * y[k],
        }).collect()
    }

    fn energy_f(&self, rows: &DMat, x: &[f64]) -> Vec<f64> {
        let y = rows.matvec(x);
        self.energy.as_ref().unwrap().terms.iter()
            .map(|t| if t.lin { t.w * y[t.a] } else { t.w * y[t.a] * y[t.b.unwrap_or(t.a)] })
            .collect()
    }

    /// 一段 2^j 个刻度：j ≥ 3 用 8 格复化 Simpson（j = 2 用 4 格），否则逐刻度梯形。返回段末状态。
    /// 8 格：事件后 Ron·Coss 尖峰的 ½CV² 误差 ~1e-5（4 格时 1.5e-4，测试 ps_spike_energy）。
    fn energy_piece(&mut self, bits: Bits, j: usize, x: Vec<f64>, rows: &DMat, acc: &mut [f64]) -> Vec<f64> {
        let (q, m) = if j >= 3 { (j - 3, 8usize) } else if j == 2 { (0, 4) } else { (0, 1usize << j) };
        let h = from_ticks(1i64 << q);
        let mut fs = vec![self.energy_f(rows, &x)];
        let mut xc = x;
        for _ in 0..m {
            xc = self.pow_mat(bits, q).matvec(&xc);
            fs.push(self.energy_f(rows, &xc));
        }
        for (i, a) in acc.iter_mut().enumerate() {
            *a += if m >= 4 {
                h / 3.0 * (0..=m).map(|k| fs[k][i] * if k == 0 || k == m { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>()
            } else {
                h * (0..m).map(|k| 0.5 * (fs[k][i] + fs[k + 1][i])).sum::<f64>()
            };
        }
        xc
    }

    /// 已提交的子步：从 x0 在开关组合 bits 下走 n 个刻度
    pub(super) fn energy_step(&mut self, bits: Bits, x0: &[f64], n: i64) {
        if n <= 0 {
            return;
        }
        let rows = self.energy_rows(bits);
        let mut acc = vec![0.0; self.energy.as_ref().unwrap().terms.len()];
        let e_start: f64 = self.stored_parts(bits, x0).iter().sum();
        if let Some((b0, xl)) = self.energy.as_mut().unwrap().last.take() {
            let e_prev: f64 = self.stored_parts(b0, &xl).iter().sum();
            let t = self.s.t;
            let e = self.energy.as_mut().unwrap();
            e.gap += e_start - e_prev;
            e.gap_list.push((t, e_start - e_prev, b0, bits));
            if e.gap_list.len() > 4000 {
                e.gap_list.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
                e.gap_list.truncate(100);
            }
        }
        let mut x = x0.to_vec();
        // 倍增段：1, 1, 2, 4, …（段长 = 已走过的长度）
        let mut done: i64 = 0;
        let mut j = 0usize;
        while done + (1i64 << j) <= n {
            x = self.energy_piece(bits, j, x, &rows, &mut acc);
            done += 1i64 << j;
            if done > 1 {
                j += 1;
            }
        }
        // 余下按二进制位从高到低
        let r = n - done;
        for k in (0..63).rev() {
            if r >> k & 1 == 1 {
                x = self.energy_piece(bits, k, x, &rows, &mut acc);
            }
        }
        let e_end: f64 = self.stored_parts(bits, &x).iter().sum();
        let e = self.energy.as_mut().unwrap();
        let mut res = -(e_end - e_start);
        for ((a, v), t) in e.acc.iter_mut().zip(&acc).zip(&e.terms) {
            *a += v;
            res += if t.src { *v } else { -*v };
        }
        let pm = e.per_mode.entry(bits).or_insert((0.0, 0));
        pm.0 += res;
        pm.1 += 1;
        e.last = Some((bits, x));
    }

    /// 投影（强制换流）前后的储能差记为跳变损耗
    pub(super) fn energy_jump(&mut self, bits: Bits, xp: &[f64]) {
        let x = self.s.x.clone();
        let e0: f64 = self.stored_parts(bits, &x).iter().sum();
        let e1: f64 = self.stored_parts(bits, xp).iter().sum();
        let t = self.s.t;
        let e = self.energy.as_mut().unwrap();
        e.jump_loss += e0 - e1;
        e.jumps += 1;
        e.jump_list.push((t, e0 - e1, bits));
        if e.jump_list.len() > 4000 {
            e.jump_list.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
            e.jump_list.truncate(100);
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::circuit::Circuit;
    use crate::sim::Sim;

    fn term(r: &super::EnergyReport, n: &str) -> f64 {
        r.terms.iter().find(|t| t.0 == n).map(|t| t.2).unwrap()
    }

    /// RC 充电：电阻耗能 ½CV²(1 − e^{−2t/τ})，储能 ½CV²(1 − e^{−t/τ})²，源 = 两者之和
    #[test]
    fn rc_charge_energy_exact() {
        let c = Circuit::parse("V V1 a 0 10\nS S1 a b gate=G ron=1\nC C1 b 0 1u\nGATE G period=1 on=0 off=0.5\n").unwrap();
        let mut s = Sim::new(&c, 2e-7).unwrap();
        s.energy_start().unwrap();
        s.run_until(3e-6).unwrap();
        let r = s.energy_stop().unwrap();
        let (cv2, x) = (0.5 * 1e-6 * 100.0, (-3.0f64).exp());
        assert!((term(&r, "S1") / (cv2 * (1.0 - x * x)) - 1.0).abs() < 1e-6, "{r:?}");
        assert!((r.stored[0].2 / (cv2 * (1.0 - x).powi(2)) - 1.0).abs() < 1e-9, "{r:?}");
        assert!((term(&r, "V1") / (2.0 * cv2 * (1.0 - x)) - 1.0).abs() < 1e-6, "{r:?}");
        assert!(r.balance.abs() < 1e-8 * cv2, "{r:?}");
    }

    /// 事件后的 ps 级尖峰：Ron 10 mΩ × 100 pF = 1 ps，子步 1 µs 也要算对 ½CV²
    #[test]
    fn ps_spike_energy() {
        let c = Circuit::parse("V V1 a 0 400\nS S1 a b gate=G ron=10m\nC C1 b 0 100p\nR R1 b 0 1meg\nGATE G period=1 on=1u off=0.5\n").unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.energy_start().unwrap();
        s.run_until(3e-6).unwrap();
        let r = s.energy_stop().unwrap();
        let want = 0.5 * 100e-12 * 400.0 * 400.0;
        assert!((term(&r, "S1") / want - 1.0).abs() < 3e-5, "{r:?}");
        assert!(r.balance.abs() < 3e-5 * want, "{r:?}");
    }

    /// 理想开关把两颗电容并起来：电荷守恒投影，丢 ½·C1C2/(C1+C2)·ΔV²，记为跳变损耗
    #[test]
    fn ideal_switch_cap_jump() {
        let c = Circuit::parse("C C1 a 0 1u ic=10\nS S1 a b gate=G ron=0\nC C2 b 0 1u ic=0\nGATE G period=1 on=1u off=0.5\n").unwrap();
        let mut s = Sim::new(&c, 2e-7).unwrap();
        s.energy_start().unwrap();
        s.run_until(2e-6).unwrap();
        let r = s.energy_stop().unwrap();
        assert!((r.jump_loss / 25e-6 - 1.0).abs() < 1e-9, "{r:?}");
        assert_eq!(r.jumps, 1);
        assert!(r.balance.abs() < 1e-15, "{r:?}");
    }
}
