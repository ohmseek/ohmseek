// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 第 3 层：补偿器设计（docs/ac.md §3）——PI / Type II / Type III / PR，穿越频率与裕度，Tustin / ZOH 离散化。

use super::cx::{polyval, Cx, J};
use crate::dmat::{expm, DMat};
use std::f64::consts::PI;

/// 连续传函，系数 s 升幂
#[derive(Clone, Debug, PartialEq)]
pub struct Tf {
    pub num: Vec<f64>,
    pub den: Vec<f64>,
}

impl Tf {
    pub fn eval(&self, s: Cx) -> Cx {
        polyval(&self.num, s) / polyval(&self.den, s)
    }
    pub fn at_f(&self, f: f64) -> Cx {
        self.eval(J * (2.0 * PI * f))
    }
}

/// 离散传函，系数 z⁻¹ 升幂，a[0] = 1：C(z) = Σ b_i z^{−i} / Σ a_i z^{−i}
#[derive(Clone, Debug, PartialEq)]
pub struct DTf {
    pub b: Vec<f64>,
    pub a: Vec<f64>,
}

impl DTf {
    pub fn eval(&self, z: Cx) -> Cx {
        let zi = z.inv();
        polyval(&self.b, zi) / polyval(&self.a, zi)
    }
    pub fn at_f(&self, f: f64, fs: f64) -> Cx {
        self.eval(Cx::cis(2.0 * PI * f / fs))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Pi,
    Type2,
    Type3,
    /// 比例谐振：谐振频率 f0、带宽 fb（Hz）、k_r = K_r/K_p
    Pr { f0: f64, fb: f64, kr: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Disc {
    Tustin,
    /// Tustin + 在 f_c（PR 在 f0）预畸变
    Prewarp,
    Zoh,
}

#[derive(Clone, Debug)]
pub struct Spec {
    pub kind: Kind,
    pub fc: f64,
    pub pm: f64,
    /// 采样频率（数字控制）；None = 只做连续设计
    pub fs: Option<f64>,
    /// 计算延迟（周期数）
    pub delay: usize,
    pub disc: Disc,
}

#[derive(Clone, Debug, Default)]
pub struct Margins {
    /// 穿越频率：|L| 最后一次从 ≥ 1 降到 < 1 处（带宽）
    pub fc: Option<f64>,
    /// 相位裕度：f_c 处
    pub pm: Option<f64>,
    /// 全部 0 dB 穿越 (频率, 该处相位裕度)
    pub crossings: Vec<(f64, f64)>,
    pub f180: Option<f64>,
    pub gm_db: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct Design {
    pub cs: Tf,
    pub params: Vec<(String, f64)>,
    pub cd: Option<DTf>,
    /// 连续设计环路 C(s)·G·z^{−delay}
    pub cont: Margins,
    /// 数字环路 C_d·G·z^{−delay}
    pub disc: Option<Margins>,
}

/// 角度归到 (−180, 180]
pub fn wrap180(d: f64) -> f64 {
    let x = (d + 180.0).rem_euclid(360.0) - 180.0;
    if x <= -180.0 { x + 360.0 } else { x }
}

fn poly_mul(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut r = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            r[i + j] += x * y;
        }
    }
    r
}

fn trim(p: &[f64]) -> Vec<f64> {
    let n = p.iter().rposition(|v| *v != 0.0).map_or(1, |i| i + 1);
    p[..n].to_vec()
}

/// 被控对象频响数据：ln f 上对 ln|G| 和展开的相位线性插值
#[derive(Clone, Debug)]
pub struct Plant {
    f: Vec<f64>,
    lnm: Vec<f64>,
    ph: Vec<f64>,
}

impl Plant {
    pub fn new(mut pts: Vec<(f64, Cx)>) -> Result<Self, String> {
        pts.retain(|p| p.0 > 0.0 && p.1.abs() > 0.0 && p.1.abs().is_finite());
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        pts.dedup_by(|a, b| a.0 == b.0);
        if pts.len() < 2 {
            return Err(tr!("被控对象数据少于 2 个有效频点", "plant data has fewer than 2 valid frequency points"));
        }
        let mut ph = vec![pts[0].1.arg()];
        for i in 1..pts.len() {
            let d = (pts[i].1.arg() - pts[i - 1].1.arg() + PI).rem_euclid(2.0 * PI) - PI;
            ph.push(ph[i - 1] + d);
        }
        Ok(Plant { f: pts.iter().map(|p| p.0).collect(), lnm: pts.iter().map(|p| p.1.abs().ln()).collect(), ph })
    }

    pub fn range(&self) -> (f64, f64) {
        (self.f[0], *self.f.last().unwrap())
    }

    pub fn at(&self, f: f64) -> Option<Cx> {
        let (a, b) = self.range();
        if !(f >= a * (1.0 - 1e-12) && f <= b * (1.0 + 1e-12)) {
            return None;
        }
        let i = self.f.partition_point(|&x| x <= f).clamp(1, self.f.len() - 1) - 1;
        let t = ((f / self.f[i]).ln() / (self.f[i + 1] / self.f[i]).ln()).clamp(0.0, 1.0);
        let lm = self.lnm[i] + t * (self.lnm[i + 1] - self.lnm[i]);
        let ph = self.ph[i] + t * (self.ph[i + 1] - self.ph[i]);
        Some(Cx::cis(ph) * lm.exp())
    }
}

/// 读第 1 / 2 层 CSV 的一列（f、名.re、名.im）
pub fn read_plant_csv(path: &str, col: &str) -> Result<Plant, String> {
    let text = std::fs::read_to_string(path).map_err(|e| tr!("读 {path}：{e}", "cannot read {path}: {e}"))?;
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().ok_or_else(|| tr!("空 CSV", "empty CSV"))?.split(',').map(|s| s.trim()).collect();
    let idx = |n: &str| head.iter().position(|h| *h == n).ok_or_else(|| tr!("CSV 里没有列 {n}（有：{}）", "no column {n} in the CSV (available: {})", head.join(" ")));
    let (jf, jr, ji) = (idx("f")?, idx(&format!("{col}.re"))?, idx(&format!("{col}.im"))?);
    let mut pts = vec![];
    for l in lines.filter(|l| !l.trim().is_empty()) {
        let v: Vec<&str> = l.split(',').collect();
        let num = |j: usize| v.get(j).and_then(|s| s.trim().parse::<f64>().ok()).ok_or_else(|| tr!("CSV 数值看不懂：{l}", "cannot parse CSV number: {l}"));
        pts.push((num(jf)?, Cx::new(num(jr)?, num(ji)?)));
    }
    Plant::new(pts)
}

fn bisect(mut a: f64, mut b: f64, g: impl Fn(f64) -> f64) -> f64 {
    let ga = g(a);
    for _ in 0..80 {
        let m = (a * b).sqrt();
        if m <= a || m >= b {
            break;
        }
        if (g(m) > 0.0) == (ga > 0.0) { a = m } else { b = m }
    }
    (a * b).sqrt()
}

/// 环路 L 在 [f1, f2] 上的穿越频率、相位裕度、增益裕度
pub fn margins(f1: f64, f2: f64, l: &dyn Fn(f64) -> Cx) -> Margins {
    let n = 4000;
    let fg: Vec<f64> = (0..=n).map(|i| f1 * (f2 / f1).powf(i as f64 / n as f64)).collect();
    let lv: Vec<Cx> = fg.iter().map(|&f| l(f)).collect();
    let mut m = Margins::default();
    for i in 0..n {
        let (a, b) = (lv[i].abs() >= 1.0, lv[i + 1].abs() >= 1.0);
        if a != b {
            let f = bisect(fg[i], fg[i + 1], |f| l(f).abs().ln());
            let pm = wrap180(l(f).deg() + 180.0);
            m.crossings.push((f, pm));
            if a && !b {
                m.fc = Some(f);
                m.pm = Some(pm);
            }
        }
    }
    let mut best: Option<(f64, f64)> = None;
    for i in 0..n {
        let (a, b) = (lv[i], lv[i + 1]);
        if (a.im > 0.0) != (b.im > 0.0) && a.re < 0.0 && b.re < 0.0 {
            let f = bisect(fg[i], fg[i + 1], |f| l(f).im);
            let gm = -l(f).db();
            if best.map_or(true, |(_, g)| gm < g) {
                best = Some((f, gm));
            }
        }
    }
    if let Some((f, g)) = best {
        m.f180 = Some(f);
        m.gm_db = Some(g);
    }
    m
}

/// Tustin：s = K(1 − z⁻¹)/(1 + z⁻¹)，K = 2fs 或在 prewarp 频率处预畸变
pub fn tustin(c: &Tf, fs: f64, prewarp: Option<f64>) -> DTf {
    let (num, den) = (trim(&c.num), trim(&c.den));
    let n = num.len().max(den.len()) - 1;
    let k = match prewarp {
        Some(f) => {
            let w = 2.0 * PI * f;
            w / (w / (2.0 * fs)).tan()
        }
        None => 2.0 * fs,
    };
    let conv = |p: &[f64]| {
        let mut out = vec![0.0; n + 1];
        for (i, &ci) in p.iter().enumerate() {
            if ci == 0.0 {
                continue;
            }
            let mut t = vec![ci * k.powi(i as i32)];
            for _ in 0..i {
                t = poly_mul(&t, &[1.0, -1.0]);
            }
            for _ in 0..n - i {
                t = poly_mul(&t, &[1.0, 1.0]);
            }
            for (o, v) in out.iter_mut().zip(t) {
                *o += v;
            }
        }
        out
    };
    let (b, a) = (conv(&num), conv(&den));
    let a0 = a[0];
    DTf { b: b.iter().map(|v| v / a0).collect(), a: a.iter().map(|v| v / a0).collect() }
}

/// 零阶保持：C_d(z) = (1 − z⁻¹)·Z{C(s)/s}（可控标准型 + 增广矩阵指数 + Faddeev–LeVerrier）
pub fn zoh(c: &Tf, fs: f64) -> Result<DTf, String> {
    let (num, den) = (trim(&c.num), trim(&c.den));
    let n = den.len() - 1;
    if num.len() - 1 > n {
        return Err(tr!("ZOH 离散化要真分式（分子次数 ≤ 分母）", "ZOH discretization needs a proper transfer function (numerator degree <= denominator degree)"));
    }
    let lead = den[n];
    let a: Vec<f64> = den.iter().map(|v| v / lead).collect();
    let mut nm: Vec<f64> = num.iter().map(|v| v / lead).collect();
    nm.resize(n + 1, 0.0);
    let d = nm[n];
    if n == 0 {
        return Ok(DTf { b: vec![d], a: vec![1.0] });
    }
    let r: Vec<f64> = (0..n).map(|i| nm[i] - d * a[i]).collect();
    let mut m = DMat::zeros(n + 1, n + 1);
    for i in 0..n - 1 {
        m.set(i, i + 1, 1.0);
    }
    for j in 0..n {
        m.set(n - 1, j, -a[j]);
    }
    m.set(n - 1, n, 1.0);
    let e = expm(&m, 1.0 / fs);
    let idx: Vec<usize> = (0..n).collect();
    let ad = e.sub(&idx, &idx);
    let bd: Vec<f64> = (0..n).map(|i| e.at(i, n)).collect();
    // Faddeev–LeVerrier：det(zI − A_d) = zⁿ + c_{n−1} z^{n−1} + … + c₀，adj(zI − A_d) = Σ M_k z^{n−1−k}
    let mut cs = vec![0.0; n + 1];
    cs[n] = 1.0;
    let mut mk = DMat::eye(n);
    let mut mats = vec![mk.clone()];
    for k in 1..=n {
        let am = ad.matmul(&mk);
        let ck = -(0..n).map(|i| am.at(i, i)).sum::<f64>() / k as f64;
        cs[n - k] = ck;
        mk = am;
        for i in 0..n {
            mk.add(i, i, ck);
        }
        if k < n {
            mats.push(mk.clone());
        }
    }
    let aden: Vec<f64> = (0..=n).map(|i| cs[n - i]).collect();
    let mut b = vec![0.0; n + 1];
    for k in 0..n {
        let v = mats[k].matvec(&bd);
        b[k + 1] = (0..n).map(|i| r[i] * v[i]).sum();
    }
    for i in 0..=n {
        b[i] += d * aden[i];
    }
    Ok(DTf { b, a: aden })
}

/// 按规格设计。g：被控对象频响（范围外返回 None），frange：算裕度的频率范围
pub fn design(g: &dyn Fn(f64) -> Option<Cx>, frange: (f64, f64), sp: &Spec) -> Result<Design, String> {
    let wc = 2.0 * PI * sp.fc;
    let dl = |f: f64| match sp.fs {
        Some(fs) => Cx::cis(-2.0 * PI * f * sp.delay as f64 / fs),
        None => Cx::real(1.0),
    };
    if let Some(fs) = sp.fs {
        if sp.fc >= fs / 2.0 {
            return Err(tr!("f_c 要低于 fs/2", "f_c must be below fs/2"));
        }
    }
    let gc = g(sp.fc).ok_or_else(|| tr!("f_c 不在被控对象数据范围内", "f_c is outside the plant data range"))? * dl(sp.fc);
    let theta = wrap180(-180.0 + sp.pm - gc.deg());
    let s = J * wc;
    let scale = |c: Tf| {
        let k = 1.0 / (c.eval(s) * gc).abs();
        (Tf { num: c.num.iter().map(|v| v * k).collect(), den: c.den }, k)
    };
    let (cs, params) = match &sp.kind {
        Kind::Pi => {
            if !(theta > -90.0 && theta < 0.0) {
                return Err(tr!("PI 在 f_c 只能给 (−90°, 0) 的相位，这里需要 {theta:.2}°", "a PI can only provide phase in (-90 deg, 0) at f_c, but {theta:.2} deg is needed"));
            }
            let wi = wc * (-theta).to_radians().tan();
            let (c, k) = scale(Tf { num: vec![wi, 1.0], den: vec![0.0, 1.0] });
            (c, vec![("kp".into(), k), ("ki".into(), k * wi), ("fi_hz".into(), wi / (2.0 * PI))])
        }
        Kind::Type2 => {
            let b = theta + 90.0;
            if !(b > 0.0 && b < 90.0) {
                return Err(tr!("Type II 相位提升要在 (0, 90°)，这里需要 {b:.2}°", "Type II phase boost must be in (0, 90 deg), but {b:.2} deg is needed"));
            }
            let k = (PI / 4.0 + b.to_radians() / 2.0).tan();
            let (wz, wp) = (wc / k, wc * k);
            let (c, kk) = scale(Tf { num: vec![1.0, 1.0 / wz], den: vec![0.0, 1.0, 1.0 / wp] });
            (c, vec![("k".into(), kk), ("fz_hz".into(), wz / (2.0 * PI)), ("fp_hz".into(), wp / (2.0 * PI)), ("kfactor".into(), k)])
        }
        Kind::Type3 => {
            let b = theta + 90.0;
            if !(b > 0.0 && b < 180.0) {
                return Err(tr!("Type III 相位提升要在 (0, 180°)，这里需要 {b:.2}°", "Type III phase boost must be in (0, 180 deg), but {b:.2} deg is needed"));
            }
            let k = (PI / 4.0 + b.to_radians() / 4.0).tan().powi(2);
            let (wz, wp) = (wc / k.sqrt(), wc * k.sqrt());
            let zz = poly_mul(&[1.0, 1.0 / wz], &[1.0, 1.0 / wz]);
            let pp = poly_mul(&[0.0, 1.0], &poly_mul(&[1.0, 1.0 / wp], &[1.0, 1.0 / wp]));
            let (c, kk) = scale(Tf { num: zz, den: pp });
            (c, vec![("k".into(), kk), ("fz_hz".into(), wz / (2.0 * PI)), ("fp_hz".into(), wp / (2.0 * PI)), ("kfactor".into(), k)])
        }
        Kind::Pr { f0, fb, kr } => {
            let (w0, wb) = (2.0 * PI * f0, 2.0 * PI * fb);
            let (c, kp) = scale(Tf { num: vec![w0 * w0, 2.0 * wb * (1.0 + kr), 1.0], den: vec![w0 * w0, 2.0 * wb, 1.0] });
            (c, vec![("kp".into(), kp), ("kr".into(), kp * kr), ("f0_hz".into(), *f0), ("fb_hz".into(), *fb)])
        }
    };
    let nan = Cx::new(f64::NAN, f64::NAN);
    let cont = margins(frange.0, frange.1, &|f| cs.at_f(f) * g(f).unwrap_or(nan) * dl(f));
    let (cd, disc) = match sp.fs {
        None => (None, None),
        Some(fs) => {
            let fw = match &sp.kind {
                Kind::Pr { f0, .. } => *f0,
                _ => sp.fc,
            };
            let cd = match sp.disc {
                Disc::Tustin => tustin(&cs, fs, None),
                Disc::Prewarp => tustin(&cs, fs, Some(fw)),
                Disc::Zoh => zoh(&cs, fs)?,
            };
            let f2 = frange.1.min(fs / 2.0 * (1.0 - 1e-9));
            let m = margins(frange.0, f2, &|f| cd.at_f(f, fs) * g(f).unwrap_or(nan) * dl(f));
            (Some(cd), Some(m))
        }
    };
    Ok(Design { cs, params, cd, cont, disc })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ac::lin::LinModel;
    use crate::ac::sweep::tests::buck_cfg;
    use crate::ac::sweep::{self, make_ctl, CtlCfg, Inject};
    use crate::ac::sys::Sys;
    use crate::circuit::Circuit;
    use crate::sim::to_ticks;

    fn close(a: &[f64], b: &[f64], tol: f64) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol * y.abs().max(1.0))
    }

    /// 已知结果：积分器、一阶低通的 Tustin / ZOH
    #[test]
    fn discretize_known() {
        let fs = 1e5;
        let t = 1.0 / fs;
        let integ = Tf { num: vec![1.0], den: vec![0.0, 1.0] };
        let d = tustin(&integ, fs, None);
        assert!(close(&d.b, &[t / 2.0, t / 2.0], 1e-12) && close(&d.a, &[1.0, -1.0], 1e-12), "{d:?}");
        let d = zoh(&integ, fs).unwrap();
        assert!(close(&d.b, &[0.0, t], 1e-12) && close(&d.a, &[1.0, -1.0], 1e-12), "{d:?}");
        // a/(s + a)：ZOH = (1 − e^{−aT}) z⁻¹ / (1 − e^{−aT} z⁻¹)
        let a = 2.0 * PI * 3e3;
        let lp = Tf { num: vec![a], den: vec![a, 1.0] };
        let e = (-a * t).exp();
        let d = zoh(&lp, fs).unwrap();
        assert!(close(&d.b, &[0.0, 1.0 - e], 1e-12) && close(&d.a, &[1.0, -e], 1e-12), "{d:?}");
        // 二阶带零点：ZOH 后阶跃响应在采样点和连续阶跃响应一致（直流增益、前几个采样）
        let c = Tf { num: vec![4e8, 3e4], den: vec![4e8, 2e4, 1.0] };
        let d = zoh(&c, fs).unwrap();
        assert!((d.eval(Cx::real(1.0)) - Cx::real(1.0)).abs() < 1e-10);
        // 预畸变 Tustin：在预畸变频率处 C_d = C
        let d = tustin(&c, fs, Some(7e3));
        assert!((d.at_f(7e3, fs) - c.at_f(7e3)).abs() < 1e-12 * c.at_f(7e3).abs());
    }

    /// 解析被控对象上设计：连续环路的穿越频率、相位裕度和规格一致
    #[test]
    fn design_hits_spec() {
        let g = |f: f64| {
            let s = J * (2.0 * PI * f);
            Some(Cx::real(10.0) / ((Cx::real(1.0) + s / (2.0 * PI * 100.0)) * (Cx::real(1.0) + s / (2.0 * PI * 5e3))))
        };
        for kind in [Kind::Pi, Kind::Type2, Kind::Type3] {
            let sp = Spec { kind: kind.clone(), fc: 2e3, pm: 60.0, fs: None, delay: 0, disc: Disc::Prewarp };
            let d = design(&g, (1.0, 1e6), &sp).unwrap();
            let (fc, pm) = (d.cont.fc.unwrap(), d.cont.pm.unwrap());
            assert!((fc / 2e3 - 1.0).abs() < 1e-9 && (pm - 60.0).abs() < 1e-6, "{kind:?} fc={fc} pm={pm}");
        }
        // 数字：预畸变 Tustin 在 f_c 处和连续一致，数字环路穿越 / 裕度也命中
        let sp = Spec { kind: Kind::Type2, fc: 2e3, pm: 50.0, fs: Some(1e5), delay: 1, disc: Disc::Prewarp };
        let d = design(&g, (1.0, 4.9e4), &sp).unwrap();
        let m = d.disc.unwrap();
        assert!((m.fc.unwrap() / 2e3 - 1.0).abs() < 1e-9 && (m.pm.unwrap() - 50.0).abs() < 1e-6, "{m:?}");
        // PI 给不了正相位
        assert!(design(&g, (1.0, 1e6), &Spec { kind: Kind::Pi, fc: 2e4, pm: 60.0, fs: None, delay: 0, disc: Disc::Tustin }).is_err());
        // PR：f_c 处环路模为 1，f0 处增益 ≈ K_p(1 + k_r)
        let sp = Spec { kind: Kind::Pr { f0: 50.0, fb: 1.0, kr: 20.0 }, fc: 2e3, pm: 0.0, fs: Some(1e5), delay: 0, disc: Disc::Prewarp };
        let d = design(&g, (1.0, 4.9e4), &sp).unwrap();
        assert!(((d.cs.at_f(2e3) * g(2e3).unwrap()).abs() - 1.0).abs() < 1e-12);
        let kp = d.params[0].1;
        assert!((d.cs.at_f(50.0).abs() / (kp * 21.0) - 1.0).abs() < 1e-9);
        assert!((d.cd.unwrap().at_f(50.0, 1e5).abs() / (kp * 21.0) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn plant_interp() {
        let g = |f: f64| Cx::real(3.0) / (Cx::real(1.0) + J * (f / 1e3));
        let pts: Vec<(f64, Cx)> = (0..=60).map(|i| 10f64.powf(1.0 + i as f64 * 0.05)).map(|f| (f, g(f))).collect();
        let p = Plant::new(pts).unwrap();
        for f in [15.0, 333.0, 1e3, 2.7e3, 9e3] {
            assert!((p.at(f).unwrap() / g(f) - Cx::real(1.0)).abs() < 2e-3, "f={f}");
        }
        assert!(p.at(5.0).is_none());
    }

    /// 闭环验证：规则采样同步 buck，第 2 层被控对象上设计 Type III（数字、delay = 1），
    /// 接回第 1 层闭环实测环路增益，和 C_d·z⁻¹·G_s 逐点比（门限 1e-4，docs/ac.md §3.5）
    #[test]
    fn closed_loop_matches_design() {
        let mut cfg = buck_cfg(Inject::Duty, 1e-3, &[]);
        cfg.pwm.as_mut().unwrap().natural = false;
        cfg.outs = vec!["v(vo)".into()];
        let lm = LinModel::build(&cfg).unwrap();
        let fs = 1.0 / lm.period;
        let g = |f: f64| Some(lm.eval(f).1[0]);
        let sp = Spec { kind: Kind::Type3, fc: 5e3, pm: 50.0, fs: Some(fs), delay: 1, disc: Disc::Prewarp };
        let d = design(&g, (50.0, 0.49 * fs), &sp).unwrap();
        let (cd, m) = (d.cd.clone().unwrap(), d.disc.clone().unwrap());
        eprintln!("Type III：{:?}\n  b={:?} a={:?}\n  数字环路 {m:?}", d.params, cd.b, cd.a);
        // 预畸变在 f_c：数字环路在 f_c 的模和相位与设计一致
        assert!((m.fc.unwrap() / 5e3 - 1.0).abs() < 1e-9 && (m.pm.unwrap() - 50.0).abs() < 1e-6);
        // 参考值：开环 D = 0.4 稳态下 t_k 时刻的 v(vo)，让闭环工作点和第 2 层线性化点一致
        let c = Circuit::parse(&cfg.netlist).unwrap();
        let pt = to_ticks(10e-6);
        let mut s = Sys::new(&c, pt, cfg.samples, make_ctl(&c, &cfg, pt).unwrap()).unwrap();
        s.pss(cfg.warm, cfg.tol).unwrap();
        let vref = s.sim.probe_val(c.probe_index("v(vo)").unwrap());
        let mut cl = cfg.clone();
        cl.ctl = Some(CtlCfg { probe: "v(vo)".into(), reference: vref, b: cd.b.clone(), a: cd.a.clone(), delay: 1 });
        cl.inject = Inject::Loop;
        cl.freqs = vec![300.0, 2e3, 5e3, 1.2e4, 3e4];
        let pts = sweep::run(&cl, |_| {}).unwrap();
        eprintln!("闭环单周期雅可比谱半径 ρ = {:.6}", pts[0].rho);
        assert!(pts[0].rho < 1.0, "闭环不稳定");
        for p in &pts {
            let pred = cd.at_f(p.f, fs) * Cx::cis(-2.0 * PI * p.f / fs) * lm.eval(p.f).1[0];
            let t = p.t.unwrap();
            let e = (t - pred).abs() / pred.abs();
            eprintln!("闭环 f={:.1}：实测 T {:.4} dB {:.3}°，预测 {:.4} dB {:.3}°，差 {e:.2e}", p.f, t.db(), t.deg(), pred.db(), pred.deg());
            assert!(e < 1e-4 && p.clipped == 0, "f={}", p.f);
        }
    }
}
