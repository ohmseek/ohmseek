// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 稀疏 LU：第一次按数值选主元定好消元次序，之后同一次序重算；主元变差了再重新选。
//! 存储用 n×n 稠密数组（功率管模型几十到几百个未知量），只碰结构上非零的位置。

#[derive(Default)]
pub struct Lu {
    n: usize,
    /// 第 k 步主元在 (pr[k], pc[k])
    pr: Vec<usize>,
    pc: Vec<usize>,
    /// 每步：要消的行（元素下标），主元行右边的元素下标，被更新元素的下标
    l: Vec<Vec<usize>>,
    u: Vec<Vec<usize>>,
    t: Vec<Vec<usize>>,
    w: Vec<f64>,
    y: Vec<f64>,
    ready: bool,
    nz: Vec<u32>,
    r: Vec<f64>,
    e: Vec<f64>,
}

impl Lu {
    /// `pat` 是结构非零（含本次数值为零的位置）
    fn order(&mut self, a: &[f64], pat: &[bool], n: usize) -> bool {
        let (mut w, mut p) = (a.to_vec(), pat.to_vec());
        let (mut rd, mut cd) = (vec![false; n], vec![false; n]);
        let scale: Vec<f64> = (0..n).map(|i| a[i * n..(i + 1) * n].iter().fold(0.0, |m: f64, x| m.max(x.abs()))).collect();
        if scale.iter().any(|&s| s == 0.0 || !s.is_finite()) {
            return false;
        }
        (self.pr, self.pc, self.l, self.u, self.t) = (vec![], vec![], vec![], vec![], vec![]);
        for _ in 0..n {
            let rc: Vec<usize> = (0..n).map(|i| if rd[i] { 0 } else { (0..n).filter(|&j| !cd[j] && p[i * n + j]).count() }).collect();
            let mut best: Option<(usize, f64, usize, usize)> = None;
            for j in (0..n).filter(|&j| !cd[j]) {
                let mut mx = 0.0f64;
                let mut cc = 0;
                for i in (0..n).filter(|&i| !rd[i]) {
                    if p[i * n + j] {
                        cc += 1;
                        mx = mx.max(w[i * n + j].abs() / scale[i]);
                    }
                }
                if mx < 1e-250 {
                    continue;
                }
                for i in (0..n).filter(|&i| !rd[i]) {
                    let v = w[i * n + j].abs() / scale[i];
                    if v >= 0.05 * mx && v > 0.0 {
                        let cost = (rc[i] - 1) * (cc - 1);
                        if best.is_none_or(|(c, b, _, _)| cost < c || (cost == c && v > b)) {
                            best = Some((cost, v, i, j));
                        }
                    }
                }
            }
            let Some((_, _, r, c)) = best else { return false };
            (rd[r], cd[c]) = (true, true);
            let us: Vec<usize> = (0..n).filter(|&j| !cd[j] && p[r * n + j]).collect();
            let ls: Vec<usize> = (0..n).filter(|&i| !rd[i] && p[i * n + c]).collect();
            let mut t = Vec::with_capacity(us.len() * ls.len());
            for &i in &ls {
                let f = w[i * n + c] / w[r * n + c];
                w[i * n + c] = f;
                for &j in &us {
                    w[i * n + j] -= f * w[r * n + j];
                    p[i * n + j] = true;
                    t.push(i * n + j);
                }
            }
            self.pr.push(r);
            self.pc.push(c);
            self.l.push(ls.iter().map(|i| i * n + c).collect());
            self.u.push(us.iter().map(|j| r * n + j).collect());
            self.t.push(t);
        }
        self.n = n;
        true
    }

    /// 分解；奇异返回 false
    pub fn factor(&mut self, a: &[f64], pat: &[bool], n: usize) -> bool {
        if self.ready && self.n == n && self.refactor(a) {
            return true;
        }
        self.ready = self.order(a, pat, n) && self.refactor(a);
        self.nz = (0..n * n).filter(|&k| pat[k]).map(|k| k as u32).collect();
        self.ready
    }

    fn refactor(&mut self, a: &[f64]) -> bool {
        self.w.clear();
        self.w.extend_from_slice(a);
        let w = &mut self.w;
        let n = self.n;
        self.y.clear();
        self.y.extend((0..n).map(|i| a[i * n..(i + 1) * n].iter().fold(0.0, |m: f64, x| m.max(x.abs()))));
        for k in 0..self.n {
            let sr = self.y[self.pr[k]];
            let d = w[self.pr[k] * self.n + self.pc[k]];
            if d == 0.0 || !d.is_finite() {
                return false;
            }
            let (u, t) = (&self.u[k], &self.t[k]);
            for (m, &li) in self.l[k].iter().enumerate() {
                let f = w[li] / d;
                if f.abs() * sr > 1e3 * self.y[li / n] {
                    return false; // 主元太小，重新选
                }
                w[li] = f;
                if f != 0.0 {
                    for (q, &ui) in u.iter().enumerate() {
                        w[t[m * u.len() + q]] -= f * w[ui];
                    }
                }
            }
        }
        true
    }

    /// 解完用原矩阵算一遍残差再补一次。功率电路里同一行会同时有 1e10（小步长下的电容）和 1（跨导），
    /// 不补的话受控源节点会留下 1e-4 V 量级的误差，牛顿迭代怎么走都降不下去
    pub fn solve_refined(&mut self, a: &[f64], b: &[f64], x: &mut [f64]) {
        self.solve(b, x);
        let n = self.n;
        let (mut r, mut e) = (std::mem::take(&mut self.r), std::mem::take(&mut self.e));
        r.clear();
        r.extend_from_slice(b);
        e.resize(n, 0.0);
        for &k in &self.nz {
            let k = k as usize;
            r[k / n] -= a[k] * x[k % n];
        }
        self.solve(&r, &mut e);
        x.iter_mut().zip(&e).for_each(|(x, e)| *x += e);
        (self.r, self.e) = (r, e);
    }

    pub fn solve(&mut self, b: &[f64], x: &mut [f64]) {
        let n = self.n;
        self.y.clear();
        self.y.extend_from_slice(b);
        for k in 0..n {
            let v = self.y[self.pr[k]];
            if v != 0.0 {
                for &li in &self.l[k] {
                    self.y[li / n] -= self.w[li] * v;
                }
            }
        }
        for k in (0..n).rev() {
            let r = self.pr[k];
            let mut v = self.y[r];
            for &ui in &self.u[k] {
                v -= self.w[ui] * x[ui % n];
            }
            x[self.pc[k]] = v / self.w[r * n + self.pc[k]];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn solves_and_reuses_order() {
        let n = 30;
        let mut s = 1u64;
        let mut r = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (s >> 33) as f64 / (1u64 << 31) as f64
        };
        let pat: Vec<bool> = (0..n * n).map(|k| k / n == k % n || r() < 0.12).collect();
        let mut lu = Lu::default();
        for _ in 0..5 {
            let a: Vec<f64> = pat.iter().map(|&p| if p { (r() - 0.5) * 10f64.powf(r() * 6.0) } else { 0.0 }).collect();
            let x0: Vec<f64> = (0..n).map(|_| r()).collect();
            let b: Vec<f64> = (0..n).map(|i| (0..n).map(|j| a[i * n + j] * x0[j]).sum()).collect();
            let mut x = vec![0.0; n];
            assert!(lu.factor(&a, &pat, n));
            lu.solve(&b, &mut x);
            // 矩阵可能病态，看残差不看解
            for i in 0..n {
                let (mut e, mut m) = (-b[i], b[i].abs());
                for j in 0..n {
                    e += a[i * n + j] * x[j];
                    m += (a[i * n + j] * x[j]).abs();
                }
                assert!(e.abs() < 1e-9 * m, "{e} {m}");
            }
        }
    }
}
