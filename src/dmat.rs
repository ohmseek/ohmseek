// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 动态尺寸稠密矩阵（网表电路用，维数运行时才知道）。行主序，无依赖。
//!
//! 只放仿真器要的几样：乘法、LU 求解、对称矩阵 Jacobi 特征分解、矩阵指数（缩放平方 + Taylor）。

/// 点积：4 路独立累加（顺序累加每步都等上一步的加法延迟；PFC+LLC 级联 0.4 s 实测整体快约 10 %，
/// 求和顺序变了，结果差在舍入级）
#[inline(always)]
pub fn dot(a: &[f64], x: &[f64]) -> f64 {
    let n = a.len().min(x.len());
    let (a, x) = (&a[..n], &x[..n]);
    let mut s = [0.0f64; 4];
    let ca = a.chunks_exact(4);
    let cx = x.chunks_exact(4);
    let (ra, rx) = (ca.remainder(), cx.remainder());
    for (p, q) in ca.zip(cx) {
        s[0] += p[0] * q[0];
        s[1] += p[1] * q[1];
        s[2] += p[2] * q[2];
        s[3] += p[3] * q[3];
    }
    let mut r = 0.0;
    for (p, q) in ra.iter().zip(rx) {
        r += p * q;
    }
    (s[0] + s[1]) + (s[2] + s[3]) + r
}

#[derive(Clone, Debug, PartialEq)]
pub struct DMat {
    pub r: usize,
    pub c: usize,
    pub a: Vec<f64>,
}

impl DMat {
    pub fn zeros(r: usize, c: usize) -> Self {
        DMat { r, c, a: vec![0.0; r * c] }
    }
    pub fn eye(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m.a[i * n + i] = 1.0;
        }
        m
    }
    #[inline]
    pub fn at(&self, i: usize, j: usize) -> f64 {
        self.a[i * self.c + j]
    }
    #[inline]
    pub fn set(&mut self, i: usize, j: usize, v: f64) {
        self.a[i * self.c + j] = v;
    }
    #[inline]
    pub fn add(&mut self, i: usize, j: usize, v: f64) {
        self.a[i * self.c + j] += v;
    }
    /// 有 AVX2 就用（只是一次算 4 个，乘加顺序不变、不用 FMA，结果逐位相同）
    pub fn matmul(&self, o: &DMat) -> DMat {
        #[cfg(target_arch = "x86_64")]
        if self.r > 4 && std::is_x86_feature_detected!("avx2") {
            return unsafe { self.matmul_avx2(o) };
        }
        self.matmul_body(o)
    }
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    unsafe fn matmul_avx2(&self, o: &DMat) -> DMat {
        self.matmul_body(o)
    }
    #[inline(always)]
    fn matmul_body(&self, o: &DMat) -> DMat {
        assert_eq!(self.c, o.r);
        let (nk, nj) = (self.c, o.c);
        let mut m = DMat::zeros(self.r, nj);
        if nj == 0 {
            return m;
        }
        for (i, mrow) in m.a.chunks_exact_mut(nj).enumerate() {
            let row = &self.a[i * nk..(i + 1) * nk];
            // 四行一组，少读写几遍结果行；((m + a) + b) + c) + d 的次序和逐行加一样
            let mut nz = [0usize; 4];
            let mut q = 0;
            for (k, &v) in row.iter().enumerate() {
                if v == 0.0 {
                    continue;
                }
                nz[q] = k;
                q += 1;
                if q == 4 {
                    q = 0;
                    let r = nz.map(|k| &o.a[k * nj..(k + 1) * nj]);
                    let v = nz.map(|k| row[k]);
                    for (j, x) in mrow.iter_mut().enumerate() {
                        *x = *x + v[0] * r[0][j] + v[1] * r[1][j] + v[2] * r[2][j] + v[3] * r[3][j];
                    }
                }
            }
            for &k in &nz[..q] {
                let v = row[k];
                for (x, y) in mrow.iter_mut().zip(&o.a[k * nj..(k + 1) * nj]) {
                    *x += v * y;
                }
            }
        }
        m
    }
    /// 乘积，但把舍入噪声清成 0：|元素| ≤ NOISE·Σ|a·b| 说明是大数相消剩下的，真值就是 0。
    /// 判秩之前必须清掉，否则整行都是 1e-17 噪声的行会被行列平衡放大到 1，奇异矩阵被判成非奇异。
    pub fn matmul_clean(&self, o: &DMat) -> DMat {
        let mut m = self.matmul(o);
        let abs = |x: &DMat| DMat { r: x.r, c: x.c, a: x.a.iter().map(|v| v.abs()).collect() };
        for (v, s) in m.a.iter_mut().zip(abs(self).matmul(&abs(o)).a) {
            if v.abs() <= NOISE * s {
                *v = 0.0;
            }
        }
        m
    }
    pub fn matvec(&self, x: &[f64]) -> Vec<f64> {
        #[cfg(target_arch = "x86_64")]
        if self.r > 4 && std::is_x86_feature_detected!("avx2") {
            return unsafe { self.matvec_avx2(x) };
        }
        self.matvec_body(x)
    }
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    unsafe fn matvec_avx2(&self, x: &[f64]) -> Vec<f64> {
        self.matvec_body(x)
    }
    #[inline(always)]
    fn matvec_body(&self, x: &[f64]) -> Vec<f64> {
        assert_eq!(self.c, x.len());
        (0..self.r).map(|i| dot(&self.a[i * self.c..(i + 1) * self.c], x)).collect()
    }
    /// 行向量 · x
    pub fn row_dot(&self, i: usize, x: &[f64]) -> f64 {
        dot(&self.a[i * self.c..(i + 1) * self.c], x)
    }
    /// Σ|行元素 · x 元素|（估算 row_dot 的舍入量级用）
    pub fn row_abs_dot(&self, i: usize, x: &[f64]) -> f64 {
        self.a[i * self.c..(i + 1) * self.c].iter().zip(x).map(|(a, b)| (a * b).abs()).sum()
    }
    pub fn transpose(&self) -> DMat {
        let mut m = DMat::zeros(self.c, self.r);
        for i in 0..self.r {
            for j in 0..self.c {
                m.a[j * self.r + i] = self.a[i * self.c + j];
            }
        }
        m
    }
    pub fn scale(&self, s: f64) -> DMat {
        DMat { r: self.r, c: self.c, a: self.a.iter().map(|v| v * s).collect() }
    }
    pub fn norm1(&self) -> f64 {
        (0..self.c).map(|j| (0..self.r).map(|i| self.at(i, j).abs()).sum::<f64>()).fold(0.0, f64::max)
    }
    /// 取子矩阵（行下标 rows、列下标 cols）
    pub fn sub(&self, rows: &[usize], cols: &[usize]) -> DMat {
        let mut m = DMat::zeros(rows.len(), cols.len());
        for (i, &ri) in rows.iter().enumerate() {
            for (j, &cj) in cols.iter().enumerate() {
                m.a[i * cols.len() + j] = self.at(ri, cj);
            }
        }
        m
    }
}

/// 反复左乘用的矩阵：零多的按行压缩（传输线把电路切成互不相连的小块，e^{Ah} 里九成以上是 0），其余照旧稠密
#[derive(Clone, Debug)]
pub enum Op {
    Dense(DMat),
    Sparse { ptr: Vec<u32>, idx: Vec<u32>, val: Vec<f64> },
}

impl Op {
    pub fn sparse(m: &DMat) -> Self {
        let (mut ptr, mut idx, mut val) = (vec![0u32], vec![], vec![]);
        for i in 0..m.r {
            for (j, &v) in m.a[i * m.c..(i + 1) * m.c].iter().enumerate() {
                if v != 0.0 {
                    idx.push(j as u32);
                    val.push(v);
                }
            }
            ptr.push(idx.len() as u32);
        }
        Op::Sparse { ptr, idx, val }
    }
    pub fn matvec(&self, x: &[f64]) -> Vec<f64> {
        match self {
            Op::Dense(m) => m.matvec(x),
            Op::Sparse { ptr, idx, val } => ptr
                .windows(2)
                .map(|w| {
                    let r = w[0] as usize..w[1] as usize;
                    idx[r.clone()].iter().zip(&val[r]).map(|(&j, v)| v * x[j as usize]).sum()
                })
                .collect(),
        }
    }
    /// 占的内存（字节）
    pub fn bytes(&self) -> usize {
        match self {
            Op::Dense(m) => m.a.len() * 8,
            Op::Sparse { ptr, idx, val } => (ptr.len() + idx.len()) * 4 + val.len() * 8,
        }
    }
}

/// 2 的幂（精确缩放用）：最接近 1/v 的 2^k
fn pow2_inv(v: f64) -> f64 {
    if v > 0.0 && v.is_finite() { 2f64.powi(-(v.log2().round() as i32)) } else { 1.0 }
}

/// 行列平衡（2 的幂，精确无舍入）：返回 (dr, dc)，使 diag(dr)·A·diag(dc) 每行、每列的最大元都在 [0.5, 2] 附近。
/// MNA 矩阵里电导（S）、电阻（Ω）、±1 混在一起，1 nΩ 和 1 GΩ 同时出现时元素跨度 1e18，
/// 不平衡就按全局最大元判奇异会把正常电路判成奇异。
pub fn equilibrate(a: &DMat) -> (Vec<f64>, Vec<f64>) {
    let (r, c) = (a.r, a.c);
    let dr: Vec<f64> = (0..r).map(|i| pow2_inv(a.a[i * c..(i + 1) * c].iter().fold(0.0f64, |s, v| s.max(v.abs())))).collect();
    let dc: Vec<f64> = (0..c).map(|j| pow2_inv((0..r).fold(0.0f64, |s, i| s.max((a.at(i, j) * dr[i]).abs())))).collect();
    (dr, dc)
}

/// 第 i 行 −= f × 第 k 行（只动 from 列起）
#[inline(always)]
fn row_sub(a: &mut [f64], c: usize, i: usize, k: usize, from: usize, f: f64) {
    let (lo, hi) = a.split_at_mut(i.max(k) * c);
    let (x, y) = if i > k { (&mut hi[..c], &lo[k * c..(k + 1) * c]) } else { (&mut lo[i * c..(i + 1) * c], &hi[..c]) };
    for (p, q) in x[from..].iter_mut().zip(&y[from..]) {
        *p += -f * q;
    }
}

/// 函数体编两份：有 AVX2 用一次算 4 个的那份，运算次序一样，结果逐位相同
macro_rules! simd {
    ($(#[$m:meta])* pub fn $name:ident / $body:ident / $fast:ident ($($a:ident: $t:ty),*) -> $r:ty) => {
        $(#[$m])*
        pub fn $name($($a: $t),*) -> $r {
            #[cfg(target_arch = "x86_64")]
            if std::is_x86_feature_detected!("avx2") {
                return unsafe { $fast($($a),*) };
            }
            $body($($a),*)
        }
        #[cfg(target_arch = "x86_64")]
        #[target_feature(enable = "avx2")]
        unsafe fn $fast($($a: $t),*) -> $r {
            $body($($a),*)
        }
    };
}

/// 舍入噪声的相对门槛（矩阵元、判奇异的主元共用）
pub const NOISE: f64 = 1e-14;

simd! {
    /// 左零空间（全主元消去，先行列平衡）。返回 (主元行下标, 零空间)：零空间每行 w 满足 w·A = 0，行数 = n − 秩。
    /// 主元门槛和 solve 同一个。不用 A·Aᵀ 的特征值：那样条件数平方，1 MΩ 这种弱连接（奇异值比 1e-6，平方 1e-12）
    /// 会和真零混在一起。A 要先清过噪声（见 matmul_clean）。
    pub fn left_null / left_null_body / left_null_avx2 (a: &DMat) -> (Vec<usize>, DMat)
}

#[inline(always)]
fn left_null_body(a: &DMat) -> (Vec<usize>, DMat) {
    let n = a.r;
    assert_eq!(a.c, n);
    let (dr, dc) = equilibrate(a);
    let mut m = a.clone();
    for i in 0..n {
        for j in 0..n {
            m.a[i * n + j] *= dr[i] * dc[j];
        }
    }
    let mut w = DMat::eye(n); // 行变换的累积：w · (平衡后的 A) = m
    let mut row: Vec<usize> = (0..n).collect();
    let mut col: Vec<usize> = (0..n).collect();
    let scale = m.a.iter().fold(0.0f64, |s, v| s.max(v.abs())).max(1e-300);
    let mut rank = n;
    for k in 0..n {
        let (mut pi, mut pj, mut pv) = (k, k, 0.0f64);
        for i in k..n {
            let r = &m.a[row[i] * n..(row[i] + 1) * n];
            for (j, &c) in col.iter().enumerate().skip(k) {
                let v = r[c].abs();
                if v > pv {
                    (pi, pj, pv) = (i, j, v);
                }
            }
        }
        if pv <= NOISE * scale {
            rank = k;
            break;
        }
        row.swap(k, pi);
        col.swap(k, pj);
        let (rk, piv) = (row[k], m.at(row[k], col[k]));
        for &ri in &row[k + 1..] {
            let f = m.at(ri, col[k]) / piv;
            if f == 0.0 {
                continue;
            }
            row_sub(&mut m.a, n, ri, rk, 0, f);
            row_sub(&mut w.a, n, ri, rk, 0, f);
        }
    }
    let mut nul = DMat::zeros(n - rank, n);
    for (q, &ri) in row[rank..].iter().enumerate() {
        for j in 0..n {
            nul.set(q, j, w.at(ri, j) * dr[j]); // 还原到平衡前的方程
        }
    }
    let mut piv = row[..rank].to_vec();
    piv.sort_unstable();
    (piv, nul)
}

simd! {
    /// 解 A X = B（先行列平衡，再部分主元高斯消去）。A 奇异返回 None。
    /// 判奇异：平衡后的主元 ≤ 1e-14（平衡后各行列最大元 ~1，相当于按行列各自量级的相对门槛）。
    pub fn solve / solve_body / solve_avx2 (a: &DMat, b: &DMat) -> Option<DMat>
}

#[inline(always)]
fn solve_body(a: &DMat, b: &DMat) -> Option<DMat> {
    let n = a.r;
    assert_eq!(a.c, n);
    assert_eq!(b.r, n);
    let (dr, dc) = equilibrate(a);
    let mut m = a.clone();
    for i in 0..n {
        for j in 0..n {
            m.a[i * n + j] *= dr[i] * dc[j];
        }
    }
    let mut x = b.clone();
    for i in 0..n {
        for j in 0..x.c {
            x.a[i * x.c + j] *= dr[i];
        }
    }
    let scale = m.a.iter().fold(0.0f64, |s, v| s.max(v.abs())).max(1e-300);
    for k in 0..n {
        let mut p = k;
        for i in k + 1..n {
            if m.at(i, k).abs() > m.at(p, k).abs() {
                p = i;
            }
        }
        if m.at(p, k).abs() <= NOISE * scale {
            return None;
        }
        if p != k {
            for j in 0..n {
                m.a.swap(k * n + j, p * n + j);
            }
            for j in 0..x.c {
                x.a.swap(k * x.c + j, p * x.c + j);
            }
        }
        let piv = m.at(k, k);
        for i in k + 1..n {
            let f = m.at(i, k) / piv;
            if f == 0.0 {
                continue;
            }
            row_sub(&mut m.a, n, i, k, k, f);
            row_sub(&mut x.a, b.c, i, k, 0, f);
        }
    }
    for k in (0..n).rev() {
        for i in k + 1..n {
            let f = m.at(k, i);
            if f != 0.0 {
                row_sub(&mut x.a, b.c, k, i, 0, f);
            }
        }
        let piv = m.at(k, k);
        for v in &mut x.a[k * b.c..(k + 1) * b.c] {
            *v /= piv;
        }
    }
    // 未知量按列缩放还原：A·diag(dc)·y = b → x = diag(dc)·y
    for i in 0..n {
        for j in 0..x.c {
            x.a[i * x.c + j] *= dc[i];
        }
    }
    Some(x)
}

/// 对称矩阵特征分解（循环 Jacobi）。返回 (特征值, 特征向量按列)。
pub fn sym_eig(a: &DMat) -> (Vec<f64>, DMat) {
    let n = a.r;
    let mut m = a.clone();
    let mut v = DMat::eye(n);
    for _sweep in 0..100 {
        let off: f64 = (0..n).flat_map(|i| (0..n).filter(move |&j| j != i).map(move |j| (i, j)))
            .map(|(i, j)| m.at(i, j).powi(2)).sum();
        let tot: f64 = m.a.iter().map(|x| x * x).sum();
        if off <= 1e-30 * tot.max(1e-300) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = m.at(p, q);
                if apq == 0.0 {
                    continue;
                }
                let theta = (m.at(q, q) - m.at(p, p)) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let mkp = m.at(k, p);
                    let mkq = m.at(k, q);
                    m.set(k, p, c * mkp - s * mkq);
                    m.set(k, q, s * mkp + c * mkq);
                }
                for k in 0..n {
                    let mpk = m.at(p, k);
                    let mqk = m.at(q, k);
                    m.set(p, k, c * mpk - s * mqk);
                    m.set(q, k, s * mpk + c * mqk);
                }
                for k in 0..n {
                    let vkp = v.at(k, p);
                    let vkq = v.at(k, q);
                    v.set(k, p, c * vkp - s * vkq);
                    v.set(k, q, s * vkp + c * vkq);
                }
            }
        }
    }
    ((0..n).map(|i| m.at(i, i)).collect(), v)
}

/// 平衡（Parlett–Reinsch，2 的幂，精确无舍入）：找对角 D 使 B = D⁻¹·A·D 各行列范数相近，返回 D 的对角。
/// 状态里电压、电流混在一起，小电容 / 小电阻让 A 的 1-范数比特征值大一两个量级（PFC+LLC 级联 8.9e13 vs 1.8e12），
/// 缩放平方次数跟着多、舍入放大；平衡后范数降到 3.7e12。
pub fn balance(a: &DMat) -> Vec<f64> {
    let n = a.r;
    let mut m = a.clone();
    let mut d = vec![1.0; n];
    for _ in 0..200 {
        let mut done = true;
        for i in 0..n {
            let (mut c, mut r) = (0.0, 0.0);
            for j in 0..n {
                if j != i {
                    c += m.at(j, i).abs();
                    r += m.at(i, j).abs();
                }
            }
            if c == 0.0 || r == 0.0 {
                continue;
            }
            let f = 2f64.powi((0.5 * (r / c).log2()).round() as i32);
            if f != 1.0 && c * f + r / f < 0.95 * (c + r) {
                for j in 0..n {
                    m.a[j * n + i] *= f; // 列 i × f
                    m.a[i * n + j] /= f; // 行 i ÷ f
                }
                d[i] *= f;
                done = false;
            }
        }
        if done {
            break;
        }
    }
    d
}

/// e^{A h}：先平衡（D⁻¹AD），缩放到 1-范数 ≤ 0.5，12 阶 Taylor（Horner），再平方回来，最后 D·e^{Bh}·D⁻¹。
/// 对 mpmath 60 位真值（PFC+LLC 级联主模式，h = 200 ns）：不平衡列相对误差 3.2e-9（平方 26 次），
/// 平衡后 1.1e-10（21 次）。3e-9 级的系统偏差落在母线电容慢模态上，等效约 0.7 W 的虚假损耗（逐元件能量对账查出）。
pub fn expm(a: &DMat, h: f64) -> DMat {
    static RAW: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *RAW.get_or_init(|| std::env::var("OHMSEEK_EXPM_RAW").is_ok()) {
        return expm_raw(a, h); // 复现修正前的行为（对照用）
    }
    let n = a.r;
    let d = balance(a);
    let mut b = a.clone();
    for i in 0..n {
        for j in 0..n {
            b.a[i * n + j] *= d[j] / d[i];
        }
    }
    let mut e = expm_raw(&b, h);
    for i in 0..n {
        for j in 0..n {
            e.a[i * n + j] *= d[i] / d[j];
        }
    }
    e
}

/// e^{A·h}、e^{A·2h}、e^{A·4h} … 共至多 `top + 1` 个，到缩放后 1-范数超过 0.5 为止（往上由调用方逐级平方：
/// e^{A·2^(k+1)·h} = (e^{A·2^k·h})²，和 `expm` 自己的平方是同一串运算）。
/// 各级共用一组幂 B^p（平衡后的 B），每级只是 12 阶 Taylor 的线性组合，不用各算 12 次矩阵乘。
/// h 本身就太大时返回空。
pub fn expm_low(a: &DMat, h: f64, top: usize) -> Vec<DMat> {
    const P: usize = 12;
    let n = a.r;
    let d = balance(a);
    let mut b = a.scale(h);
    for i in 0..n {
        for j in 0..n {
            b.a[i * n + j] *= d[j] / d[i];
        }
    }
    let nrm = b.norm1();
    // 幂按最高一级缩放（‖B‖ ≤ 0.5），不会上溢；往下各级乘 2 的负幂，精确
    let hi = (0..=top).take_while(|&k| nrm * (1u64 << k) as f64 <= 0.5).count();
    if hi == 0 || !nrm.is_finite() {
        return vec![];
    }
    let b = b.scale((1u64 << (hi - 1)) as f64);
    let mut pw = vec![b.clone()];
    let mut f = 1.0;
    for p in 2..=P {
        pw.push(b.matmul(&pw[p - 2]));
    }
    for (p, m) in pw.iter_mut().enumerate() {
        f *= (p + 1) as f64;
        *m = m.scale(1.0 / f);
        for i in 0..n {
            for j in 0..n {
                m.a[i * n + j] *= d[i] / d[j];
            }
        }
    }
    (0..hi)
        .map(|k| {
            let t = 0.5f64.powi((hi - 1 - k) as i32);
            let mut e = pw[P - 1].scale(t);
            for m in pw[..P - 1].iter().rev() {
                for (x, y) in e.a.iter_mut().zip(&m.a) {
                    *x = (*x + y) * t;
                }
            }
            for i in 0..n {
                e.a[i * n + i] += 1.0;
            }
            e
        })
        .collect()
}

/// 不平衡的缩放平方 + Taylor（对照 / 测试用）
pub fn expm_raw(a: &DMat, h: f64) -> DMat {
    let n = a.r;
    let nrm = a.norm1() * h.abs();
    let s = if nrm > 0.5 { (nrm / 0.5).log2().ceil() as i32 } else { 0 };
    let hs = h / 2f64.powi(s);
    let ah = a.scale(hs);
    let mut e = DMat::eye(n);
    for k in (1..=12).rev() {
        e = ah.matmul(&e).scale(1.0 / k as f64);
        for i in 0..n {
            e.a[i * n + i] += 1.0;
        }
    }
    for _ in 0..s {
        e = e.matmul(&e);
    }
    e
}

/// 一般实方阵的特征值（只要值，不要向量）：平衡 → 消去法约化成上 Hessenberg → 双位移 QR（Numerical Recipes hqr）。
/// 返回 (实部, 虚部)；某个特征值 60 次迭代还不收敛返回 None。
pub fn eigvals(a: &DMat) -> Option<Vec<(f64, f64)>> {
    let n = a.r;
    assert_eq!(a.c, n);
    if n == 0 {
        return Some(vec![]);
    }
    let d = balance(a);
    let mut h = a.clone();
    for i in 0..n {
        for j in 0..n {
            h.a[i * n + j] *= d[j] / d[i];
        }
    }
    // 消去法约化（带主元）：第 m 列对角线下两格起清零
    for m in 1..n.saturating_sub(1) {
        let (mut x, mut p) = (0.0f64, m);
        for j in m..n {
            if h.at(j, m - 1).abs() > x.abs() {
                x = h.at(j, m - 1);
                p = j;
            }
        }
        if p != m {
            for j in m - 1..n {
                h.a.swap(p * n + j, m * n + j);
            }
            for j in 0..n {
                h.a.swap(j * n + p, j * n + m);
            }
        }
        if x != 0.0 {
            for i in m + 1..n {
                let y = h.at(i, m - 1);
                if y != 0.0 {
                    let y = y / x;
                    h.set(i, m - 1, 0.0);
                    for j in m..n {
                        let v = h.at(m, j);
                        h.add(i, j, -y * v);
                    }
                    for j in 0..n {
                        let v = h.at(j, i);
                        h.add(j, m, y * v);
                    }
                }
            }
        }
    }
    // 双位移 QR（下标按 1 起，和 NR 原文一一对应）
    let at = |h: &DMat, i: isize, j: isize| h.a[(i as usize - 1) * n + (j as usize - 1)];
    let set = |h: &mut DMat, i: isize, j: isize, v: f64| h.a[(i as usize - 1) * n + (j as usize - 1)] = v;
    let nn0 = n as isize;
    let mut wr = vec![0.0; n + 1];
    let mut wi = vec![0.0; n + 1];
    let mut anorm = 0.0;
    for i in 1..=nn0 {
        for j in (i - 1).max(1)..=nn0 {
            anorm += at(&h, i, j).abs();
        }
    }
    let mut nn = nn0;
    let mut t = 0.0;
    while nn >= 1 {
        let mut its = 0;
        loop {
            let mut l = nn;
            while l >= 2 {
                let mut s = at(&h, l - 1, l - 1).abs() + at(&h, l, l).abs();
                if s == 0.0 {
                    s = anorm;
                }
                if at(&h, l, l - 1).abs() + s == s {
                    set(&mut h, l, l - 1, 0.0);
                    break;
                }
                l -= 1;
            }
            let mut x = at(&h, nn, nn);
            if l == nn {
                wr[nn as usize] = x + t;
                wi[nn as usize] = 0.0;
                nn -= 1;
            } else {
                let mut y = at(&h, nn - 1, nn - 1);
                let mut w = at(&h, nn, nn - 1) * at(&h, nn - 1, nn);
                if l == nn - 1 {
                    let p = 0.5 * (y - x);
                    let q = p * p + w;
                    let mut z = q.abs().sqrt();
                    x += t;
                    let (a1, a2) = (nn as usize - 1, nn as usize);
                    if q >= 0.0 {
                        z = p + if p >= 0.0 { z } else { -z };
                        wr[a1] = x + z;
                        wr[a2] = x + z;
                        if z != 0.0 {
                            wr[a2] = x - w / z;
                        }
                        wi[a1] = 0.0;
                        wi[a2] = 0.0;
                    } else {
                        wr[a1] = x + p;
                        wr[a2] = x + p;
                        wi[a1] = -z;
                        wi[a2] = z;
                    }
                    nn -= 2;
                } else {
                    if its == 60 {
                        return None;
                    }
                    if its == 10 || its == 20 || its == 40 {
                        // 例外位移
                        t += x;
                        for i in 1..=nn {
                            let v = at(&h, i, i);
                            set(&mut h, i, i, v - x);
                        }
                        let s = at(&h, nn, nn - 1).abs() + at(&h, nn - 1, nn - 2).abs();
                        x = 0.75 * s;
                        y = x;
                        w = -0.4375 * s * s;
                    }
                    its += 1;
                    let (mut p, mut q, mut r) = (0.0, 0.0, 0.0);
                    let mut m = nn - 2;
                    while m >= l {
                        let z = at(&h, m, m);
                        let r0 = x - z;
                        let s0 = y - z;
                        p = (r0 * s0 - w) / at(&h, m + 1, m) + at(&h, m, m + 1);
                        q = at(&h, m + 1, m + 1) - z - r0 - s0;
                        r = at(&h, m + 2, m + 1);
                        let s = p.abs() + q.abs() + r.abs();
                        p /= s;
                        q /= s;
                        r /= s;
                        if m == l {
                            break;
                        }
                        let u = at(&h, m, m - 1).abs() * (q.abs() + r.abs());
                        let v = p.abs() * (at(&h, m - 1, m - 1).abs() + z.abs() + at(&h, m + 1, m + 1).abs());
                        if u + v == v {
                            break;
                        }
                        m -= 1;
                    }
                    for i in m + 2..=nn {
                        set(&mut h, i, i - 2, 0.0);
                        if i != m + 2 {
                            set(&mut h, i, i - 3, 0.0);
                        }
                    }
                    let mut k = m;
                    while k <= nn - 1 {
                        if k != m {
                            p = at(&h, k, k - 1);
                            q = at(&h, k + 1, k - 1);
                            r = 0.0;
                            if k != nn - 1 {
                                r = at(&h, k + 2, k - 1);
                            }
                            x = p.abs() + q.abs() + r.abs();
                            if x != 0.0 {
                                p /= x;
                                q /= x;
                                r /= x;
                            }
                        }
                        let s0 = (p * p + q * q + r * r).sqrt();
                        let s = if p >= 0.0 { s0 } else { -s0 };
                        if s != 0.0 {
                            if k == m {
                                if l != m {
                                    let v = at(&h, k, k - 1);
                                    set(&mut h, k, k - 1, -v);
                                }
                            } else {
                                set(&mut h, k, k - 1, -s * x);
                            }
                            p += s;
                            x = p / s;
                            y = q / s;
                            let z = r / s;
                            q /= p;
                            r /= p;
                            for j in k..=nn {
                                let mut pp = at(&h, k, j) + q * at(&h, k + 1, j);
                                if k != nn - 1 {
                                    pp += r * at(&h, k + 2, j);
                                    let v = at(&h, k + 2, j);
                                    set(&mut h, k + 2, j, v - pp * z);
                                }
                                let v = at(&h, k + 1, j);
                                set(&mut h, k + 1, j, v - pp * y);
                                let v = at(&h, k, j);
                                set(&mut h, k, j, v - pp * x);
                            }
                            let mmin = nn.min(k + 3);
                            for i in l..=mmin {
                                let mut pp = x * at(&h, i, k) + y * at(&h, i, k + 1);
                                if k != nn - 1 {
                                    pp += z * at(&h, i, k + 2);
                                    let v = at(&h, i, k + 2);
                                    set(&mut h, i, k + 2, v - pp * r);
                                }
                                let v = at(&h, i, k + 1);
                                set(&mut h, i, k + 1, v - pp * q);
                                let v = at(&h, i, k);
                                set(&mut h, i, k, v - pp);
                            }
                        }
                        k += 1;
                    }
                }
            }
            if l >= nn - 1 {
                break;
            }
        }
    }
    Some((1..=n).map(|i| (wr[i], wi[i])).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_small() {
        let a = DMat { r: 2, c: 2, a: vec![2.0, 1.0, 1.0, 3.0] };
        let b = DMat { r: 2, c: 1, a: vec![3.0, 5.0] };
        let x = solve(&a, &b).unwrap();
        assert!((x.a[0] - 0.8).abs() < 1e-14 && (x.a[1] - 1.4).abs() < 1e-14);
    }

    /// 元素跨度 1e15 的非奇异矩阵（1 µΩ 电导 1e6 和 1 GΩ 电导 1e-9）不能判成奇异；真奇异的照样判出来
    #[test]
    fn solve_wide_span() {
        // 代数节点 d（1 µΩ 接源、1 kΩ 接 b）和只经 1 GΩ + 1 GΩ 的节点 c 的 KCL
        let (g1, g2, g3) = (1e6, 1e-3, 1e-9);
        let a = DMat { r: 2, c: 2, a: vec![g1 + g2, 0.0, 0.0, 2.0 * g3] };
        let b = DMat { r: 2, c: 1, a: vec![g1 * 1.0, g3 * 0.5] };
        let x = solve(&a, &b).expect("跨度大但非奇异");
        assert!((x.a[0] - g1 / (g1 + g2)).abs() < 1e-15 && (x.a[1] - 0.25).abs() < 1e-15, "{x:?}");
        let s = DMat { r: 2, c: 2, a: vec![1e6, 1e-9, 2e6, 2e-9] };
        assert!(solve(&s, &b).is_none(), "秩 1 应判奇异");
    }

    #[test]
    fn eig_sym() {
        let a = DMat { r: 3, c: 3, a: vec![2.0, -1.0, 0.0, -1.0, 2.0, -1.0, 0.0, -1.0, 2.0] };
        let (l, v) = sym_eig(&a);
        let mut ls = l.clone();
        ls.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let ex = [2.0 - 2f64.sqrt(), 2.0, 2.0 + 2f64.sqrt()];
        for i in 0..3 {
            assert!((ls[i] - ex[i]).abs() < 1e-12);
        }
        // A V = V Λ
        let av = a.matmul(&v);
        for j in 0..3 {
            for i in 0..3 {
                assert!((av.at(i, j) - v.at(i, j) * l[j]).abs() < 1e-12);
            }
        }
    }

    /// 一般实矩阵特征值：已知谱（欠阻尼对、刚性实根、无阻尼慢对、0）做非正交相似变换后再求
    #[test]
    fn eigvals_general() {
        let n = 6;
        let mut d = DMat::zeros(n, n);
        let blk = [(0, -1e3, 3e4), (3, 0.0, 314.0)];
        for &(k, re, im) in &blk {
            d.set(k, k, re);
            d.set(k, k + 1, im);
            d.set(k + 1, k, -im);
            d.set(k + 1, k + 1, re);
        }
        d.set(2, 2, -1e9);
        // 第 5 个是 0（增广输入那种全 0 行）
        let mut t = DMat::eye(n);
        for i in 0..n {
            for j in i + 1..n {
                t.set(i, j, 0.3 + 0.1 * (i + 2 * j) as f64);
            }
        }
        let ti = solve(&t, &DMat::eye(n)).unwrap();
        let a = t.matmul(&d).matmul(&ti);
        let mut ev = eigvals(&a).unwrap();
        ev.sort_by(|p, q| (p.0, p.1).partial_cmp(&(q.0, q.1)).unwrap());
        let ex = [(-1e9, 0.0), (-1e3, -3e4), (-1e3, 3e4), (0.0, -314.0), (0.0, 0.0), (0.0, 314.0)];
        for (g, e) in ev.iter().zip(&ex) {
            let err = ((g.0 - e.0).powi(2) + (g.1 - e.1).powi(2)).sqrt();
            assert!(err < 1e-6 * e.0.hypot(e.1).max(1e3), "{ev:?}");
        }
        // 2×2 旋转 / 1×1 / 空
        let r = eigvals(&DMat { r: 2, c: 2, a: vec![0.0, 1.0, -1.0, 0.0] }).unwrap();
        assert!(r.iter().all(|p| p.0.abs() < 1e-15 && (p.1.abs() - 1.0).abs() < 1e-15), "{r:?}");
        assert_eq!(eigvals(&DMat { r: 1, c: 1, a: vec![-2.0] }).unwrap(), vec![(-2.0, 0.0)]);
        assert!(eigvals(&DMat::zeros(0, 0)).unwrap().is_empty());
    }

    #[test]
    fn expm_rotation_dyn() {
        let a = DMat { r: 2, c: 2, a: vec![0.0, 1.0, -1.0, 0.0] };
        let e = expm(&a, 1.0);
        assert!((e.at(0, 0) - 1f64.cos()).abs() < 1e-13);
        assert!((e.at(0, 1) - 1f64.sin()).abs() < 1e-13);
    }
}
