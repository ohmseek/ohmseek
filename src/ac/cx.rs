// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 复数（频率响应用）和小型复线性方程组。

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cx {
    pub re: f64,
    pub im: f64,
}

pub const J: Cx = Cx { re: 0.0, im: 1.0 };

impl Cx {
    pub const fn new(re: f64, im: f64) -> Self {
        Cx { re, im }
    }
    pub const fn real(re: f64) -> Self {
        Cx { re, im: 0.0 }
    }
    /// e^{jθ}
    pub fn cis(th: f64) -> Self {
        Cx { re: th.cos(), im: th.sin() }
    }
    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
    pub fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
    pub fn conj(self) -> Self {
        Cx::new(self.re, -self.im)
    }
    pub fn db(self) -> f64 {
        20.0 * self.abs().log10()
    }
    pub fn deg(self) -> f64 {
        self.arg().to_degrees()
    }
    pub fn inv(self) -> Self {
        // Smith 算法：避免 re² + im² 上溢 / 下溢
        if self.re.abs() >= self.im.abs() {
            let r = self.im / self.re;
            let d = self.re + self.im * r;
            Cx::new(1.0 / d, -r / d)
        } else {
            let r = self.re / self.im;
            let d = self.re * r + self.im;
            Cx::new(r / d, -1.0 / d)
        }
    }
    pub fn exp(self) -> Self {
        Cx::cis(self.im) * self.re.exp()
    }
}

impl Add for Cx {
    type Output = Cx;
    fn add(self, o: Cx) -> Cx {
        Cx::new(self.re + o.re, self.im + o.im)
    }
}
impl AddAssign for Cx {
    fn add_assign(&mut self, o: Cx) {
        self.re += o.re;
        self.im += o.im;
    }
}
impl Sub for Cx {
    type Output = Cx;
    fn sub(self, o: Cx) -> Cx {
        Cx::new(self.re - o.re, self.im - o.im)
    }
}
impl Mul for Cx {
    type Output = Cx;
    fn mul(self, o: Cx) -> Cx {
        Cx::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
}
impl Mul<f64> for Cx {
    type Output = Cx;
    fn mul(self, s: f64) -> Cx {
        Cx::new(self.re * s, self.im * s)
    }
}
impl Div for Cx {
    type Output = Cx;
    #[allow(clippy::suspicious_arithmetic_impl)]
    fn div(self, o: Cx) -> Cx {
        self * o.inv()
    }
}
impl Div<f64> for Cx {
    type Output = Cx;
    fn div(self, s: f64) -> Cx {
        Cx::new(self.re / s, self.im / s)
    }
}
impl Neg for Cx {
    type Output = Cx;
    fn neg(self) -> Cx {
        Cx::new(-self.re, -self.im)
    }
}

/// 多项式求值，系数升幂：c[0] + c[1]·x + c[2]·x² + …
pub fn polyval(c: &[f64], x: Cx) -> Cx {
    c.iter().rev().fold(Cx::default(), |acc, &v| acc * x + Cx::real(v))
}

/// 复线性方程组 A·x = b（n×n 行主序，部分选主元高斯消元）；奇异返回 None
pub fn csolve(mut a: Vec<Cx>, n: usize, mut b: Vec<Cx>) -> Option<Vec<Cx>> {
    assert_eq!(a.len(), n * n);
    assert_eq!(b.len(), n);
    for col in 0..n {
        let p = (col..n).max_by(|&i, &j| a[i * n + col].abs().total_cmp(&a[j * n + col].abs()))?;
        if a[p * n + col].abs() < 1e-300 {
            return None;
        }
        if p != col {
            for j in 0..n {
                a.swap(p * n + j, col * n + j);
            }
            b.swap(p, col);
        }
        let inv = a[col * n + col].inv();
        for i in col + 1..n {
            let f = a[i * n + col] * inv;
            if f == Cx::default() {
                continue;
            }
            for j in col..n {
                let v = a[col * n + j];
                a[i * n + j] = a[i * n + j] - f * v;
            }
            let v = b[col];
            b[i] = b[i] - f * v;
        }
    }
    let mut x = vec![Cx::default(); n];
    for i in (0..n).rev() {
        let mut s = b[i];
        for j in i + 1..n {
            s = s - a[i * n + j] * x[j];
        }
        x[i] = s / a[i * n + i];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_and_poly() {
        // (1+j)x + 2y = 3 ; x − j y = 1
        let a = vec![Cx::new(1.0, 1.0), Cx::real(2.0), Cx::real(1.0), Cx::new(0.0, -1.0)];
        let b = vec![Cx::real(3.0), Cx::real(1.0)];
        let x = csolve(a.clone(), 2, b.clone()).unwrap();
        for i in 0..2 {
            let r = a[2 * i] * x[0] + a[2 * i + 1] * x[1] - b[i];
            assert!(r.abs() < 1e-14, "{r:?}");
        }
        // 1 + 2x + 3x² 在 x = j：1 + 2j − 3
        let v = polyval(&[1.0, 2.0, 3.0], J);
        assert!((v - Cx::new(-2.0, 2.0)).abs() < 1e-15);
        assert!((Cx::new(3.0, 4.0).inv() * Cx::new(3.0, 4.0) - Cx::real(1.0)).abs() < 1e-15);
    }
}
