// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 记录 csv 用的快速浮点格式化：9 位有效数字的科学计数法（d.dddddddde±XX）。
//! 标准库的 `{:.8e}` 走精确十进制展开，40 万行 × 35 列要好几秒；这里用 log10 + 整数尾数，
//! 末位可能和精确舍入差 1（相对 1e-9 量级），对波形记录没有影响。

pub fn push_sci(s: &mut String, v: f64) {
    if v == 0.0 {
        s.push_str("0.00000000e0");
        return;
    }
    if !v.is_finite() {
        s.push_str(if v.is_nan() { "NaN" } else if v > 0.0 { "inf" } else { "-inf" });
        return;
    }
    let mut a = v.abs();
    if v < 0.0 {
        s.push('-');
    }
    let mut e = a.log10().floor() as i32;
    // 尾数缩到 [1e8, 1e9)
    let scale = 8 - e;
    a = if scale >= 0 { a * pow10(scale) } else { a / pow10(-scale) };
    let mut m = a.round() as u64;
    if m >= 1_000_000_000 {
        m = (m + 5) / 10;
        e += 1;
    } else if m < 100_000_000 {
        m *= 10;
        e -= 1;
    }
    let mut d = [0u8; 9];
    for k in (0..9).rev() {
        d[k] = b'0' + (m % 10) as u8;
        m /= 10;
    }
    s.push(d[0] as char);
    s.push('.');
    for &c in &d[1..] {
        s.push(c as char);
    }
    s.push('e');
    if e < 0 {
        s.push('-');
    }
    let mut eu = e.unsigned_abs();
    let mut eb = [0u8; 4];
    let mut n = 0;
    loop {
        eb[n] = b'0' + (eu % 10) as u8;
        n += 1;
        eu /= 10;
        if eu == 0 {
            break;
        }
    }
    for k in (0..n).rev() {
        s.push(eb[k] as char);
    }
}

fn pow10(k: i32) -> f64 {
    // 10^k 在 k ≤ 22 时 f64 精确；更大的分两段乘
    const T: [f64; 23] = [
        1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20,
        1e21, 1e22,
    ];
    if (k as usize) < T.len() {
        T[k as usize]
    } else {
        10f64.powi(k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_9_digits() {
        let vals = [
            1.0, -1.0, 0.1, 380.12345678, -2.5e-12, 9.99999999949e3, 1e-300, 1.7e308, 123456789.0, 0.30000000000000004,
            -6.283185307179586, 4.0e-9, 9.9999999996e-1,
        ];
        for &v in &vals {
            let mut s = String::new();
            push_sci(&mut s, v);
            let back: f64 = s.parse().unwrap();
            assert!(((back - v) / v).abs() < 1.1e-8, "{v} → {s}");
            // 尾数恰好 9 位
            let mant = s.trim_start_matches('-').split('e').next().unwrap();
            assert_eq!(mant.len(), 10, "{s}");
        }
        let mut s = String::new();
        push_sci(&mut s, 0.0);
        assert_eq!(s.parse::<f64>().unwrap(), 0.0);
    }
}
