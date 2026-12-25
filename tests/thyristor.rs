// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 晶闸管（`T`）：触发、过零关断、换流重叠，结果都和手算公式比

use ohmseek::circuit::Circuit;
use ohmseek::sim::{Row, Sim};
use std::f64::consts::PI;

const F: f64 = 50.0;
const W: f64 = 2.0 * PI * F;

/// 角度（度）对应的时刻
fn at(deg: f64) -> f64 {
    deg / 360.0 / F
}

/// 每周期一个触发脉冲：从 `deg` 开始，宽 `width` 度
fn pulse(name: &str, deg: f64, width: f64) -> String {
    let p = |d: f64| at(d.rem_euclid(360.0));
    format!("GATE {name} period=20m on={:e} off={:e}\n", p(deg), p(deg + width))
}

fn run(net: &str, tend: f64) -> (Circuit, Vec<Row>) {
    let c = Circuit::parse(net).unwrap();
    let mut s = Sim::new(&c, 20e-6).unwrap();
    s.rec = Some(vec![]);
    s.run_until(tend).unwrap_or_else(|e| panic!("{e}\n{net}"));
    assert_eq!(s.stats.inductor_cuts, 0, "{net}");
    let rows = s.rec.take().unwrap();
    (c, rows)
}

fn k(c: &Circuit, name: &str) -> usize {
    c.probes.iter().position(|p| p.name == name).unwrap_or_else(|| panic!("{name}"))
}

/// [t0, t1] 里的平均值（梯形）
fn mean(rows: &[Row], k: usize, t0: f64, t1: f64) -> f64 {
    let v = |r: &Row| r.vals[k];
    rows.windows(2).map(|w| {
        let (a, b) = (w[0].t.max(t0), w[1].t.min(t1));
        if b <= a { return 0.0; }
        let y = |t: f64| v(&w[0]) + (v(&w[1]) - v(&w[0])) * (t - w[0].t) / (w[1].t - w[0].t);
        0.5 * (y(a) + y(b)) * (b - a)
    }).sum::<f64>() / (t1 - t0)
}

/// 某个开关每次翻转的 (时刻, 翻转后)
fn flips(c: &Circuit, rows: &[Row], sw: &str) -> Vec<(f64, bool)> {
    let i = c.switches.iter().position(|s| s.name == sw).unwrap();
    rows.windows(2).filter(|w| (w[0].bits ^ w[1].bits) >> i & 1 == 1).map(|w| (w[1].t, w[1].bits >> i & 1 == 1)).collect()
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b}");
}

/// 半波、纯电阻：短脉冲触发，脉冲结束后继续导通，到电源过零才关断
#[test]
fn half_wave_resistive_latches_until_the_current_is_zero() {
    let net = format!("V Vs a 0 0 amp=100 f=50\nT T1 a k gate=G\nR R1 k 0 10\n{}", pulse("G", 60.0, 2.0));
    let (c, rows) = run(&net, 40e-3);
    let f = flips(&c, &rows, "T1");
    assert_eq!(f.len(), 4, "{f:?}");
    for (n, (t, on)) in f.iter().enumerate() {
        let want = at([60.0, 180.0, 420.0, 540.0][n]);
        assert_eq!(*on, n % 2 == 0);
        near(*t, want, 1e-12, "flip");
    }
    near(mean(&rows, k(&c, "v(k)"), 0.0, 20e-3), 100.0 / (2.0 * PI) * 1.5, 2e-3, "mean");
}

/// 半波、阻感负载：电流过电源零点后继续流，熄灭角满足 sin(β−φ) = sin(α−φ)·e^{−(β−α)/tanφ}
#[test]
fn half_wave_inductive_extinction_angle() {
    let (r, l, al) = (10.0, 50e-3, 75f64);
    let net = format!("V Vs a 0 0 amp=100 f=50\nT T1 a k gate=G\nR R1 k m {r}\nL L1 m 0 {l}\n{}", pulse("G", al, 1.0));
    let (c, rows) = run(&net, 20e-3);
    let f = flips(&c, &rows, "T1");
    assert_eq!(f.len(), 2, "{f:?}");
    let (phi, al) = ((W * l / r).atan(), al.to_radians());
    let g = |b: f64| (b - phi).sin() - (al - phi).sin() * (-(b - al) / phi.tan()).exp();
    let (mut lo, mut hi) = (PI, 1.9 * PI);
    for _ in 0..80 {
        let m = 0.5 * (lo + hi);
        if g(m) > 0.0 { lo = m } else { hi = m }
    }
    near(f[1].0, lo / W, 1e-11, "extinction");
}

/// 反偏时触发没有用；没有触发就一直不导通；门极常开和二极管一样
#[test]
fn needs_gate_and_forward_voltage() {
    let net = |e: &str, g: &str| format!("V Vs a 0 0 amp=100 f=50\n{e}\nR R1 k m 10\nL L1 m 0 20m\n{g}");
    let (c, rows) = run(&net("T T1 a k gate=G", &pulse("G", 200.0, 100.0)), 60e-3);
    assert!(flips(&c, &rows, "T1").is_empty());
    let (c, rows) = run(&net("T T1 a k gate=G", "GATE G period=20m on=0 off=0"), 60e-3);
    assert!(flips(&c, &rows, "T1").is_empty());
    let (_, a) = run(&net("T T1 a k gate=G vf=1.2 ron=5m", "GATE G period=20m on=0 off=20m"), 60e-3);
    let (_, b) = run(&net("D T1 a k vf=1.2 ron=5m", ""), 60e-3);
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(&b) {
        assert_eq!((x.t, &x.vals), (y.t, &y.vals));
    }
}

/// 单相全控桥，网侧 1 mH，直流侧大电感：换流重叠角和平均电压
/// cos α − cos(α+u) = 2ωLs·Id/Vm，Vd = (2Vm/π)·cos α − (2ωLs/π)·Id
#[test]
fn two_pulse_bridge_commutation_overlap() {
    let (vm, ls, al, id) = (325.0, 1e-3, 45f64, 25.0);
    let net = format!(
        "V Vs s 0 0 amp={vm} f=50\nL Ls s a {ls} ic=-{id}\nT T1 a p gate=G1\nT T3 0 p gate=G2\nT T4 n 0 gate=G1\nT T2 n a gate=G2\n\
         L Ld p q 1000 ic={id}\nR Rd q n 5\n.probe vd = v(p,n)\n{}{}",
        pulse("G1", al, 140.0), pulse("G2", al + 180.0, 140.0)
    );
    let (c, rows) = run(&net, 60e-3);
    let on = flips(&c, &rows, "T1").iter().find(|f| f.1).unwrap().0;
    // 四只都导通、又都没有电阻时，T3 和 T2 各分多少电流不唯一，看后关断的那只
    let off = ["T3", "T2"].map(|n| flips(&c, &rows, n).iter().find(|f| !f.1 && f.0 > on).unwrap().0);
    let off = off[0].max(off[1]);
    let a = al.to_radians();
    near(on, at(al), 1e-12, "firing");
    let u = (a.cos() - 2.0 * W * ls * id / vm).acos() - a;
    near((off - on) * W, u, 2e-4 * u, "overlap");
    let vd = 2.0 * vm / PI * a.cos() - 2.0 * W * ls * id / PI;
    near(mean(&rows, k(&c, "vd"), 20e-3, 60e-3), vd, 1e-3 * vd, "mean voltage");
}

fn six_pulse(al: f64, second: bool, src: &str, ron: &str, load: &str) -> String {
    let mut s = String::new();
    for (n, ph) in [("a", 0), ("b", -120), ("c", 120)] {
        s += &if src.is_empty() { format!("V V{n} {n} 0 0 amp=100 f=50 ph={ph}\n") } else { format!("V V{n} {n}s 0 0 amp=100 f=50 ph={ph}\nL L{n} {n}s {n} {src}\n") };
    }
    // T1 的自然换流点在 A 相 30°，之后每 60° 触发下一只；second：同时补发前一只
    for (i, (a, b)) in [("a", "p"), ("n", "c"), ("b", "p"), ("n", "a"), ("c", "p"), ("n", "b")].iter().enumerate() {
        let on = 30.0 + al + 60.0 * i as f64;
        s += &format!("T T{} {a} {b} gate=G{} ron={ron}\n", i + 1, i + 1);
        s += &pulse(&format!("G{}", i + 1), on, if second { 70.0 } else { 5.0 });
    }
    s + load + "\n.probe vd = v(p,n)\n"
}

/// 三相全控桥：平均电压 (3√3Vm/π)·cos α − (3ωLs/π)·Id；α > 90° 时为负（逆变）
#[test]
fn six_pulse_bridge_mean_voltage() {
    // 负载 Vd = R·Id − E；L/R = 0.1 s，跑 1 s 已稳
    let (r, e) = (10.0, 200.0);
    let load = format!("L Ld p q 1\nR Rd q m {r}\nV Ve n m {e}");
    for (al, src, ron) in [(30.0, "", "1m"), (30.0, "", "0"), (75.0, "1m", "0"), (150.0, "1m", "0"), (0.0, "", "0")] {
        let net = six_pulse(al, true, src, ron, &load);
        let (c, rows) = run(&net, 1.0);
        let ls = if src.is_empty() { 0.0 } else { 1e-3 };
        let (v0, x) = (300.0 * 3f64.sqrt() / PI * f64::to_radians(al).cos(), 3.0 * W * ls / PI);
        let want = r * (v0 + e) / (r + x) - e;
        near(mean(&rows, k(&c, "vd"), 0.96, 0.98), want, 0.1, &format!("alpha={al} src={src} ron={ron}"));
    }
}

/// 三相桥只发单个窄脉冲：上下两只从来不同时有触发，电流建立不起来（悬空时的漏电不算导通）
#[test]
fn six_pulse_bridge_does_not_start_with_single_pulses() {
    for (second, want) in [(false, false), (true, true)] {
        let (c, rows) = run(&six_pulse(30.0, second, "1m", "0", "L Ld p q 10m\nR Rd q n 10"), 60e-3);
        let i = k(&c, "i(Ld)");
        let peak = rows.iter().fold(0.0f64, |a, r| a.max(r.vals[i]));
        assert_eq!(peak > 1.0, want, "{peak}");
    }
}

/// 稳态打靶：阻感负载的两脉冲桥
#[test]
fn steady_state() {
    let net = format!(
        "V Vs s 0 0 amp=325 f=50\nL Ls s a 1m\nT T1 a p gate=G1\nT T3 0 p gate=G2\nT T4 n 0 gate=G1\nT T2 n a gate=G2\n\
         L Ld p q 0.1\nR Rd q n 5\n.probe vd = v(p,n)\n{}{}",
        pulse("G1", 45.0, 10.0), pulse("G2", 225.0, 10.0)
    );
    let c = Circuit::parse(&net).unwrap();
    let mut s = Sim::new(&c, 20e-6).unwrap();
    let r = s.pss(20e-3, 3, 1e-9).unwrap();
    assert!(r.converged, "{:?}", r.history);
    s.rec = Some(vec![]);
    let t0 = s.s.t;
    s.run_until(t0 + 20e-3).unwrap();
    let rows = s.rec.take().unwrap();
    let (vd, id) = (mean(&rows, k(&c, "vd"), t0, t0 + 20e-3), mean(&rows, k(&c, "i(Ld)"), t0, t0 + 20e-3));
    near(vd, 5.0 * id, 1e-3 * vd, "Vd = R*Id");
    // 换流压降用换流那一刻的电流，直流纹波使平均值公式差一点
    let ideal = 650.0 / PI * 45f64.to_radians().cos() / (1.0 + 2.0 * W * 1e-3 / PI / 5.0);
    near(vd, ideal, 0.01 * ideal, "mean voltage");
}
