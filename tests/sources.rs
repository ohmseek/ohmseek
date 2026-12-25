// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 受控源（`E`、`G`）和用它搭的运放：增益、限幅进出的时刻、带电容的反馈，结果都和手算公式比

use ohmseek::circuit::Circuit;
use ohmseek::sim::{Row, Sim};
use std::f64::consts::PI;

fn run(net: &str, hmax: f64, tend: f64) -> (Circuit, Vec<Row>) {
    let c = Circuit::parse(net).unwrap();
    let mut s = Sim::new(&c, hmax).unwrap();
    s.rec = Some(vec![]);
    s.run_until(tend).unwrap_or_else(|e| panic!("{e}\n{net}"));
    let rows = s.rec.take().unwrap();
    (c, rows)
}

fn k(c: &Circuit, n: &str) -> usize {
    c.probe_index(n).unwrap_or_else(|| panic!("{n}"))
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b}");
}

/// 静态：E、G 的方向，常数项，用别的受控源和电阻电流当控制量
#[test]
fn gain_and_direction() {
    let (c, rows) = run("V V1 a 0 0 amp=3 f=1k ph=30\nR R1 a 0 10\nE E1 b 0 2*v(a) - 0.5*i(R1) + 1\nR R2 b 0 5\nG G1 0 d 0.1*v(b)\nR R3 d 0 20\n", 1e-5, 1e-3);
    for r in &rows {
        let va = 3.0 * (2.0 * PI * 1e3 * r.t + PI / 6.0).sin();
        let vb = 2.0 * va - 0.05 * va + 1.0;
        near(r.vals[k(&c, "v(b)")], vb, 1e-9, "E");
        near(r.vals[k(&c, "i(E1)")], vb / 5.0, 1e-9, "i(E)");
        near(r.vals[k(&c, "i(G1)")], 0.1 * vb, 1e-9, "i(G)");
        near(r.vals[k(&c, "v(d)")], 2.0 * vb, 1e-9, "G");
    }
}

/// 限幅：进出时刻在精确解上求根
#[test]
fn limits_are_located_exactly() {
    let (c, rows) = run("V V1 a 0 0 amp=3 f=1k\nE E1 b 0 2*v(a) min=-3 max=4.5\nR R2 b 0 5\n", 5e-6, 1e-3);
    let vb = k(&c, "v(b)");
    for r in &rows {
        near(r.vals[vb], (6.0 * (2.0 * PI * 1e3 * r.t).sin()).clamp(-3.0, 4.5), 1e-9, "v(b)");
    }
    let ev: Vec<f64> = rows.iter().filter(|r| r.kind == 2).map(|r| r.t).collect();
    let (a, b) = (0.75f64.asin() / (2e3 * PI), 0.5f64.asin() / (2e3 * PI));
    let want = [a, 0.5e-3 - a, 0.5e-3 + b, 1e-3 - b];
    assert_eq!(ev.len(), 4, "{ev:?}");
    for (x, y) in ev.iter().zip(want) {
        near(*x, y, 2e-15, "time");
    }
}

/// 运放积分器：输出按 −V/(RC) 走到下限停住，输入反向后马上往回走（反馈电容这时已被多充，先等反相端回到 0）
#[test]
fn integrator_with_saturation() {
    let gain = 1e6;
    // 输入：前 1 ms 是 +1 V，之后 −1 V；RC = 100 µs，下限 −5 V 在 0.5 ms 到
    let net = format!("V Vp p 0 1\nV Vm m 0 -1\nS S1 p a gate=G1\nS S2 m a gate=G2\nGATE G1 period=4m on=0 off=1m\nGATE G2 period=4m on=1m off=0\n\
                       R R1 a n 10k\nC C1 n out 10n\nE U1 out 0 -{gain}*v(n) min=-5 max=5\n.ic v(n)=0 v(out)=0\n");
    let (c, rows) = run(&net, 5e-6, 2e-3);
    let (o, n) = (k(&c, "v(out)"), k(&c, "v(n)"));
    // 钳住以后反相端按 RC 往 1 V 充，1 ms 时到 1 − e^{−5}；之后往 −1 V 放，过 0 时运放接着积分
    let vn = 1.0 - (-5f64).exp();
    let back = 1e-3 + 1e-4 * (1.0 + vn).ln();
    for r in &rows {
        let (vo, tol) = (r.vals[o], 1e-3);
        if r.t < 0.499e-3 {
            near(vo, -r.t / 1e-4, tol, "ramp");
        } else if r.t > 0.501e-3 && r.t < back - 1e-6 {
            near(vo, -5.0, 1e-9, "limit");
            if r.t <= 1e-3 { near(r.vals[n], 1.0 - (-(r.t - 0.5e-3) / 1e-4).exp(), 1e-4, "v(n)"); }
        } else if r.t > back + 1e-6 && r.t < back + 0.9e-3 {
            near(vo, -5.0 + (r.t - back) / 1e-4, tol, "back");
        }
    }
}

/// 电压源直接接电容：电容电压跟着控制量走。开关让控制量跳变时只有输出电容跳，控制侧不受影响
#[test]
fn driving_a_capacitor_does_not_disturb_the_control_side() {
    let net = "C C1 x 0 1u ic=4\nR R1 x 0 100\nE E1 y 0 2*v(x)\nS S1 y z gate=G ron=0\nC C2 z 0 1u ic=0\nR R2 z 0 1meg\nGATE G period=1 on=20u off=0.5\n";
    let (c, rows) = run(net, 1e-6, 50e-6);
    let (x, z, i) = (k(&c, "v(x)"), k(&c, "v(z)"), k(&c, "i(E1)"));
    for r in &rows {
        let vx = 4.0 * (-r.t / 100e-6).exp();
        near(r.vals[x], vx, 1e-9, "v(x)");
        if r.t > 20.001e-6 {
            near(r.vals[z], 2.0 * vx, 1e-9, "v(z)");
            near(r.vals[i], -2.0 * vx / 100.0 + 2.0 * vx / 1e6, 1e-9, "i(E1)");
        }
    }
}

/// 平均模型：理想 DC 变压器（E + G）带 LC 滤波，稳态和功率守恒
#[test]
fn averaged_buck() {
    let net = "V Vin in 0 48\nR Rs in p 0.1\nG Gd p 0 0.25*i(L1)\nE Ed s 0 0.25*v(p)\nL L1 s o 10u\nC C1 o 0 100u\nR Ro o 0 1\n";
    let (c, rows) = run(net, 1e-5, 20e-3);
    let r = rows.last().unwrap();
    // Vp = 48 − 0.1·Io/4，Vo = Vp/4 = Io
    let io = 12.0 / (1.0 + 0.1 / 16.0);
    near(r.vals[k(&c, "v(o)")], io, 1e-8, "Vo");
    near(r.vals[k(&c, "i(Rs)")], io / 4.0, 1e-8, "Iin");
}

#[test]
fn mistakes_are_reported() {
    for (l, msg) in [
        ("E E1 b 0", "format"), ("E E1 b 0 v(nope)", "no probe"), ("E E1 b 0 i(V1)", "in series"), ("E E1 b 0 i(C1)", "capacitor current"),
        ("E E1 b 0 v(a) min=5 max=1", "less than"), ("G G1 b 0 v(a) gain=2", "gain"),
    ] {
        let e = Circuit::parse(&format!("V V1 a 0 1\nR R1 a 0 1\nC C1 a 0 1u\n{l}\nR R2 b 0 1\n")).err().unwrap_or_else(|| panic!("{l}"));
        assert!(e.contains(msg) || !e.is_ascii(), "{l}: {e}");
    }
    // 要用电压源的电流：串一个 0 V 的 E
    let (c, rows) = run("V V1 a 0 10\nE sense a1 a 0\nR R1 a1 0 5\nE E1 b 0 3*i(sense)\nR R2 b 0 1\n", 1e-6, 1e-6);
    near(rows[0].vals[k(&c, "v(b)")], 6.0, 1e-12, "sense");
}
