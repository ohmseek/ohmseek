// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 会饱和的电感（`L … sat=`）：换段时刻、电流、磁链都和手算公式比

use ohmseek::circuit::Circuit;
use ohmseek::sim::{Row, Sim};
use std::f64::consts::PI;

fn run(net: &str, hmax: f64, tend: f64) -> (Circuit, Vec<Row>, Sim<'static>) {
    let c: &'static Circuit = Box::leak(Box::new(Circuit::parse(net).unwrap()));
    let mut s = Sim::new(c, hmax).unwrap();
    s.rec = Some(vec![]);
    s.run_until(tend).unwrap_or_else(|e| panic!("{e}\n{net}"));
    let rows = s.rec.take().unwrap();
    (Circuit::parse(net).unwrap(), rows, s)
}

fn k(c: &Circuit, n: &str) -> usize {
    c.probe_index(n).unwrap_or_else(|| panic!("{n}"))
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b}");
}

/// 直流电压加在电感上：磁链线性上升，电流是三段折线，正负对称
#[test]
fn ramp_through_two_knees() {
    for sg in [1.0, -1.0] {
        let net = format!("V V1 a 0 {}\nL L1 a 0 100u sat=5:20u,8:5u\n", 10.0 * sg);
        let (c, rows, s) = run(&net, 7e-6, 100e-6);
        let (i, f) = (k(&c, "i(L1)"), k(&c, "flux(L1)"));
        // 拐点的磁链：500 µV·s、560 µV·s，对应 50 µs、56 µs
        for r in &rows {
            let want = if r.t <= 50e-6 { r.t / 10e-6 } else if r.t <= 56e-6 { 5.0 + (r.t - 50e-6) * 10.0 / 20e-6 } else { 8.0 + (r.t - 56e-6) * 10.0 / 5e-6 };
            near(r.vals[i] * sg, want, 1e-8, "i");
            near(r.vals[f] * sg, 10.0 * r.t, 1e-15, "flux");
        }
        let ev: Vec<f64> = rows.iter().filter(|r| r.kind == 2).map(|r| r.t).collect();
        assert_eq!(ev.len(), 2);
        near(ev[0], 50e-6, 2e-15, "knee 1");
        near(ev[1], 56e-6, 2e-15, "knee 2");
        assert_eq!(s.stats.diode_events, 2);
    }
}

/// 正弦电压 + 直流偏磁：磁链无漂移，几百个周期后电流峰值不变（没有电阻，磁链就是电压的积分）
#[test]
fn sine_drive_does_not_drift() {
    // λ = (V/ω)(1 − cos ωt)，峰值 2V/ω，恒为正
    let (v, w) = (100.0, 2.0 * PI * 50e3);
    let pk = 2.0 * v / w; // 636.6 µV·s
    let (c, rows, s) = run(&format!("V V1 a 0 0 amp={v} f=50k\nL L1 a 0 100u sat=5:10u\n"), 0.5e-6, 10e-3);
    let i = k(&c, "i(L1)");
    assert!(pk > 600e-6);
    for r in &rows {
        let f = v / w * (1.0 - (w * r.t).cos());
        near(r.vals[i], if f <= 500e-6 { f / 100e-6 } else { 5.0 + (f - 500e-6) / 10e-6 }, 1e-6, "i");
    }
    assert_eq!(s.stats.diode_events, 1000); // 500 个周期，每周期进出各一次
}

/// 初值写在饱和区：ic= 和 .ic 都按曲线换算；RL 放电一直到 0，能量对得上
#[test]
fn initial_current_in_saturation_and_energy() {
    for ic in ["ic=8", ""] {
        let extra = if ic.is_empty() { ".ic i(L1)=8\n" } else { "" };
        let c = Circuit::parse(&format!("L L1 a 0 100u sat=5:20u {ic}\nR R1 a 0 1\n{extra}")).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        let (i, f) = (k(&c, "i(L1)"), k(&c, "flux(L1)"));
        near(s.probe_val(i), 8.0, 1e-12, "i(0)");
        near(s.probe_val(f), 560e-6, 1e-15, "flux(0)");
        s.energy_start().unwrap();
        s.run_until(50e-6).unwrap();
        // 先按 20 µs 的时间常数从 8 A 降到 5 A，再按 100 µs
        let t1 = 20e-6 * (8.0f64 / 5.0).ln();
        near(s.probe_val(i), 5.0 * (-(50e-6 - t1) / 100e-6).exp(), 1e-9, "i");
        let r = s.energy_stop().unwrap();
        let w0 = 0.5 * 100e-6 * 25.0 + 0.5 * 20e-6 * (64.0 - 25.0);
        near(r.stored[0].1, w0, 1e-15, "stored");
        assert!(r.balance.abs() < 1e-9 * w0, "{r:?}");
    }
}

/// 和漏感串联、中间节点没有电容：两只电感电流相等（代数约束），饱和前后都要成立
#[test]
fn in_series_with_a_linear_inductor() {
    let (c, rows, s) = run("V V1 a 0 10\nL Lr a b 10u\nL L1 b 0 90u sat=5:10u\n", 3e-6, 100e-6);
    let (i, j) = (k(&c, "i(L1)"), k(&c, "i(Lr)"));
    for r in &rows {
        let want = if r.t <= 50e-6 { r.t / 10e-6 } else { 5.0 + (r.t - 50e-6) / 2e-6 };
        near(r.vals[i], want, 1e-7, "i(L1)");
        near(r.vals[j], want, 1e-7, "i(Lr)");
    }
    assert_eq!(s.stats.inductor_cuts, 0);
}

/// 反激：励磁电感在每个周期里进出饱和，副边二极管接手；稳态能收敛，伏秒平衡
#[test]
fn flyback_steady_state() {
    let net = "V Vin p 0 48\nL Lm p sw 50u sat=6:10u\nK T 4:1 p sw 0 s\nM Q sw 0 gate=G ron=10m vf=0.7 rd=5m\nD D1 s vo vf=0.5 ron=5m\n\
               C Co vo 0 200u ic=12\nR Ro vo 0 2.0\nGATE G period=10u on=0 off=5.6u\n.period 10u\n";
    let c = Circuit::parse(net).unwrap();
    let mut s = Sim::new(&c, 0.1e-6).unwrap();
    let r = s.pss(10e-6, 50, 1e-9).unwrap();
    assert!(r.converged, "{:?}", r.history);
    s.rec = Some(vec![]);
    let t0 = s.s.t;
    s.run_until(t0 + 10e-6).unwrap();
    let rows = s.rec.take().unwrap();
    let (i, f) = (k(&c, "i(Lm)"), k(&c, "flux(Lm)"));
    let pk = rows.iter().fold(0.0f64, |a, r| a.max(r.vals[i]));
    assert!(pk > 6.5, "没有进饱和：{pk}");
    let (a, b) = (rows.first().unwrap().vals[f], rows.last().unwrap().vals[f]);
    near(a, b, 1e-8 * pk * 50e-6, "volt-seconds");
    for r in &rows {
        let im = r.vals[i];
        let want = if im <= 6.0 { 50e-6 * im } else { 300e-6 + 10e-6 * (im - 6.0) };
        near(r.vals[f], want, 1e-12, "curve");
    }
}

/// 理想开关切断饱和电感：电流清零、报一次，丢掉的能量 = 曲线下的储能
#[test]
fn cut_in_saturation_discards_the_stored_energy() {
    let (c, rows, s) = run("V V1 a 0 10\nL L1 a b 100u sat=5:20u\nS S1 b 0 gate=G\nGATE G period=1 on=0 off=55u\n", 1e-6, 70e-6);
    let i = rows.last().unwrap().vals[k(&c, "i(L1)")];
    near(i, 0.0, 1e-9, "i");
    let w = 0.5 * 100e-6 * 25.0 + 0.5 * 20e-6 * (7.5 * 7.5 - 25.0);
    near(s.stats.inductor_cut_j, w, 1e-9 * w, "energy");
    assert_eq!(s.stats.inductor_cuts, 1);
}

#[test]
fn mistakes_are_reported() {
    for (sat, msg) in [("5", "CURRENT:INDUCTANCE"), ("5:10u,4:5u", "increasing"), ("0:10u", "positive"), ("5:0", "positive")] {
        let e = Circuit::parse(&format!("V V1 a 0 1\nL L1 a 0 100u sat={sat}\n")).err().unwrap();
        assert!(e.contains(msg) || !e.is_ascii(), "{sat}: {e}");
    }
}
