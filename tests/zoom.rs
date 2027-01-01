// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 器件级放大（--zoom）和 `ohmseek spice`、`ohmseek model`：放大算出的开关能量，要和从头到尾都用器件模型跑的一样。

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

/// 半桥带电感，两侧都是电压源：Q2 先续流，2 µs 时 Q1 硬开通，5 µs 时关断
const IDEAL: &str = "V Vin vin 0 400
V Vo vo 0 200
GATE HS period=20u on=2u off=5u
GATE LS period=20u on=5.1u off=1.9u
M Q1 vin sw gate=HS model=DEMO650 von=12 rg=10 ld=4n
M Q2 sw 0 gate=LS model=DEMO650 von=12 rg=10 ld=4n
L L1 sw vo 200u
.ic i(L1)=9
";
/// 同一个电路，全程用器件模型
const FULL: &str = "* full device-level run
Vin vin 0 400
Vo vo 0 200
L1 sw vo 200u ic=9
La vin a1 4n
Va1 a1 a 0
X1 a g1 sw DEMO650
V1 p1 sw PULSE(0 12 2u 2n 2n 2.998u 1)
R1 p1 g1 10
Lb sw b1 4n
Vb1 b1 b 0
X2 b g2 0 DEMO650
V2 p2 0 PWL(0 12 1.9u 12 1.902u 0 5.1u 0 5.102u 12)
R2 p2 g2 10
.tran 1n 5.6u uic
.end
";

fn dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("zoom_{name}"));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn lib() -> String {
    format!(".lib {}\n", Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/models/demo.lib").to_str().unwrap().replace('\\', "/"))
}

fn run(d: &Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_ohmseek")).current_dir(d).args(args).args(["--lang", "en"]).output().unwrap()
}

fn ok(d: &Path, args: &[&str]) -> String {
    let o = run(d, args);
    assert!(o.status.success(), "{args:?}: {}", String::from_utf8_lossy(&o.stderr));
    String::from_utf8(o.stdout).unwrap()
}

fn fails(d: &Path, args: &[&str]) -> String {
    let o = run(d, args);
    assert!(!o.status.success(), "{args:?}");
    String::from_utf8(o.stderr).unwrap()
}

fn table(p: &Path) -> (Vec<String>, Vec<Vec<f64>>) {
    let s = std::fs::read_to_string(p).unwrap();
    let mut l = s.lines();
    (l.next().unwrap().split(',').map(String::from).collect(), l.map(|r| r.split(',').map(|x| x.parse().unwrap()).collect()).collect())
}

/// meta 里一次开关的各管能量 / J
fn energy(meta: &str, dev: &str, ev: &str, of: &str) -> f64 {
    let s = &meta[meta.find(&format!("\"device\":\"{dev}\",\"event\":\"{ev}\"")).unwrap()..];
    let s = &s[s.find("\"energy_j\":{").unwrap()..];
    let k = format!("\"{of}\":");
    let s = &s[s.find(&k).unwrap() + k.len()..];
    s[..s.find([',', '}']).unwrap()].parse().unwrap()
}

#[test]
fn zoom_agrees_with_a_full_device_level_run() {
    let d = dir("full");
    std::fs::write(d.join("a.cir"), lib() + IDEAL).unwrap();
    std::fs::write(d.join("b.cir"), FULL.replacen('\n', &format!("\n{}", lib()), 1)).unwrap();
    ok(&d, &["a.cir", "--tend", "8u", "--zoom", "Q1", "--out", "a.csv", "--html", "a.html"]);
    ok(&d, &["spice", "b.cir", "--out", "b.csv", "--save", "v(a) v(b) v(sw) i(va1) i(vb1)"]);
    let meta = std::fs::read_to_string(d.join("a.meta.json")).unwrap();
    let (_, r) = table(&d.join("b.csv"));
    // 和放大同一个口径：门极动作前 20 ns 到后 400 ns，漏源电压高于母线 2 % 的部分
    let full = |te: f64, q: usize| -> f64 {
        let p = |x: &[f64]| {
            let (v, i) = if q == 1 { (x[1] - x[3], x[4]) } else { (x[2], x[5]) };
            if v > 8.0 { v * i } else { 0.0 }
        };
        r.windows(2).filter(|w| w[0][0] >= te - 20e-9 && w[1][0] <= te + 400e-9).map(|w| 0.5 * (p(&w[0]) + p(&w[1])) * (w[1][0] - w[0][0])).sum()
    };
    for (ev, te) in [("on", 2e-6), ("off", 5e-6)] {
        for (q, n) in [(1, "Q1"), (2, "Q2")] {
            let (z, f) = (energy(&meta, "Q1", ev, n), full(te, q));
            eprintln!("Q1 {ev} {n}: zoom {:.3} uJ, full {:.3} uJ", z * 1e6, f * 1e6);
            assert!((z - f).abs() < 0.03 * f.abs() + 0.05e-6, "Q1 {ev} {n}: {z:e} {f:e}");
        }
    }
    // 放大的波形表：Q1 开通前扛 400 V，开通后压降很小；网页里带着两次放大
    let (h, z) = table(&d.join("a.zoom.Q1.on.csv"));
    let k = h.iter().position(|x| x == "v(Q1.ds)").unwrap();
    assert!((z[0][k] - 400.0).abs() < 5.0 && z[z.len() - 1][k].abs() < 1.0, "{} {}", z[0][k], z[z.len() - 1][k]);
    let page = std::fs::read_to_string(d.join("a.html")).unwrap();
    assert!(page.contains("zoom:[{title:[\"Q1 开通 ") && page.contains("Q1 off "));
}

#[test]
fn zoom_says_what_is_wrong() {
    let d = dir("err");
    std::fs::write(d.join("a.cir"), lib() + IDEAL).unwrap();
    std::fs::write(d.join("plain.cir"), IDEAL.replace("model=DEMO650 von=12 rg=10 ld=4n", "ron=50m vf=0.8 rd=20m coss=100p")).unwrap();
    std::fs::write(d.join("name.cir"), lib() + &IDEAL.replace("DEMO650", "NOSUCH")).unwrap();
    std::fs::write(d.join("nolib.cir"), ".lib nothere.lib\n".to_string() + IDEAL).unwrap();
    let has = |args: &[&str], word: &str| {
        let e = fails(&d, args);
        assert!(e.to_lowercase().contains(&word.to_lowercase()), "{args:?}: {e}");
    };
    has(&["plain.cir", "--tend", "8u", "--zoom"], ".lib FILE");
    has(&["a.cir", "--tend", "8u", "--zoom", "Q9"], "Q1 Q2");
    has(&["a.cir", "--tend", "8u", "--zoom", "--keep", "i(L1)"], "--keep");
    has(&["name.cir", "--tend", "8u"], "NOSUCH");
    has(&["nolib.cir", "--tend", "8u"], "nothere.lib");
}

#[test]
fn model_lists_and_measures() {
    let d = dir("model");
    std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/models/demo.lib"), d.join("m.lib")).unwrap();
    let l = ok(&d, &["model", "m.lib"]).to_lowercase();
    assert!(l.contains("demo650") && l.contains("demo100"), "{l}");
    let j = ok(&d, &["model", "m.lib", "DEMO650", "von=12"]);
    let ron: f64 = j[j.find("\"ron\":").unwrap() + 6..].split(',').next().unwrap().parse().unwrap();
    assert!((ron - 0.0432).abs() < 0.001, "{j}");
    assert!(fails(&d, &["model", "m.lib", "DEMO650"]).contains("von"));
}
