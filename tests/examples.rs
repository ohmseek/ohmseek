// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! examples/ 里每个例子都真跑一遍，结果和手算公式比对；命令要和网表开头写的一致，电路图布局不能有对不上的地方。

use std::path::Path;
use std::process::Command;

/// （例子，参数，信号，avg / max / pp，手算值，允许相对误差）
const CASES: &[(&str, &str, &str, &str, f64, f64)] = &[
    ("dcdc/boost", "--pss --record 3", "Vo", "avg", 23.44, 0.01), // Vin/(1-D) - Vf
    ("dcdc/boost", "--pss --record 3", "iL", "pp", 1.3636363636363638, 0.02), // Vin*D*T/L
    ("dcdc/buck_boost", "--pss --record 3", "Vo", "avg", -11.46, 0.01), // -(Vin*D/(1-D) - Vf)
    ("dcdc/cuk", "--pss --record 3", "Vo", "avg", -17.42, 0.01), // -(Vin*D/(1-D) - Vf)
    ("dcdc/cuk", "--pss --record 3", "VC1", "avg", 29.42, 0.01), // Vin - Vo
    ("dcdc/sepic", "--pss --record 3", "Vo", "avg", 11.46, 0.01), // Vin*D/(1-D) - Vf
    ("dcdc/sepic", "--pss --record 3", "VC1", "avg", 12.0, 0.01), // Vin
    ("dcdc/flyback", "--pss --record 3", "Vo", "avg", 11.41, 0.01), // Vin/n*D/(1-D) - Vf
    ("dcdc/flyback", "--pss --record 3", "Vds", "max", 95.84, 0.015), // Vin + n*(Vo+Vf)
    ("dcdc/forward", "--pss --record 3", "Vo", "avg", 12.257222222222225, 0.01), // D*Vin*Ns/Np - Vf
    ("dcdc/forward", "--pss --record 3", "Vds", "max", 96.5, 0.01), // 2*Vin + Vf
    ("dcdc/watkins_johnson", "--pss --record 3", "Vo", "avg", 11.705, 0.01), // Vin - (Vin+Vf)*(1-D)/D
    ("dcdc/multiphase_buck", "--pss --record 3", "Vo", "avg", 1.7605, 0.01), // D*Vin - drops
    ("dcdc/multiphase_buck", "--pss --record 3", "iSum", "pp", 6.545454545454546, 0.03), // Vo*(1-4*D)*T/L
    ("dcdc/three_level_buck", "--pss --record 3", "Vo", "avg", 159.6, 0.005), // D*Vin
    ("dcdc/three_level_buck", "--pss --record 3", "Vcf", "avg", 200.0, 0.01), // Vin/2
    ("dcdc/series_capacitor_buck", "--pss --record 3", "Vo", "avg", 4.75, 0.015), // D*Vin/2 - drops
    ("dcdc/series_capacitor_buck", "--pss --record 3", "Vcs", "avg", 24.0, 0.01), // Vin/2
    ("dcdc/slr_half_bridge", "--pss --record 3", "Io", "avg", 7.68, 0.03), // n*8*Cr*(Vg/2)*fs
    ("dcdc/slr_full_bridge", "--pss --record 3", "Io", "avg", 12.8, 0.03), // n*8*Cr*Vg*fs
    ("dcdc/dual_active_bridge", "--pss --record 3", "Io", "avg", 20.833333333333332, 0.02), // n*Vin*phi*(1-phi)/(2*fs*Lk)
    ("dcdc/phase_shifted_full_bridge", "--pss --record 3", "Vo", "avg", 47.25111111111111, 0.015), // (D - duty loss)*Vin/n - Vf
    ("rectifier/single_phase_bridge", "--tend 1 --from 0.96", "Vo", "avg", 205.2733133580032, 0.005), // 2*sqrt(2)/pi*Vrms - 2*Vf
    ("rectifier/three_phase_bridge", "--tend 0.2 --from 0.16", "Idc", "avg", 26.70263022976063, 0.005), // (3*sqrt(2)/pi*VLL - 2*Vf)/(R + 3*w*Ls/pi)
    ("inverter/h_bridge_square_wave", "--pss --record 2", "iL", "max", 9.118639335898042, 0.005), // V/R*tanh(T/(4*tau))
];

/// CSV 里两列：（t_s，name）
fn column(p: &Path, name: &str) -> Vec<(f64, f64)> {
    let s = std::fs::read_to_string(p).unwrap();
    let mut l = s.lines();
    let k = l.next().unwrap().split(',').position(|h| h == name).unwrap_or_else(|| panic!("{name}"));
    l.map(|r| {
        let v: Vec<&str> = r.split(',').collect();
        (v[0].parse().unwrap(), v[k].parse().unwrap())
    })
    .collect()
}

fn measure(v: &[(f64, f64)], how: &str) -> f64 {
    let max = v.iter().fold(f64::MIN, |m, x| m.max(x.1));
    let min = v.iter().fold(f64::MAX, |m, x| m.min(x.1));
    match how {
        "max" => max,
        "pp" => max - min,
        "avg" => v.windows(2).map(|w| 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0)).sum::<f64>() / (v[v.len() - 1].0 - v[0].0),
        _ => panic!("{how}"),
    }
}

#[test]
fn examples_match_hand_formulas() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let d = std::env::temp_dir().join(format!("ohmseek_examples_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    let mut bad = vec![];
    let mut last = "";
    for &(ex, args, sig, how, want, tol) in CASES {
        let base = ex.rsplit('/').next().unwrap();
        let csv = d.join(format!("{base}.csv"));
        if ex != last {
            last = ex;
            let cir = root.join(format!("examples/{ex}.cir"));
            let cmd = format!("ohmseek examples/{ex}.cir {args} --out {base}.csv --html {base}.html");
            assert!(std::fs::read_to_string(&cir).unwrap().contains(&cmd), "{ex}: 网表开头的命令 / command in the netlist header");
            // 布局和网表对得上：每条提示都会进电路图 JSON 的 warn
            let c = ohmseek::circuit::Circuit::parse(&std::fs::read_to_string(&cir).unwrap()).unwrap();
            let j = ohmseek::layout::drawing(&c, Some(&std::fs::read_to_string(cir.with_extension("layout")).unwrap())).unwrap();
            assert!(j.contains("\"warn\":[]"), "{ex}: {}", &j[j.find("\"warn\"").unwrap_or(0)..]);
            let o = Command::new(env!("CARGO_BIN_EXE_ohmseek")).current_dir(root).args([format!("examples/{ex}.cir")]).args(args.split_whitespace())
                .args(["--out", csv.to_str().unwrap()]).output().unwrap();
            assert!(o.status.success(), "{ex}: {}", String::from_utf8_lossy(&o.stderr));
        }
        let got = measure(&column(&csv, sig), how);
        if (got / want - 1.0).abs() > tol {
            bad.push(format!("{ex} {sig} {how}: {got}, 手算 / by hand {want}"));
        }
    }
    let _ = std::fs::remove_dir_all(&d);
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
