// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 排查用：把某个开关组合的状态矩阵 A、探针矩阵 P、e^{A h}（Ohmseek 自己的 expm）导成 JSON，给 scipy 对照。
//!
//!     dump_mode <网表> <开关名,开关名,…> <h> <out.json>
//!
//! 开关名按 Circuit::describe_bits 的写法（S1.ch、D1 …），逗号分隔，空串 = 全关。

use ohmseek::circuit::Circuit;
use ohmseek::dmat::expm;
use ohmseek::{lang, tr};

fn main() {
    let mut a = lang::init(std::env::args().skip(1)).unwrap_or_default();
    a.insert(0, String::new());
    if a.len() < 5 {
        eprintln!("{}", tr!("用法：dump_mode <网表> <开关,…> <h> <out.json>", "usage: dump_mode <netlist> <switch,...> <h> <out.json>"));
        std::process::exit(2);
    }
    let text = std::fs::read_to_string(&a[1]).expect("cannot read the netlist");
    let c = Circuit::parse(&text).expect("netlist error");
    let mut bits = 0u64;
    for nm in a[2].split(',').filter(|s| !s.is_empty()) {
        let i = c.switches.iter().position(|s| s.name == nm).unwrap_or_else(|| panic!("no switch {nm}"));
        bits |= 1 << i;
    }
    let h: f64 = a[3].parse().expect("h");
    let m = c.mode(bits).expect("mode");
    let e = expm(&m.a, h);
    let mat = |d: &ohmseek::dmat::DMat| {
        let rows: Vec<String> = (0..d.r)
            .map(|i| format!("[{}]", (0..d.c).map(|j| format!("{:e}", d.at(i, j))).collect::<Vec<_>>().join(",")))
            .collect();
        format!("[{}]", rows.join(","))
    };
    let names: Vec<String> = c.probes.iter().map(|p| format!("\"{}\"", p.name)).collect();
    let x0: Vec<String> = c.x0.iter().map(|v| format!("{v:e}")).collect();
    let js = format!(
        "{{\"bits\":{bits},\"h\":{h:e},\"A\":{},\"P\":{},\"E\":{},\"probes\":[{}],\"x0\":[{}]}}",
        mat(&m.a), mat(&m.p), mat(&e), names.join(","), x0.join(",")
    );
    std::fs::write(&a[4], js).expect("cannot write the output");
}
