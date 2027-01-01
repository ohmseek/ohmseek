// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! AGENTS.md 里给 AI 照抄的例子要真能跑：网表、C 控制代码从文档里取出来，用文档里的命令跑一遍，核对结果。

use std::path::Path;
use std::process::Command;

const DOC: &str = include_str!("../AGENTS.md");

/// 文档里第一个 ```tag 代码块（必须正好一个）
fn block(tag: &str) -> String {
    let doc = DOC.replace("\r\n", "\n");
    let open = format!("\n```{tag}\n");
    assert_eq!(doc.matches(&open).count(), 1, "{tag}");
    let s = &doc[doc.find(&open).unwrap() + open.len()..];
    s[..s.find("\n```").unwrap() + 1].to_string()
}

/// 文档里以 `head` 开头的那条命令，去掉程序名
fn command(head: &str) -> Vec<String> {
    let l: Vec<&str> = DOC.lines().filter(|l| l.starts_with(head)).collect();
    assert_eq!(l.len(), 1, "{head}: {l:?}");
    l[0].split_whitespace().skip(1).map(String::from).collect()
}

fn run(exe: &str, args: &[String], cwd: &Path) {
    let o = Command::new(exe).args(args).current_dir(cwd).output().unwrap();
    assert!(o.status.success(), "{args:?}: {}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr));
}

/// CSV 里两列：（t_s，name）
fn column(p: &Path, name: &str) -> Vec<(f64, f64)> {
    let s = std::fs::read_to_string(p).unwrap();
    let mut l = s.lines();
    let k = l.next().unwrap().split(',').position(|h| h == name).unwrap();
    l.map(|r| {
        let v: Vec<&str> = r.split(',').collect();
        (v[0].parse().unwrap(), v[k].parse().unwrap())
    })
    .collect()
}

#[test]
fn examples_in_agents_md_run() {
    let d = std::env::temp_dir().join(format!("ohmseek_agents_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();

    // 开环 Buck：两条命令都跑；稳态输出按时间加权平均约 4.8 V
    std::fs::write(d.join("my.cir"), block("netlist")).unwrap();
    run(env!("CARGO_BIN_EXE_ohmseek"), &command("ohmseek my.cir --tend"), &d);
    run(env!("CARGO_BIN_EXE_ohmseek"), &command("ohmseek my.cir --pss"), &d);
    let v = column(&d.join("my.csv"), "Vo");
    let (a, t) = v.windows(2).fold((0.0, 0.0), |(a, t), w| (a + 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0), t + w[1].0 - w[0].0));
    assert!((a / t - 4.75).abs() < 0.1, "Vo {}", a / t);
    assert!(std::fs::read_to_string(d.join("my.meta.json")).unwrap().contains("\"converged\":true"));
    // 网页给人看：照文档默认的命令跑不该出
    assert!(!d.join("my.html").exists());

    // C 控制的 Buck：稳到 5 V，电流到 2 A，起机不过冲太多
    std::fs::write(d.join("buck_c.cir"), block("netlist-ctl")).unwrap();
    std::fs::write(d.join("buck_c.c"), block("c")).unwrap();
    run(env!("CARGO_BIN_EXE_ohmseek"), &command("ohmseek buck_c.cir"), &d);
    let (vo, il) = (column(&d.join("buck_c.csv"), "Vo"), column(&d.join("buck_c.csv"), "iL"));
    let (ve, ie) = (vo.last().unwrap().1, il.last().unwrap().1);
    assert!((ve - 5.0).abs() < 0.05 && (ie - 2.0).abs() < 0.1, "Vo {ve} iL {ie}");
    let peak = vo.iter().fold(0.0f64, |m, x| m.max(x.1));
    assert!(peak < 6.0, "峰值 {peak}");
    let _ = std::fs::remove_dir_all(&d);
}
