// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! --stat 和从波形文件里算的一样；--max-csv 抽稀后尖峰还在；batch 的结果和单独跑的一样。

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

const BUCK: &str = "V Vin vin 0 12
GATE HS period=5u on=0.05u off=2.05u
GATE LS period=5u on=2.15u off=4.95u
M Q1 vin sw gate=HS ron=10m vf=0.7 rd=5m coss=500p
M Q2 sw 0 gate=LS ron=10m vf=0.7 rd=5m coss=500p
L L1 sw vo 10u
C Co vo 0 100u
R RL vo 0 2.5
.probe iL = i(L1)
.probe Vo = v(vo)
.period 5u
";

fn dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("stat_{name}"));
    std::fs::create_dir_all(&d).unwrap();
    std::fs::write(d.join("b.cir"), BUCK).unwrap();
    d
}

fn run(d: &Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_ohmseek")).current_dir(d).env("OHMSEEK_HOME", d.join("home")).args(args).args(["--lang", "en"]).output().unwrap()
}

fn ok(d: &Path, args: &[&str]) -> (String, String) {
    let o = run(d, args);
    let e = String::from_utf8(o.stderr).unwrap();
    assert!(o.status.success(), "{args:?}: {e}");
    (String::from_utf8(o.stdout).unwrap(), e)
}

/// 波形文件里 [a, b] 这一段的最小、最大、平均、有效值
fn from_csv(p: &Path, name: &str, a: f64, b: f64) -> [f64; 4] {
    let s = std::fs::read_to_string(p).unwrap();
    let k = s.lines().next().unwrap().split(',').position(|h| h == name).unwrap();
    let r: Vec<(f64, f64)> = s.lines().skip(1).map(|l| l.split(',').collect::<Vec<_>>()).map(|l| (l[0].parse().unwrap(), l[k].parse().unwrap())).filter(|r: &(f64, f64)| r.0 > a - 1e-13 && r.0 < b + 1e-13).collect();
    let (mut m, mut q) = (0.0, 0.0);
    for w in r.windows(2) {
        let (dt, x, y) = (w[1].0 - w[0].0, w[0].1, w[1].1);
        m += 0.5 * dt * (x + y);
        q += dt * (x * x + x * y + y * y) / 3.0;
    }
    let t = r.last().unwrap().0 - r[0].0;
    [r.iter().map(|r| r.1).fold(f64::MAX, f64::min), r.iter().map(|r| r.1).fold(f64::MIN, f64::max), m / t, (q / t).sqrt()]
}

/// 结果表里的一行：最小、最大、平均、有效值
fn row(line: &str) -> [f64; 4] {
    let v: Vec<f64> = line.rsplitn(9, ',').take(8).map(|x| x.parse().unwrap()).collect(); // 倒着：rms mean t_max max t_min min to from
    [v[5], v[3], v[1], v[0]]
}

fn near(a: [f64; 4], b: [f64; 4]) {
    assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-6 * y.abs().max(1.0)), "{a:?} {b:?}");
}

#[test]
fn same_numbers_as_the_waveform() {
    let d = dir("same");
    // 全程和中间一段；窗口开始正好不在开关动作上
    let args = ["b.cir", "--tend", "200u", "--stat", "iL Vo", "--stat", "iL v(sw)", "101u", "120.5u", "--out", "w.csv"];
    let (out, _) = ok(&d, &args);
    let l: Vec<&str> = out.lines().collect();
    assert!(l.len() == 5 && l[0] == "signal,from,to,min,t_min,max,t_max,mean,rms" && l[3].starts_with("iL,1.01"), "{out}");
    let w = d.join("w.csv");
    near(row(l[1]), from_csv(&w, "iL", 0.0, 200e-6));
    near(row(l[2]), from_csv(&w, "Vo", 0.0, 200e-6));
    near(row(l[3]), from_csv(&w, "iL", 101e-6, 120.5e-6));
    near(row(l[4]), from_csv(&w, "v(sw)", 101e-6, 120.5e-6));
    assert!(std::fs::read_to_string(d.join("w.meta.json")).unwrap().contains("\"stat\":[{\"signal\":\"iL\",\"from\":0"));

    // 不写波形，数一样
    let mut a = args.to_vec();
    *a.last_mut().unwrap() = "n.csv";
    a.push("--no-csv");
    assert_eq!(ok(&d, &a).0, out);
    assert!(!d.join("n.csv").exists() && d.join("n.meta.json").exists());

    // 稳态：平均约 4.75 V
    let (out, _) = ok(&d, &["b.cir", "--pss", "--record", "2", "--stat", "Vo iL", "--out", "p.csv"]);
    let l: Vec<&str> = out.lines().collect();
    assert!((row(l[1])[2] - 4.75).abs() < 0.1, "{out}");
    let s = std::fs::read_to_string(d.join("p.csv")).unwrap();
    assert!(s.lines().count() > 100);
    near(row(l[2]), from_csv(&d.join("p.csv"), "iL", 0.0, 1.0));

    for bad in [&["--no-csv"][..], &["--stat"], &["--stat", "nope"], &["--stat", "g(HS)"], &["--stat", "iL", "1u"], &["--stat", "iL", "5u", "1u"], &["--stat", "iL", "1u", "1"], &["--max-csv", "x"]] {
        let a: Vec<&str> = ["b.cir", "--tend", "20u", "--out", "x.csv"].iter().chain(bad).copied().collect();
        assert_eq!(run(&d, &a).status.code(), Some(2), "{bad:?}");
    }
}

#[test]
fn closed_loop_without_trace() {
    let d = dir("ctl");
    let ex = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let (net, c) = (ex.join("llc_closed.cir"), ex.join("llc_closed.c"));
    let (net, c) = (net.to_str().unwrap(), c.to_str().unwrap());
    let sig = std::fs::read_to_string(net).unwrap().lines().find_map(|l| l.strip_prefix(".probe ").map(|l| l.split(['=', ' ']).next().unwrap().to_string())).unwrap();
    let base = [net, "--ctl", c, "--tend", "1m", "--stat", &sig, "0.5m", "0.6m"];
    let a = ok(&d, &[&base[..], &["--trace", "0.5m", "0.6m", "--out", "t.csv"]].concat()).0;
    let b = ok(&d, &[&base[..], &["--no-csv", "--out", "n.csv"]].concat()).0;
    let (a, b) = (a.lines().nth(1).unwrap(), b.lines().nth(1).unwrap());
    near(row(a), from_csv(&d.join("t.trace.csv"), &sig, 0.5e-3, 0.6e-3));
    near(row(a), row(b));
    assert!(!d.join("n.csv").exists());
}

#[test]
fn size_limit_keeps_the_peak() {
    let d = dir("cap");
    let a = ["b.cir", "--tend", "2m", "--stat", "iL", "--out"];
    let (out, _) = ok(&d, &[&a[..], &["full.csv"]].concat());
    let (_, e) = ok(&d, &[&a[..], &["thin.csv", "--max-csv", "0.5"]].concat());
    assert!(e.contains("size limit"), "{e}");
    let (full, thin) = (std::fs::metadata(d.join("full.csv")).unwrap().len(), std::fs::metadata(d.join("thin.csv")).unwrap().len());
    assert!(full > 2 << 20 && thin < 600 << 10 && thin > 60 << 10, "{full} {thin}");
    let (x, y) = (from_csv(&d.join("full.csv"), "iL", 0.0, 1.0), from_csv(&d.join("thin.csv"), "iL", 0.0, 1.0));
    assert_eq!(x[..2], y[..2]);
    near(row(out.lines().nth(1).unwrap()), x);
    let m = std::fs::read_to_string(d.join("thin.meta.json")).unwrap();
    assert!(m.contains("\"thinned\":true") && m.contains("\"rows_computed\":"), "{m}");
}

#[test]
fn batch_matches_single_runs() {
    let d = dir("batch");
    let mut list = String::from("# three loads\n");
    for (i, r) in ["1", "2.5", "10"].iter().enumerate() {
        std::fs::write(d.join(format!("r{i}.cir")), BUCK.replace("vo 0 2.5", &format!("vo 0 {r}"))).unwrap();
        list += &format!("r{i}.cir --pss --stat \"Vo iL\" --no-csv --out r{i}.csv\n");
    }
    std::fs::write(d.join("list.txt"), &list).unwrap();
    let (_, e) = ok(&d, &["batch", "list.txt", "--out", "all.csv"]);
    assert!(e.contains("3 cases done, 0 failed"), "{e}");
    let t = std::fs::read_to_string(d.join("all.csv")).unwrap();
    assert!(t.starts_with("line,exit,seconds,peak_mb,signal,from,to,min,") && t.lines().count() == 7, "{t}");
    for i in 0..3 {
        let one = ok(&d, &[&format!("r{i}.cir"), "--pss", "--stat", "Vo iL", "--no-csv", "--out", "one.csv"]).0;
        for l in one.lines().skip(1) {
            assert!(t.lines().any(|x| x.starts_with(&format!("{},0,", i + 2)) && x.ends_with(&format!(",{l}"))), "{l}\n{t}");
        }
    }
    // 有一个失败：别的照跑，原因说清楚，退出码 2
    std::fs::write(d.join("bad.txt"), format!("{list}missing.cir --out m.csv\n")).unwrap();
    let o = run(&d, &["batch", "bad.txt", "--out", "all.csv"]);
    let e = String::from_utf8_lossy(&o.stderr);
    assert!(o.status.code() == Some(2) && e.contains("line 5 of the list failed") && e.contains("missing.cir") && e.contains("4 cases done, 1 failed"), "{e}");
}

/// 要求留的内存比整机还多 = 一直紧张：同时开的几个排着队一个一个跑，都能跑完，登记的文件最后都清掉
#[cfg(any(windows, target_os = "linux"))]
#[test]
fn low_memory_runs_one_at_a_time() {
    let d = dir("low");
    let p: Vec<_> = (0..4)
        .map(|i| {
            let mut c = Command::new(env!("CARGO_BIN_EXE_ohmseek"));
            c.current_dir(&d).env("OHMSEEK_HOME", d.join("home")).env("OHMSEEK_KEEP_FREE", "9000000");
            c.args(["b.cir", "--tend", "20m", "--stat", "Vo", "--no-csv", "--lang", "en", "--out", &format!("l{i}.csv")]);
            c.stdout(std::process::Stdio::piped()).stderr(std::process::Stdio::piped()).spawn().unwrap()
        })
        .collect();
    let o: Vec<_> = p.into_iter().map(|c| c.wait_with_output().unwrap()).collect();
    assert!(o.iter().all(|x| x.status.success() && x.stdout == o[0].stdout));
    assert!(o.iter().any(|o| String::from_utf8_lossy(&o.stderr).contains("waiting for other simulations")));
    assert_eq!(std::fs::read_dir(d.join("home/run")).unwrap().count(), 0);
}
