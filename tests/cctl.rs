// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! C 控制代码：改 .c 重跑即生效、登记表加变量多一列、各种写错都要报清楚（中英各一遍）。
//! 要有 C 编译器（build.py 会把解压过的 w64devkit 设进 OHMSEEK_CC）。

use std::path::PathBuf;
use std::process::{Command, Output};

const C: &str = include_str!("../examples/totem_pfc.c");
const EXE: &str = env!("CARGO_BIN_EXE_totem_pfc");

fn cjk(s: &str) -> bool {
    s.chars().any(|c| matches!(c, '\u{3000}'..='\u{303f}' | '\u{4e00}'..='\u{9fff}' | '\u{ff00}'..='\u{ffef}'))
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

struct Dir(PathBuf);
impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(tag: &str) -> Dir {
    let d = std::env::temp_dir().join(format!("ohmseek_cctl_{tag}_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

/// 把 C 源改一处（必须正好出现一次），写到 d/name，跑 0.02 s
fn run_with(d: &Dir, name: &str, from: &str, to: &str, lang: &str) -> (Output, PathBuf) {
    assert_eq!(C.matches(from).count(), 1, "{from}");
    let f = d.0.join(name);
    std::fs::write(&f, C.replacen(from, to, 1)).unwrap();
    let out = d.0.join(format!("{name}.{lang}.csv"));
    let o = Command::new(EXE).args(["--tend", "0.02", "--lang", lang, "--out"]).arg(&out).arg("--ctl").arg(&f).output().unwrap();
    (o, out)
}

fn header(p: &PathBuf) -> String {
    std::fs::read_to_string(p).unwrap().lines().next().unwrap().to_string()
}

#[test]
fn edit_and_rerun_takes_effect() {
    let d = dir("edit");
    let (o0, a) = run_with(&d, "same.c", "#define KP_V   6.0e-4f", "#define KP_V   6.0e-4f", "en");
    assert!(o0.status.success(), "{}", text(&o0));
    // 默认（不给 --ctl）和原样拷出来的文件结果相同
    let b = d.0.join("default.csv");
    let o = Command::new(EXE).args(["--tend", "0.02", "--out"]).arg(&b).output().unwrap();
    assert!(o.status.success(), "{}", text(&o));
    assert_eq!(std::fs::read(&a).unwrap(), std::fs::read(&b).unwrap());
    // 改一个 PI 参数：结果要变
    let (o1, c) = run_with(&d, "kp.c", "#define KP_I   (2.0f * PI_F * FC_I * L_H)", "#define KP_I   (1.0f * PI_F * FC_I * L_H)", "en");
    assert!(o1.status.success(), "{}", text(&o1));
    assert_ne!(std::fs::read(&a).unwrap(), std::fs::read(&c).unwrap());
}

/// 改了网表旁边的同名 .c 却没写 --ctl：要停下说清楚，不能悄悄用自带的那份
#[test]
fn edited_file_beside_netlist_is_not_ignored() {
    let d = dir("beside");
    let (net, c) = (d.0.join("my.cir"), d.0.join("my.c"));
    std::fs::write(&net, include_str!("../examples/totem_pfc.cir")).unwrap();
    let go = |lang: &str, extra: &[&str]| {
        let out = d.0.join("o.csv");
        let _ = std::fs::remove_file(&out);
        let o = Command::new(EXE).arg(&net).args(["--tend", "0.02", "--lang", lang, "--out"]).arg(&out).args(extra).output().unwrap();
        (o, std::fs::read(&out).ok())
    };
    // 旁边没有 .c、或只是换行符不同：照常用自带的
    let base = go("en", &[]).1.unwrap();
    std::fs::write(&c, C.replace("\r\n", "\n").replace('\n', "\r\n")).unwrap();
    assert_eq!(go("en", &[]).1.unwrap(), base);
    // 改过：不给 --ctl 就停，两条出路都写出来，不留结果
    let from = "#define FC_I   4000.0f";
    assert_eq!(C.matches(from).count(), 1);
    std::fs::write(&c, C.replacen(from, "#define FC_I   2000.0f", 1)).unwrap();
    for (lang, want) in [("zh", "没有用 --ctl 指定"), ("en", "differs from the built-in control code")] {
        let (o, csv) = go(lang, &[]);
        let t = text(&o);
        assert!(o.status.code() == Some(2) && csv.is_none(), "{t}");
        assert!(t.contains(want) && t.contains("--ctl builtin") && t.contains(&c.display().to_string()), "{t}");
        assert_eq!(cjk(&t), lang == "zh", "{t}");
    }
    assert_eq!(go("en", &["--ctl", "builtin"]).1.unwrap(), base);
    let mine = go("en", &["--ctl", c.to_str().unwrap()]).1.unwrap();
    assert_ne!(mine, base);
}

#[test]
fn added_variable_becomes_last_column() {
    let d = dir("addvar");
    let (o, out) = run_with(&d, "add.c", "    OHMSEEK_FLOAT(duty_on, \"duty_on\", \"\"),\n", "    OHMSEEK_FLOAT(duty_on, \"duty_on\", \"\"),\n    OHMSEEK_FLOAT(sim.vdev_sum, \"vdev_sum\", \"V\"),\n", "en");
    assert!(o.status.success(), "{}", text(&o));
    assert_eq!(header(&out), "t_s,vac,iL,Vbus,iref,duty,err_v,gi,g,err_i,ui,duty_on,vdev_sum");
    let csv = std::fs::read_to_string(&out).unwrap();
    assert!(csv.lines().skip(1).all(|l| l.split(',').count() == 13));
}

#[test]
fn bad_tables_are_reported() {
    let d = dir("bad");
    let reg = "    OHMSEEK_FLOAT(sim.iref, \"iref\", \"A\"),\n";
    let cases = [
        ("dup.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"iref\", \"V\"),\n"), "重名", "same name"),
        ("ill.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"u-i\", \"V\"),\n"), "不合法", "not a valid name"),
        ("digit.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"1ui\", \"V\"),\n"), "不合法", "not a valid name"),
        ("ts.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"t_s\", \"V\"),\n"), "已被占用", "already taken"),
        ("kind.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"kind\", \"V\"),\n"), "已被占用", "already taken"),
        ("input.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"Vbus\", \"V\"),\n"), "已被占用", "already taken"),
        ("probe.c", format!("{reg}    OHMSEEK_FLOAT(sim.ui, \"v(bus)\", \"V\"),\n"), "不合法", "not a valid name"),
    ];
    for (name, to, zh, en) in cases {
        let (oz, _) = run_with(&d, name, reg, &to, "zh");
        let (oe, _) = run_with(&d, name, reg, &to, "en");
        assert_eq!(oz.status.code(), Some(2), "{name}: {}", text(&oz));
        assert!(text(&oz).contains(zh) && cjk(&text(&oz)), "{name}: {}", text(&oz));
        assert!(oe.status.code() == Some(2) && text(&oe).contains(en) && !cjk(&text(&oe)), "{name}: {}", text(&oe));
    }
}

#[test]
fn compile_error_shows_file_and_line() {
    let d = dir("syntax");
    let (o, _) = run_with(&d, "syn.c", "    s->n++;\n", "    s->n++\n", "en");
    let t = text(&o);
    let f = d.0.join("syn.c").display().to_string();
    assert!(!o.status.success(), "{t}");
    assert!(t.contains("did not compile") && t.contains(&format!("{f}:")) && t.contains("error"), "{t}");
    let (o, _) = run_with(&d, "syn.c", "    s->n++;\n", "    s->n++\n", "zh");
    assert!(!o.status.success() && text(&o).contains("编译没通过"), "{}", text(&o));
}

#[test]
fn bad_outputs_stop_the_run() {
    let d = dir("nan");
    let (o, _) = run_with(&d, "nan.c", "    out->duty = s->duty;\n", "    out->duty = s->duty * NAN;\n", "en");
    assert!(o.status.code() == Some(2) && text(&o).contains("duty of NaN"), "{}", text(&o));
    let (o, _) = run_with(&d, "big.c", "    out->duty = s->duty;\n", "    out->duty = s->duty + 1.0f;\n", "en");
    assert!(o.status.code() == Some(2) && text(&o).contains("between 0 and 1"), "{}", text(&o));
    // 只给网页看的变量不是有限数，也要停（不影响占空比）
    let (o, _) = run_with(&d, "inf.c", "    duty_on = sim.duty;", "    duty_on = sim.duty / 0.0f;", "zh");
    assert!(o.status.code() == Some(2) && text(&o).contains("C 变量 duty_on") && text(&o).contains("不是有限数"), "{}", text(&o));
}

#[test]
fn interface_version_is_checked() {
    let d = dir("api");
    let (o, _) = run_with(&d, "v3.c", "#define OHMSEEK_CTL_FOR 1\n", "#define OHMSEEK_CTL_FOR 3\n", "en");
    assert!(!o.status.success() && text(&o).contains("interface version"), "{}", text(&o));
    let (o, _) = run_with(&d, "v2b.c", "{ return OHMSEEK_CTL_FOR; }", "{ return 2; }", "en");
    assert!(o.status.code() == Some(2) && text(&o).contains("written for interface version 2") && text(&o).contains("ohmseek --ctl"), "{}", text(&o));
}

#[test]
fn missing_compiler_is_explained() {
    let d = dir("nocc");
    let f = d.0.join("x.c");
    std::fs::write(&f, C).unwrap();
    for (lang, want) in [("zh", "没找到 C 编译器"), ("en", "no C compiler found")] {
        let o = Command::new(EXE).args(["--tend", "0.01", "--lang", lang, "--ctl"]).arg(&f).env("OHMSEEK_CC", "").env("PATH", "").output().unwrap();
        assert!(o.status.code() == Some(2) && text(&o).contains(want) && text(&o).contains("--cc"), "{}", text(&o));
    }
}
