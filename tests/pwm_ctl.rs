// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 接口第 2 版（`ohmseek --ctl`）：LLC 闭环例子能稳压、扛得住负载阶跃；发出的门极和周期门极一致；
//! 变频、封波、移相的边沿位置对；各种写错都要停下并说清楚（中英各一遍）。要有 C 编译器。

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

const EXE: &str = env!("CARGO_BIN_EXE_ohmseek");

struct Dir(PathBuf);
impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(tag: &str) -> Dir {
    let d = std::env::temp_dir().join(format!("ohmseek_pwm_{tag}_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

fn go(d: &Path, args: &[&str]) -> Output {
    Command::new(EXE).args(args).current_dir(d).output().unwrap()
}

fn cjk(s: &str) -> bool {
    s.chars().any(|c| matches!(c, '\u{4e00}'..='\u{9fff}'))
}

/// CSV → (列名, 行)
fn table(p: &Path) -> (Vec<String>, Vec<Vec<f64>>) {
    let s = std::fs::read_to_string(p).unwrap();
    let mut l = s.lines();
    (l.next().unwrap().split(',').map(String::from).collect(), l.map(|r| r.split(',').map(|x| x.parse().unwrap()).collect()).collect())
}

fn col(t: &(Vec<String>, Vec<Vec<f64>>), n: &str) -> Vec<(f64, f64)> {
    let k = t.0.iter().position(|h| h == n).unwrap_or_else(|| panic!("{n}: {:?}", t.0));
    t.1.iter().map(|r| (r[0], r[k])).collect()
}

/// 某列 0/1 翻转的时刻（秒）和翻成什么
fn edges(p: &Path, n: &str) -> Vec<(f64, bool)> {
    col(&table(p), n).windows(2).filter(|w| w[0].1 != w[1].1).map(|w| (w[1].0, w[1].1 == 1.0)).collect()
}

/// 一份最小的第 2 版控制代码
fn ctl(fs: &str, inputs: &str, gates: &str, body: &str) -> String {
    format!(
        "#include <math.h>\n#define OHMSEEK_CTL_FOR 2\n#include \"ohmseek_ctl.h\"\nstatic int n;\n\
         OHMSEEK_EXPORT int ohmseek_ctl_api(void) {{ return 2; }}\nOHMSEEK_EXPORT double ohmseek_ctl_fs(void) {{ return {fs}; }}\n\
         OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) {{ return \"{inputs}\"; }}\nOHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) {{ return \"{gates}\"; }}\n\
         OHMSEEK_EXPORT void ohmseek_ctl_init(void) {{ n = 0; }}\n\
         OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm) {{ (void)in; {body} n++; }}\n\
         static const ohmseek_var vars[] = {{ OHMSEEK_DOUBLE(last, \"last\", \"\") }};\n\
         OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *k) {{ *k = 1; return vars; }}\n"
    )
    .replace("static int n;", "static int n; static double last;")
}

const LEG: &str = "V Vin vin 0 12\nM Q1 vin sw gate=HS ron=10m vf=0.7 rd=5m coss=500p\nM Q2 sw 0 gate=LS ron=10m vf=0.7 rd=5m coss=500p\nL L1 sw vo 10u\nC Co vo 0 100u\nR RL vo 0 2.5\n.probe Vo = v(vo)\n.probe iL = i(L1)\n.period 5u\n";

#[test]
fn closed_loop_llc_regulates() {
    let d = dir("llc");
    let ex = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let f = |n: &str| ex.join(n).to_string_lossy().into_owned();
    let o = go(&d.0, &[&f("llc_closed.cir"), "--ctl", &f("llc_closed.c"), "--tend", "20m", "--trace", "19.9m", "20m", "--out", "a.csv", "--html", "a.html", "--lang", "en"]);
    assert!(o.status.success(), "{}", text(&o));
    let t = table(&d.0.join("a.csv"));
    assert_eq!(t.0, ["t_s", "Vfb", "fsw", "width", "vref", "err"]);
    let vo = col(&t, "Vfb");
    let at = |a: f64, b: f64| vo.iter().filter(|p| p.0 >= a && p.0 < b).map(|p| p.1).collect::<Vec<_>>();
    // 软起动不过冲，阶跃前后都稳在 12 V，跌落和过冲不超过 0.3 V
    assert!(at(0.0, 12e-3).iter().all(|v| *v < 12.3));
    assert!(at(11.5e-3, 12e-3).iter().chain(&at(18e-3, 20e-3)).all(|v| (v - 12.0).abs() < 0.03), "{:?}", at(18e-3, 20e-3));
    assert!(at(12e-3, 20e-3).iter().all(|v| (11.7..12.3).contains(v)));
    // 开关细节：上管实际的开关周期 = C 代码给的频率
    let hs: Vec<f64> = edges(&d.0.join("a.trace.csv"), "g(HS)").iter().filter(|e| e.1).map(|e| e.0).collect();
    let f = (hs.len() - 1) as f64 / (hs[hs.len() - 1] - hs[0]);
    let fsw = col(&t, "fsw").last().unwrap().1;
    assert!((f / fsw - 1.0).abs() < 0.01, "{f} {fsw}");
    let page = std::fs::read_to_string(d.0.join("a.html")).unwrap();
    assert!(page.contains("llc_closed.c") && page.contains("llc_closed.cir"));
    assert!(std::fs::read_to_string(d.0.join("a.meta.json")).unwrap().contains("\"inductor_cuts\":0"));
}

/// 频率和占空比不变时，C 代码发的波和网表里写死的周期门极，波形一致（差一个空的首周期）
#[test]
fn fixed_pwm_matches_periodic_gates() {
    let d = dir("same");
    std::fs::write(d.0.join("p.cir"), format!("{LEG}GATE HS period=5u on=0.1u off=2u\nGATE LS period=5u on=2.1u off=5u\n")).unwrap();
    std::fs::write(d.0.join("c.cir"), format!("{LEG}GATE HS ext\nGATE LS ext\n")).unwrap();
    std::fs::write(d.0.join("c.c"), ctl("0", "Vo iL", "HS LS", "last = pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.4, 0.0, 100e-9);")).unwrap();
    let o = go(&d.0, &["p.cir", "--tend", "1m", "--out", "p.csv"]);
    assert!(o.status.success(), "{}", text(&o));
    let o = go(&d.0, &["c.cir", "--ctl", "c.c", "--tend", "1.005m", "--trace", "0", "1.005m", "--out", "c.csv"]);
    assert!(o.status.success(), "{}", text(&o));
    // 每个 PWM 周期正好算一次
    assert_eq!(table(&d.0.join("c.csv")).1.len(), 202);
    for g in ["g(HS)", "g(LS)"] {
        let (a, b) = (edges(&d.0.join("p.csv"), g), edges(&d.0.join("c.trace.csv"), g));
        let b: Vec<_> = b.into_iter().filter(|e| e.0 > 5.01e-6).collect();
        let a: Vec<_> = a.into_iter().filter(|e| e.0 > 0.01e-6).collect();
        assert!(a.len() > 390 && a.len().abs_diff(b.len()) <= 1, "{g} {} {}", a.len(), b.len());
        for (x, y) in a.iter().zip(&b) {
            assert!(x.1 == y.1 && (x.0 + 5e-6 - y.0).abs() < 1e-12, "{g} {x:?} {y:?}");
        }
    }
    let end = |p: &str, n: &str| col(&table(&d.0.join(p)), n).last().unwrap().1;
    for n in ["Vo", "iL"] {
        let (a, b) = (end("p.csv", n), end("c.trace.csv", n));
        assert!((a - b).abs() < 1e-6 * a.abs().max(1.0), "{n} {a} {b}");
    }
}

/// 新频率从下一个 PWM 周期起生效；off = 1 立刻关、放开后从周期开始恢复；两臂移相 90° 差四分之一周期
#[test]
fn frequency_phase_and_shutdown_edges() {
    let d = dir("edges");
    let net = "V V1 a 0 10\nS A1 a m gate=AH ron=1\nS A2 m 0 gate=AL ron=1\nR R1 m 0 10\nS B1 a k gate=BH ron=1\nS B2 k 0 gate=BL ron=1\nR R2 k 0 10\nGATE AH ext\nGATE AL ext\nGATE BH ext\nGATE BL ext\n.probe Vm = v(m)\n";
    std::fs::write(d.0.join("b.cir"), net).unwrap();
    // 每 2 µs 进一次中断：100 kHz；n = 11（22 µs，第 3 个周期中间）改 200 kHz；n = 21（42 µs）到 23 封波
    let body = "last = pwm->freq = n < 11 ? 100e3 : 200e3; pwm->off = n >= 21 && n < 24; ohmseek_leg(pwm, 0, 1, 0.5, 0.0, 0.0); ohmseek_leg(pwm, 2, 3, 0.5, 0.25, 0.0);";
    std::fs::write(d.0.join("b.c"), ctl("500e3", "Vm", "AH AL BH BL", body)).unwrap();
    let o = go(&d.0, &["b.cir", "--ctl", "b.c", "--tend", "60u", "--trace", "0", "60u", "--out", "b.csv"]);
    assert!(o.status.success(), "{}", text(&o));
    let us = |g: &str| edges(&d.0.join("b.trace.csv"), g).iter().map(|e| ((e.0 * 1e9).round() / 1e3, e.1)).collect::<Vec<_>>();
    let ah = us("g(AH)");
    // 首周期不发波；10、20 µs 起 100 kHz；30 µs 起 200 kHz；42 µs 封波；48 µs 放开，50 µs 恢复
    assert_eq!(ah[..10], [(10.0, true), (15.0, false), (20.0, true), (25.0, false), (30.0, true), (32.5, false), (35.0, true), (37.5, false), (40.0, true), (42.0, false)]);
    assert_eq!(ah[10], (50.0, true));
    let bh = us("g(BH)");
    assert_eq!(bh[..5], [(12.5, true), (17.5, false), (22.5, true), (27.5, false), (31.25, true)]);
    // 封波期间四个门极都是关的
    for g in ["g(AH)", "g(AL)", "g(BH)", "g(BL)"] {
        assert!(us(g).iter().all(|e| !(e.0 > 42.0 && e.0 < 50.0)), "{g}");
    }
}

/// --keep 只少写列，不改结果：留下的列和全记时逐字节一致
#[test]
fn keep_selects_columns_only() {
    let d = dir("keep");
    std::fs::write(d.0.join("p.cir"), format!("{LEG}GATE HS period=5u on=0.1u off=2u\nGATE LS period=5u on=2.1u off=5u\n")).unwrap();
    std::fs::write(d.0.join("c.cir"), format!("{LEG}GATE HS ext\nGATE LS ext\n")).unwrap();
    std::fs::write(d.0.join("c.c"), ctl("0", "Vo iL", "HS LS", "last = pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.4, 0.0, 100e-9);")).unwrap();
    let pick = |p: &str, names: &[&str]| -> String {
        let s = std::fs::read_to_string(d.0.join(p)).unwrap();
        let h: Vec<&str> = s.lines().next().unwrap().split(',').collect();
        let k: Vec<usize> = names.iter().map(|n| h.iter().position(|x| x == n).unwrap()).collect();
        s.lines().map(|l| { let f: Vec<&str> = l.split(',').collect(); k.iter().map(|&i| f[i]).collect::<Vec<_>>().join(",") + "\n" }).collect()
    };
    let cols = ["t_s", "kind", "ev", "g(LS)", "s(Q1.d)", "iL", "v(sw)"];
    let sel = ["--keep", "iL g(LS) v(sw) s(Q1.d) iL"];
    for (base, out) in [(&["p.cir", "--tend", "50u"][..], "csv"), (&["p.cir", "--pss"], "csv"), (&["c.cir", "--ctl", "c.c", "--tend", "50u", "--trace", "10u", "40u"], "trace.csv")] {
        let o = go(&d.0, &[base, &["--out", "a.csv"]].concat());
        assert!(o.status.success(), "{}", text(&o));
        let o = go(&d.0, &[base, &["--out", "b.csv", "--html", "b.html"], &sel].concat());
        assert!(o.status.success(), "{}", text(&o));
        assert_eq!(pick(&format!("a.{out}"), &cols), std::fs::read_to_string(d.0.join(format!("b.{out}"))).unwrap(), "{base:?}");
    }
    for (args, zh, en) in [
        (&["p.cir", "--keep", "iL nope"][..], "nope 不是", "nope is not a signal"),
        (&["p.cir", "--keep", "--pss"], "要写信号名", "needs signal names"),
        (&["c.cir", "--ctl", "c.c", "--tend", "50u", "--keep", "iL"], "要和 --trace", "give --trace"),
    ] {
        for (lang, want) in [("zh", zh), ("en", en)] {
            let o = go(&d.0, &[args, &["--lang", lang]].concat());
            assert!(o.status.code() == Some(2) && text(&o).contains(want), "{args:?}: {}", text(&o));
        }
    }
}

/// 控制文件用相对路径给出时，它旁边的头文件也找得到
#[test]
fn own_header_found_with_relative_path() {
    let d = dir("inc");
    std::fs::create_dir_all(d.0.join("sub")).unwrap();
    std::fs::write(d.0.join("a.cir"), format!("{LEG}GATE HS ext\nGATE LS ext\n")).unwrap();
    let src = format!("#include \"mine.h\"\n{}", ctl("0", "Vo", "HS LS", "last = pwm->freq = MY_F; ohmseek_leg(pwm, 0, 1, 0.4, 0.0, 100e-9);"));
    for p in ["", "sub/"] {
        std::fs::write(d.0.join(format!("{p}mine.h")), "#define MY_F 200e3\n").unwrap();
        std::fs::write(d.0.join(format!("{p}x.c")), &src).unwrap();
        let o = go(&d.0, &["a.cir", "--ctl", &format!("{p}x.c"), "--tend", "50u", "--out", "x.csv"]);
        assert!(o.status.success(), "{p}: {}", text(&o));
        std::fs::remove_file(d.0.join(format!("{p}mine.h"))).unwrap();
    }
}

/// 一个周期几个脉冲：不相连的各发各的，重叠 / 相接的合并，跨周期边界的拆开；越界要报出来
#[test]
fn several_pulses_per_period() {
    let d = dir("multi");
    std::fs::write(d.0.join("m.cir"), "V V1 a 0 10\nS A a m gate=G ron=1\nS B a k gate=H ron=1\nR R1 m 0 10\nR R2 k 0 10\nGATE G ext\nGATE H ext\n.probe Vm = v(m)\n").unwrap();
    let body = |x: &str| {
        format!(
            "ohmseek_pulse a = {{0.9, 0.1}}, b = {{0.3, 0.4}}, c = {{0.6, {x}}}, e = {{0.2, 0.5}}, f = {{0.5, 0.7}}, h = {{0.4, 0.6}}; last = 0; \
             pwm->freq = 100e3; pwm->gate[0] = b; pwm->extra[0][0] = a; pwm->extra[0][2] = c; pwm->gate[1] = e; pwm->extra[1][0] = f; pwm->extra[1][1] = h;"
        )
    };
    std::fs::write(d.0.join("m.c"), ctl("0", "Vm", "G H", &body("0.7"))).unwrap();
    let o = go(&d.0, &["m.cir", "--ctl", "m.c", "--tend", "35u", "--trace", "0", "35u", "--out", "m.csv"]);
    assert!(o.status.success(), "{}", text(&o));
    let us = |g: &str| edges(&d.0.join("m.trace.csv"), g).iter().map(|e| ((e.0 * 1e9).round() / 1e3, e.1)).collect::<Vec<_>>();
    assert_eq!(us("g(G)")[..8], [(10.0, true), (11.0, false), (13.0, true), (14.0, false), (16.0, true), (17.0, false), (19.0, true), (21.0, false)]);
    assert_eq!(us("g(H)")[..4], [(12.0, true), (17.0, false), (22.0, true), (27.0, false)]);
    std::fs::write(d.0.join("m.c"), ctl("0", "Vm", "G H", &body("1.7"))).unwrap();
    let o = go(&d.0, &["m.cir", "--ctl", "m.c", "--tend", "35u", "--out", "m.csv", "--lang", "en"]);
    assert!(o.status.code() == Some(2) && text(&o).contains("off = 1.7 for gate G"), "{}", text(&o));
}

/// 门极多于 64 个：100 路各带一个电阻，每路的脉冲都落在自己该在的位置
#[test]
fn a_hundred_gates() {
    let d = dir("many");
    let n = 100;
    let net: String = (0..n).map(|k| format!("GATE G{k} ext\nS S{k} a m{k} gate=G{k} ron=1\nR R{k} m{k} 0 9\n")).collect();
    std::fs::write(d.0.join("g.cir"), format!("V V1 a 0 10\n{net}")).unwrap();
    let gates = (0..n).map(|k| format!("G{k}")).collect::<Vec<_>>().join(" ");
    let body = "int k; last = 0; pwm->freq = 100e3; for (k = 0; k < 100; k++) { pwm->gate[k].on = k * 0.005; pwm->gate[k].off = 0.5 + k * 0.004; }";
    std::fs::write(d.0.join("g.c"), ctl("0", "v(m0)", &gates, body)).unwrap();
    let o = go(&d.0, &["g.cir", "--ctl", "g.c", "--tend", "19.9u", "--trace", "0", "19.9u", "--out", "g.csv"]);
    assert!(o.status.success(), "{}", text(&o));
    let t = table(&d.0.join("g.trace.csv"));
    for k in [1, 40, 63, 64, 65, 99] {
        let v = col(&t, &format!("v(m{k})"));
        let e: Vec<f64> = v.windows(2).filter(|w| (w[0].1 - w[1].1).abs() > 1.0).map(|w| w[1].0 * 1e6).collect();
        let (on, off) = (10.0 + 0.05 * k as f64, 15.0 + 0.04 * k as f64);
        assert!(e.len() == 2 && (e[0] - on).abs() < 1e-6 && (e[1] - off).abs() < 1e-6, "{k} {e:?} {on} {off}");
    }
}

#[test]
fn mistakes_are_reported() {
    let d = dir("bad");
    let net = format!("{LEG}GATE HS ext\nGATE LS ext\n");
    std::fs::write(d.0.join("a.cir"), &net).unwrap();
    std::fs::write(d.0.join("extra.cir"), format!("{net}GATE G3 ext\nS S3 vo x gate=G3\nR R3 x 0 1\n")).unwrap();
    std::fs::write(d.0.join("fixed.cir"), net.replace("GATE LS ext", "GATE LS period=5u on=2.1u off=5u")).unwrap();
    let ok = "last = 0; pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.4, 0.0, 100e-9);";
    let c = |i: &str, g: &str, b: &str| ctl("100e3", i, g, b);
    let cases = [
        ("a.cir", c("Vo", "HS LS", "last = 0; pwm->freq = NAN;"), "PWM 频率是 NaN", "a PWM frequency of NaN"),
        ("a.cir", c("Vo", "HS LS", "last = 0;"), "PWM 频率是 0", "a PWM frequency of 0"),
        ("a.cir", c("Vo", "HS LS", "last = 0; pwm->freq = 1e5; pwm->gate[1].off = 1.5;"), "门极 LS", "off = 1.5 for gate LS"),
        ("a.cir", c("Vo", "HS LS", "last = 0; pwm->freq = 1e5; pwm->off = 2;"), "off = 2", "off = 2"),
        ("a.cir", c("Vo", "HS LS", "last = NAN; pwm->freq = 1e5;"), "C 变量 last", "C variable last"),
        ("a.cir", c("Vx", "HS LS", ok), "没有这个探针", "no such probe"),
        ("a.cir", c("Vo", "HS LX", ok), "驱动门极 LX", "drives gate LX"),
        ("a.cir", c("Vo", "HS HS", ok), "写了两次", "lists HS twice"),
        ("a.cir", c("", "HS LS", ok), "要给出 1 到", "must return 1 to"),
        ("a.cir", c("Vo", "HS", ok), "门极 LS 没有被", "external gate LS in the netlist is not driven"),
        ("extra.cir", c("Vo", "HS LS", ok), "门极 G3 没有被", "external gate G3"),
        ("fixed.cir", c("Vo", "HS LS", ok), "固定波形", "fixed waveform"),
        ("a.cir", c("Vo", "HS LS", ok).replace("ohmseek_ctl_api(void) { return 2; }", "ohmseek_ctl_api(void) { return 1; }"), "totem_pfc", "totem_pfc"),
    ];
    for (k, (net, src, zh, en)) in cases.iter().enumerate() {
        std::fs::write(d.0.join("x.c"), src).unwrap();
        for (lang, want) in [("zh", zh), ("en", en)] {
            let o = go(&d.0, &[net, "--ctl", "x.c", "--tend", "50u", "--out", "x.csv", "--lang", lang]);
            let t = text(&o);
            assert!(o.status.code() == Some(2) && t.contains(want) && cjk(&t) == (lang == "zh"), "{k} {lang} {want}: {t}");
        }
    }
    // 命令行写错
    std::fs::write(d.0.join("ok.c"), c("Vo", "HS LS", ok)).unwrap();
    for (args, zh, en) in [
        (&["a.cir", "--tend", "50u"][..], "外部门极", "is external"),
        (&["a.cir", "--ctl", "ok.c"], "--tend", "needs --tend"),
        (&["a.cir", "--ctl", "ok.c", "--tend", "50u", "--pss"], "不能和 --pss", "cannot be combined"),
        (&["a.cir", "--ctl", "ok.c", "--tend", "50u", "--trace", "10u", "90u"], "tend", "requires 0 <= t0"),
        (&["a.cir", "--tend", "50u", "--ctl"], "控制代码文件", "needs a control file"),
    ] {
        for (lang, want) in [("zh", zh), ("en", en)] {
            let mut a = vec!["--lang", lang];
            a.splice(0..0, args.iter().copied());
            // `--ctl` 放最后才是「后面没写文件」
            if args.last() == Some(&"--ctl") {
                a = vec!["a.cir", "--lang", lang, "--ctl"];
            }
            let o = go(&d.0, &a);
            assert!(o.status.code() == Some(2) && text(&o).contains(want), "{args:?} {lang}: {}", text(&o));
        }
    }
    let o = go(&d.0, &["a.cir", "--ctl", "ok.c", "--tend", "50u", "--out", "ok.csv"]);
    assert!(o.status.success(), "{}", text(&o));
}
