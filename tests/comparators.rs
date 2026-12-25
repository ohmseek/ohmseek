// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 比较器（`pwm->cmp`）：峰值电流、滞环、恒定导通时间、临界导通，结果都和手算公式比。
//! 输出端用电压源，电感电流是直线，公式是精确的（只差开关的毫欧级电阻）。要有 C 编译器。

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

struct Dir(PathBuf);
impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn dir(tag: &str) -> Dir {
    let d = std::env::temp_dir().join(format!("ohmseek_cmp_{tag}_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

/// 跑一次：`body` 是控制函数的内容，`n` 是第几次控制计算；返回开关细节表和控制计算表
fn run(d: &Path, net: &str, inputs: &str, gates: &str, body: &str, tend: &str, lang: &str) -> Output {
    std::fs::write(d.join("x.cir"), net).unwrap();
    let c = format!(
        "#define OHMSEEK_CTL_FOR 2\n#include \"ohmseek_ctl.h\"\nstatic int n; static double tp;\n\
         OHMSEEK_EXPORT int ohmseek_ctl_api(void) {{ return 2; }}\nOHMSEEK_EXPORT double ohmseek_ctl_fs(void) {{ return 0; }}\n\
         OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) {{ return \"{inputs}\"; }}\nOHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) {{ return \"{gates}\"; }}\n\
         OHMSEEK_EXPORT void ohmseek_ctl_init(void) {{ n = 0; tp = 0; }}\n\
         OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm) {{ (void)in; tp = pwm->last_period; {body} n++; }}\n\
         static const ohmseek_var vars[] = {{ OHMSEEK_DOUBLE(tp, \"tp\", \"s\") }};\n\
         OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *k) {{ *k = 1; return vars; }}\n"
    );
    std::fs::write(d.join("x.c"), c).unwrap();
    Command::new(env!("CARGO_BIN_EXE_ohmseek")).args(["x.cir", "--ctl", "x.c", "--tend", tend, "--trace", "0", tend, "--out", "x.csv", "--lang", lang]).current_dir(d).output().unwrap()
}

struct Table(Vec<String>, Vec<Vec<f64>>);

impl Table {
    fn read(p: &Path) -> Table {
        let s = std::fs::read_to_string(p).unwrap();
        let mut l = s.lines();
        Table(l.next().unwrap().split(',').map(String::from).collect(), l.map(|r| r.split(',').map(|x| x.parse().unwrap()).collect()).collect())
    }
    fn k(&self, n: &str) -> usize {
        self.0.iter().position(|h| h == n).unwrap_or_else(|| panic!("{n}: {:?}", self.0))
    }
    fn col(&self, n: &str) -> Vec<f64> {
        let k = self.k(n);
        self.1.iter().map(|r| r[k]).collect()
    }
    /// 门极 g 每次翻到 on 的（时刻, 当时的 sig）
    fn at_edge(&self, g: &str, on: bool, sig: &str) -> Vec<(f64, f64)> {
        let (g, s) = (self.k(&format!("g({g})")), self.k(sig));
        self.1.windows(2).filter(|w| w[0][g] != w[1][g] && (w[1][g] == 1.0) == on).map(|w| (w[1][0], w[1][s])).collect()
    }
}

fn sim(tag: &str, net: &str, inputs: &str, gates: &str, body: &str, tend: &str) -> (Table, Table) {
    let d = dir(tag);
    let o = run(&d.0, net, inputs, gates, body, tend, "en");
    assert!(o.status.success(), "{}", text(&o));
    (Table::read(&d.0.join("x.trace.csv")), Table::read(&d.0.join("x.csv")))
}

fn near(a: f64, b: f64, rel: f64, what: &str) {
    assert!((a - b).abs() <= rel * b.abs(), "{what}: {a} vs {b}");
}

/// 12 V 输入、输出接 `vo` 电压源的同步 Buck，10 µH，开关 0.1 mΩ
fn buck(vo: f64, i0: f64) -> String {
    format!(
        "V Vin vin 0 12\nS Q1 vin sw gate=HS ron=0.1m\nS Q2 sw 0 gate=LS ron=0.1m\nD D1 0 sw vf=0.5 ron=1m\nD D2 sw vin vf=0.5 ron=1m\nL L1 sw vo 10u ic={i0}\nV Vo vo 0 {vo}\n\
         .probe iL = i(L1)\nGATE HS ext\nGATE LS ext\n.period 5u\n"
    )
}

/// 峰值电流：每个周期都在设定值关断；占空比过半、没有斜坡补偿时误差每周期乘 −m2/m1，
/// 加补偿后乘 −(m2−Se)/(m1+Se)。上管用 SWAP 换下管，死区照给
#[test]
fn peak_current_and_slope_compensation() {
    let (vin, vo, l, ts, pk) = (12.0, 8.0, 10e-6, 5e-6, 4.0);
    let (m1, m2) = ((vin - vo) / l, vo / l);
    for se in [0.0, 0.5e6] {
        let body = format!(
            "pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.98, 0.0, 10e-9);\
             pwm->cmp[0] = (ohmseek_cmp){{ .action = OHMSEEK_CMP_SWAP, .in = 0, .gate = 0, .other = 1, .level = {pk}, .slope = -{se}, .dead = 10e-9 }};"
        );
        // 首周期不发波，靠体二极管续流 8/10u·5u = 4 A 多，初值给够
        let (t, _) = sim(&format!("pk{se}"), &buck(vo, 7.2), "iL", "HS LS", &body, "100u");
        let (on, off) = (t.at_edge("HS", true, "iL"), t.at_edge("HS", false, "iL"));
        assert!(off.len() >= 15);
        // 振荡起来以后有的周期到最大占空比才关，那几次电流还没到设定值
        for (a, b) in on.iter().zip(&off).filter(|(a, b)| se > 0.0 || b.0 - a.0 < 0.97 * ts) {
            near(b.1, pk - se * (b.0 - a.0), 1e-4, "turn-off current");
        }
        // 下管在上管关断后 10 ns 开
        for (a, b) in off.iter().zip(&t.at_edge("LS", true, "iL")) {
            assert!((b.0 - a.0 - 10e-9).abs() < 2e-15, "{a:?} {b:?}");
        }
        // 谷值相对不动点的偏差，逐周期的比值。死区里体二极管多 0.5 V，只挪不动点，不改比值
        let v: Vec<f64> = on.iter().map(|p| p.1).collect();
        let ratio = -(m2 - se) / (m1 + se);
        // 相邻差的比值 = 迭代的乘数；无补偿时发散到限幅前只取前几次
        for w in v.windows(3).take(if se == 0.0 { 1 } else { 5 }) {
            near((w[2] - w[1]) / (w[1] - w[0]), ratio, 5e-3, "period-to-period multiplier");
        }
        let toff = |k: usize| on[k + 1].0 - off[k].0;
        let last = on.len() - 2;
        if se == 0.0 {
            assert!((toff(last) - toff(last - 1)).abs() > 0.1 * ts, "expected subharmonic oscillation");
        } else {
            assert!((toff(last) - toff(last - 1)).abs() < 1e-3 * ts);
        }
    }
}

/// 滞环：上限关、下限开，电流正好在两个门槛之间；频率由斜率决定，last_period 报实际周期
#[test]
fn hysteretic_band_and_frequency() {
    let (lo, hi, vo) = (2.0, 3.0, 5.0);
    let body = format!(
        "pwm->freq = 20e3; pwm->gate[0].on = 0; pwm->gate[0].off = 0.99; pwm->gate[1].on = 0.99; pwm->gate[1].off = 1;\
         pwm->cmp[0] = (ohmseek_cmp){{ .action = OHMSEEK_CMP_SWAP, .in = 0, .gate = 0, .other = 1, .level = {hi} }};\
         pwm->cmp[1] = (ohmseek_cmp){{ .action = OHMSEEK_CMP_RESTART, .in = 0, .below = 1, .gate = 0, .level = {lo} }};"
    );
    let (t, c) = sim("hyst", &buck(vo, 28.0), "iL", "HS LS", &body, "200u");
    let (on, off) = (t.at_edge("HS", true, "iL"), t.at_edge("HS", false, "iL"));
    assert!(on.len() > 20);
    for p in &off {
        near(p.1, hi, 1e-6, "upper threshold");
    }
    for p in &on[1..] {
        near(p.1, lo, 1e-6, "lower threshold");
    }
    let ts = (hi - lo) * 10e-6 * (1.0 / (12.0 - vo) + 1.0 / vo);
    let tp = c.col("tp");
    near(tp[tp.len() - 1], ts, 1e-3, "period");
    near(on[on.len() - 1].0 - on[on.len() - 2].0, ts, 1e-3, "period from the gate");
}

/// 恒定导通时间：导通 1 µs，谷值到门槛就重新开始；频率 = Vo / (Vin · ton)。信号只给最低频率兜底
#[test]
fn constant_on_time() {
    let body = "pwm->freq = 20e3; pwm->gate[0].on = 0; pwm->gate[0].off = 1e-6 * 20e3; pwm->gate[1].on = 1.01e-6 * 20e3; pwm->gate[1].off = 1;\
         pwm->cmp[0] = (ohmseek_cmp){ .action = OHMSEEK_CMP_RESTART, .in = 0, .below = 1, .gate = 0, .level = 1.5, .blank = 200e-9 };";
    let (t, c) = sim("cot", &buck(5.0, 27.0), "iL", "HS LS", body, "200u");
    let tp = c.col("tp");
    near(tp[tp.len() - 1], 12.0 / 5.0 * 1e-6, 3e-3, "period");
    let (on, off) = (t.at_edge("HS", true, "iL"), t.at_edge("HS", false, "iL"));
    near(on[on.len() - 1].1, 1.5, 1e-6, "valley");
    let k = off.len() - 1;
    let a = on.iter().rev().find(|p| p.0 < off[k].0).unwrap();
    assert!((off[k].0 - a.0 - 1e-6).abs() < 1e-14);
}

/// 临界导通 Boost（二极管整流）：电流降到接近 0 就开始下一个周期；峰值 Vin·ton/L，周期 ton·Vo/(Vo−Vin)
#[test]
fn critical_conduction_boost() {
    let net = "V Vin a 0 100\nL L1 a sw 100u\nS Q1 sw 0 gate=G ron=0.1m\nD D1 sw o vf=0 ron=0.1m\nV Vo o 0 250\n.probe iL = i(L1)\nGATE G ext\n.period 10u\n";
    let body = "pwm->freq = 20e3; pwm->gate[0].on = 0; pwm->gate[0].off = 4e-6 * 20e3;\
         pwm->cmp[0] = (ohmseek_cmp){ .action = OHMSEEK_CMP_RESTART, .in = 0, .below = 1, .gate = 0, .level = 1e-3 };";
    let (t, c) = sim("crm", net, "iL", "G", body, "300u");
    let tp = c.col("tp");
    near(tp[tp.len() - 1], 4e-6 * 250.0 / 150.0, 1e-3, "period");
    near(t.at_edge("G", false, "iL").last().unwrap().1, 4.0, 1e-3, "peak");
}

/// 延时：触发 100 ns 后才关，多冲 m1·100 ns；消隐：头 1 µs 不看，早就过了门槛也要等到 1 µs 整才关
#[test]
fn delay_and_blanking() {
    let c = |x: &str| format!("pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.9, 0.0, 0.0); pwm->cmp[3] = (ohmseek_cmp){{ .action = OHMSEEK_CMP_SWAP, .in = 0, .gate = 0, .other = 1, {x} }};");
    let (t, _) = sim("delay", &buck(5.0, 3.0), "iL", "HS LS", &c(".level = 2, .delay = 100e-9"), "40u");
    near(t.at_edge("HS", false, "iL").last().unwrap().1, 2.0 + 0.7e6 * 100e-9, 1e-4, "peak with delay");
    let (t, _) = sim("blank", &buck(5.0, 3.0), "iL", "HS LS", &c(".level = -100, .blank = 1e-6"), "40u");
    let (on, off) = (t.at_edge("HS", true, "iL"), t.at_edge("HS", false, "iL"));
    for (a, b) in on.iter().zip(&off) {
        assert!((b.0 - a.0 - 1e-6).abs() < 2e-15, "{a:?} {b:?}");
    }
}

/// 同步管过零关断：峰值 2 A、10 µs 周期，电流 2.86 + 4 µs 就回到 0，下管在过零那一刻关，之后不反向
#[test]
fn synchronous_rectifier_stops_at_zero() {
    let body = "pwm->freq = 100e3; ohmseek_leg(pwm, 0, 1, 0.9, 0.0, 50e-9);\
         pwm->cmp[0] = (ohmseek_cmp){ .action = OHMSEEK_CMP_SWAP, .in = 0, .gate = 0, .other = 1, .level = 2, .dead = 50e-9 };\
         pwm->cmp[1] = (ohmseek_cmp){ .action = OHMSEEK_CMP_OFF, .in = 0, .below = 1, .gate = 1 };";
    let (t, _) = sim("dcm", &buck(5.0, 3.0), "iL", "HS LS", body, "100u");
    let (t0, i) = (t.col("t_s"), t.col("iL"));
    let late = |x: f64| x > 20e-6;
    assert!(t0.iter().zip(&i).filter(|p| late(*p.0)).all(|p| *p.1 > -1e-6));
    let zero = t.at_edge("LS", false, "iL");
    let off = t.at_edge("HS", false, "iL");
    let z = zero[zero.len() - 2];
    let h = off.iter().rev().find(|p| p.0 < z.0).unwrap();
    assert!(z.1.abs() < 1e-6);
    near(z.0 - h.0, 2.0 * 10e-6 / 5.0, 5e-3, "current back to zero"); // 死区里二极管多 0.5 V，略早
}

/// 两相错相 180°、占空比过半：第二相的脉冲跨过周期边界，提前关断后下个周期开头不能又开；两相波形只差半个周期
#[test]
fn pulse_across_the_period_boundary() {
    let net = "V Vin vin 0 12\nS A1 vin a gate=AH ron=0.1m\nS A2 a 0 gate=AL ron=0.1m\nS B1 vin b gate=BH ron=0.1m\nS B2 b 0 gate=BL ron=0.1m\n\
         D DA a vin vf=0.5 ron=1m\nD DA2 0 a vf=0.5 ron=1m\nD DB b vin vf=0.5 ron=1m\nD DB2 0 b vf=0.5 ron=1m\n\
         L LA a vo 10u ic=6\nL LB b vo 10u ic=6\nV Vo vo 0 8\n.probe iA = i(LA)\n.probe iB = i(LB)\nGATE AH ext\nGATE AL ext\nGATE BH ext\nGATE BL ext\n.period 5u\n";
    let body = "pwm->freq = 200e3; ohmseek_leg(pwm, 0, 1, 0.9, 0.0, 10e-9); ohmseek_leg(pwm, 2, 3, 0.9, 0.5, 10e-9);\
         for (int k = 0; k < 2; k++) pwm->cmp[k] = (ohmseek_cmp){ .action = OHMSEEK_CMP_SWAP, .in = k, .gate = 2 * k, .other = 2 * k + 1, .level = 4, .slope = -0.6e6, .dead = 10e-9 };";
    let (t, _) = sim("wrap", net, "iA iB", "AH AL BH BL", body, "200u");
    let ts = 5e-6;
    for (hi, lo, sig) in [("AH", "AL", "iA"), ("BH", "BL", "iB")] {
        let (on, off, lon, loff) = (t.at_edge(hi, true, sig), t.at_edge(hi, false, sig), t.at_edge(lo, true, sig), t.at_edge(lo, false, sig));
        let n = on.len();
        assert!((38..=40).contains(&n) && lon.len().abs_diff(n) <= 1, "{hi} {n} {}", lon.len());
        near(on[n - 1].0 - on[n - 2].0, ts, 1e-6, "one pulse per period");
        let d = off.iter().find(|p| p.0 > on[n - 2].0).unwrap().0 - on[n - 2].0;
        // 占空比 2/3（死区里二极管导通，差一点）；下管一直开到这一相的周期末尾
        near(d, ts * 2.0 / 3.0, 0.01, "on time");
        let x = lon.iter().rev().find(|p| p.0 < on[n - 1].0).unwrap().0;
        let y = loff.iter().find(|p| p.0 > x).unwrap().0;
        near(y - x, ts - d - 20e-9, 1e-6, "low-side pulse");
    }
    let (a, b) = (t.at_edge("AH", false, "iA"), t.at_edge("BH", false, "iB"));
    let (a, b) = (a[a.len() - 3], b.iter().rev().find(|p| p.0 < a[a.len() - 3].0).unwrap());
    near(a.0 - b.0, ts / 2.0, 1e-3, "half a period between the phases");
}

/// 写错了要停下说清楚（中英各一遍）
#[test]
fn mistakes_are_reported() {
    let d = dir("bad");
    let cases = [
        (".action = 4", "action = 4", "action = 4"),
        (".action = 1, .in = 3", "只读 1 个信号", "in = 3 (the code reads 1 signals"),
        (".action = 1, .gate = -1", "只有 2 个门极", "gate = -1"),
        (".action = 2, .gate = 0", "另一个门极", "other = 0"),
        (".action = 1, .below = 2", "below = 2", "below = 2"),
        (".action = 1, .level = 0.0 / 0.0", "level = NaN", "level = NaN"),
        (".action = 1, .blank = -1e-9", "blank = ", "blank = "),
        // 信号一直在触发侧：周期一个接一个地重新开始
        (".action = 3, .level = -100", "不足 20 ns", "shorter than 20 ns"),
    ];
    for (x, zh, en) in cases {
        let body = format!("pwm->freq = 200e3; pwm->gate[0].off = 1e-9 * 200e3; pwm->cmp[0] = (ohmseek_cmp){{ {x} }};");
        for (lang, want) in [("zh", zh), ("en", en)] {
            let o = run(&d.0, &buck(5.0, 3.0), "iL", "HS LS", &body, "50u", lang);
            assert!(o.status.code() == Some(2) && text(&o).contains(want) && text(&o).contains("cmp[0]"), "{x} {lang}: {}", text(&o));
        }
    }
}
