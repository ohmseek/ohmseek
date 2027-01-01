// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 网表直接引用厂家模型：
//!
//! ```text
//! .lib models/abc.lib                          模型文件，相对网表所在目录；可以写几行
//! M Q1 vin sw gate=HS model=ABC650 von=6       用它代替 ron= vf= rd= coss=
//! ```
//!
//! 整机仿真仍用理想开关：[`resolve`] 先用厂家模型算出 ron、vf、rd 和 Coss(V) 表，把这一行改写成普通的 M。
//! 网表里另外写了的（例如 ron=）以网表为准。放大一次开关时（见 zoom.rs）用回厂家模型本身。

use super::net;
use super::sim::{Opt, Sim};
use crate::circuit::parse_num;
use crate::trace::jstr;
use std::path::{Path, PathBuf};

/// 一只用厂家模型的管子
#[derive(Clone, Debug)]
pub struct Dev {
    /// 网表里的名字
    pub name: String,
    pub model: String,
    /// 模型在哪个文件里
    pub file: PathBuf,
    /// 子电路各脚的角色：d g s、k = 开尔文源极、t = 温度、n = 悬空；空 = .model，按 漏 栅 源 接
    pub pins: Vec<char>,
    pub von: f64,
    pub voff: f64,
    /// 开通、关断的栅极电阻
    pub rg: f64,
    pub rgoff: f64,
    /// 串在漏极的寄生电感
    pub ld: f64,
    pub temp: f64,
    /// 取 ron、vf 时的电流；0 = 自动
    pub id: f64,
    pub ron: f64,
    pub vf: f64,
    pub rd: f64,
    pub coss: Vec<(f64, f64)>,
    /// 没写、用了默认值的键
    pub defaults: Vec<&'static str>,
}

const KEYS: [&str; 9] = ["model", "von", "voff", "rg", "rgoff", "ld", "temp", "pins", "id"];

/// 静态曲线上的一点：Vds、Id、Cds + Cgd
type Point = (f64, f64, f64);

/// 按引脚名猜角色
fn guess(ports: &[String]) -> Option<Vec<char>> {
    if ports == ["1", "2", "3"] {
        return Some(vec!['d', 'g', 's']);
    }
    let mut r: Vec<char> = vec![];
    for p in ports {
        let has = |k: &[&str]| k.iter().any(|k| p.starts_with(k));
        r.push(if has(&["tj", "tc", "temp", "junction", "case"]) {
            't'
        } else if has(&["d"]) {
            'd'
        } else if has(&["g"]) {
            'g'
        } else if has(&["k"]) || (has(&["s"]) && r.contains(&'s')) {
            'k'
        } else if has(&["s"]) {
            's'
        } else {
            return None;
        });
    }
    // 两个源极里名字带 sense、kelvin、ss 的是开尔文脚，和先后无关
    let kelvin = |p: &str| ["ss", "sk", "ks", "sense", "kelvin", "source_s"].iter().any(|k| p.contains(k));
    if let (Some(a), Some(b)) = (r.iter().position(|c| *c == 's'), r.iter().position(|c| *c == 'k')) {
        if kelvin(&ports[a]) && !kelvin(&ports[b]) {
            r.swap(a, b);
        }
    }
    valid(&r).then_some(r)
}

fn valid(r: &[char]) -> bool {
    let n = |c: char| r.iter().filter(|x| **x == c).count();
    "dgs".chars().all(|c| n(c) == 1) && n('k') <= 1 && r.iter().all(|c| "dgsktn".contains(*c))
}

impl Dev {
    /// 找到模型、定下引脚；参数还没算
    fn find(name: &str, model: &str, libs: &[PathBuf], pins: Option<&str>) -> Result<Dev, String> {
        let want = model.to_lowercase();
        let mut close = vec![];
        for f in libs {
            for (n, ty, ports) in net::catalog(f)? {
                if n != want {
                    if n.contains(&want) || want.contains(&n) {
                        close.push(n);
                    }
                    continue;
                }
                let list = ports.join(" ");
                let pins = if !ty.is_empty() {
                    if ty != "vdmos" && ty != "nmos" {
                        return Err(tr!("模型 {model} 是 {ty}，不能当 N 沟道 MOSFET 用", "model {model} is of type {ty}; an N-channel MOSFET is needed"));
                    }
                    vec![]
                } else if let Some(p) = pins {
                    let r: Vec<char> = p.to_lowercase().chars().filter(|c| *c != ',').collect();
                    if r.len() != ports.len() || !valid(&r) {
                        return Err(tr!("pins= 要按 {model} 的引脚顺序（{list}）每脚写一个字母：d 漏、g 栅、s 源、k 开尔文源、t 温度、n 悬空，例如 pins=dgs", "pins= needs one letter for each pin of {model}, in its order ({list}): d drain, g gate, s source, k Kelvin source, t temperature, n not connected; for example pins=dgs"));
                    }
                    r
                } else {
                    guess(&ports).ok_or_else(|| tr!("看不出 {model} 各引脚（{list}）是什么，用 pins= 写明：每脚一个字母，d 漏、g 栅、s 源、k 开尔文源、t 温度、n 悬空，例如 pins=dgs", "the pins of {model} ({list}) cannot be told apart by name; state them with pins=, one letter each: d drain, g gate, s source, k Kelvin source, t temperature, n not connected; for example pins=dgs"))?
                };
                return Ok(Dev { name: name.into(), model: want, file: f.clone(), pins, von: 0.0, voff: 0.0, rg: 0.0, rgoff: 0.0, ld: 0.0, temp: 25.0, id: 0.0, ron: 0.0, vf: 0.0, rd: 0.0, coss: vec![], defaults: vec![] });
            }
        }
        if libs.is_empty() {
            return Err(tr!("用了 model= 就要有 .lib 行写明模型文件", "model= needs a .lib line that names the model file"));
        }
        let files: Vec<String> = libs.iter().map(|f| f.display().to_string()).collect();
        let hint = if close.is_empty() { String::new() } else { tr!("；名字相近的：{}", "; similar names: {}", close.join(" ")) };
        Err(tr!("{} 里没有模型 {model}{hint}", "no model {model} in {}{hint}", files.join(", ")))
    }

    /// 把 键=值 里给厂家模型用的收进来
    fn set(&mut self, kv: &[(String, String)]) -> Result<(), String> {
        let get = |k: &str| kv.iter().find(|x| x.0 == k).map(|x| parse_num(&x.1).map_err(|e| format!("{k}=: {e}"))).transpose();
        self.von = get("von")?.ok_or_else(|| tr!("用厂家模型要写 von=，开通时的栅压（V），例如 von=10", "a vendor model needs von=, the gate voltage in the on state, for example von=10"))?;
        self.voff = get("voff")?.unwrap_or(0.0);
        self.temp = get("temp")?.unwrap_or(25.0);
        self.id = get("id")?.unwrap_or(0.0);
        for (k, d) in [("rg", 10.0), ("ld", 5e-9)] {
            let v = get(k)?.unwrap_or_else(|| {
                self.defaults.push(k);
                d
            });
            if k == "rg" { self.rg = v } else { self.ld = v }
        }
        self.rgoff = get("rgoff")?.unwrap_or(self.rg);
        if !(self.von > self.voff && self.rg > 0.0 && self.rgoff > 0.0 && self.ld >= 0.0 && self.id >= 0.0) {
            return Err(tr!("要 von 大于 voff，rg、rgoff 大于 0，ld 不小于 0", "von must be above voff, rg and rgoff positive, and ld not negative"));
        }
        Ok(())
    }

    /// 实例的网表文字。`k` = 开尔文源极接的节点
    pub(super) fn inst(&self, j: usize, d: &str, g: &str, s: &str, k: &str) -> String {
        if self.pins.is_empty() {
            return format!("M{j} {d} {g} {s} {s} {}\n", self.model);
        }
        let (mut w, mut more) = (vec![], String::new());
        for (i, c) in self.pins.iter().enumerate() {
            w.push(match c {
                'd' => d.to_string(),
                'g' => g.into(),
                's' => s.into(),
                'k' => k.into(),
                _ => {
                    let n = format!("x{j}p{i}");
                    more += &if *c == 't' { format!("VT{j}_{i} {n} 0 {}\n", self.temp) } else { format!("RN{j}_{i} {n} 0 1g\n") };
                    n
                }
            });
        }
        format!("X{j} {} {}\n{more}", w.join(" "), self.model)
    }

    /// 栅压 vg 下扫漏源电压；keep(Vds, Id) 返回 false 就停。扫到一半不收敛时前面的点照用，够不够由调用的地方判断
    fn sweep(&self, vg: f64, at: impl IntoIterator<Item = f64>, cap: bool, mut keep: impl FnMut(f64, f64) -> bool) -> Result<Vec<Point>, String> {
        let t = format!("{}\n.include \"{}\"\n.temp {}\nVD d 0 0\nVG g 0 {vg}\n{}", self.model, self.file.display(), self.temp, self.inst(1, "d", "g", "0", "0"));
        let c = net::load_text(&t, Path::new(""))?;
        let k = c.names.iter().position(|n| n == "i(vd)").expect("VD is in the netlist");
        let mut r = vec![];
        let e = Sim::new(c, Opt::default()).sweep("vd", at, cap.then_some(1e6), |v, x, c| {
            r.push((v, -x[k], c.get(k).map_or(0.0, |c| -c)));
            keep(v, -x[k])
        });
        if r.is_empty() { e.map(|_| r) } else { Ok(r) }
    }

    /// 用厂家模型算 ron、vf、rd、Coss 表
    fn extract(&mut self) -> Result<(), String> {
        let n = self.model.clone();
        let (von, voff) = (self.von, self.voff);
        // 静态曲线上电流为 i 处的电压（都取绝对值）
        let at = |r: &[Point], i: f64| -> Option<f64> {
            let k = r.iter().position(|p| p.1.abs() >= i)?;
            let (a, b) = (if k == 0 { (0.0, 0.0, 0.0) } else { r[k - 1] }, r[k]);
            Some((a.0 + (b.0 - a.0) * (i - a.1.abs()) / (b.1.abs() - a.1.abs())).abs())
        };
        let i0 = self.sweep(von, [0.02], false, |_, _| true)?[0].1;
        let off = self.sweep(voff, [0.02], false, |_, _| true)?[0].1;
        if !(i0 > 1e-4 && i0 > 10.0 * off) {
            return Err(tr!("{n}：von={von} V 时导通不了，或 voff={voff} V 时关不断；检查栅压，或用 pins= 写明引脚", "{n} does not turn on at von={von} V, or does not turn off at voff={voff} V; check the gate voltages, or state the pins with pins="));
        }
        let r0 = 0.02 / i0;
        if self.id == 0.0 {
            self.id = 0.3 / r0;
        }
        let id = self.id;
        let less = || tr!("用 id= 给小一点的电流", "give a smaller current with id=");
        let r = self.sweep(von, (1..=100).map(|k| id * r0 * k as f64 / 20.0), false, |_, i| i < id)?;
        self.ron = at(&r, id).ok_or_else(|| tr!("{n}：von={von} V 时到不了 {id:.3} A，{}", "{n} does not reach {id:.3} A at von={von} V; {}", less()))? / id;
        let r = self.sweep(voff, (1..=600).map(|k| -0.02 * k as f64), false, |_, i| i > -id)?;
        let (Some(v1), Some(v2)) = (at(&r, id), at(&r, 0.1 * id)) else {
            return Err(tr!("{n}：反向 12 V 以内到不了 {id:.3} A，{}", "{n} does not conduct {id:.3} A in reverse within 12 V; {}", less()));
        };
        self.rd = (v1 - v2) / (0.9 * id);
        self.vf = v2 - 0.1 * id * self.rd;
        // Coss：电容变得快的地方加点，漏电变大（击穿）就停
        let leak = 1e-3 * id.max(1.0);
        let mut grid: Vec<f64> = [0.1, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0, 75.0, 100.0, 150.0, 200.0, 300.0, 400.0, 500.0, 600.0, 800.0, 1000.0, 1200.0, 1700.0].into();
        for _ in 0..5 {
            let r = self.sweep(voff, grid.iter().copied(), true, |_, i| i < leak)?;
            self.coss = r.iter().filter(|p| p.1 < leak).map(|p| (p.0, p.2)).collect();
            if self.coss.is_empty() || self.coss.iter().any(|p| !(p.1 > 0.0 && p.1.is_finite())) {
                return Err(tr!("{n}：从模型里算不出输出电容", "{n}: the output capacitance cannot be computed from the model"));
            }
            grid = self.coss.iter().map(|p| p.0).collect();
            let mid: Vec<f64> = self.coss.windows(2).filter(|w| (w[0].1 / w[1].1).ln().abs() > 0.5 && w[1].0 - w[0].0 > 0.5).map(|w| 0.5 * (w[0].0 + w[1].0)).collect();
            if mid.is_empty() {
                break;
            }
            grid.extend(mid);
            grid.sort_by(f64::total_cmp);
        }
        Ok(())
    }

    /// 写进网表的参数
    pub fn params(&self) -> Vec<(&'static str, String)> {
        let t: Vec<String> = self.coss.iter().map(|(v, c)| format!("{v}:{:.5}p", c * 1e12)).collect();
        vec![("ron", format!("{:.4e}", self.ron)), ("vf", format!("{:.4e}", self.vf)), ("rd", format!("{:.4e}", self.rd)), ("cossv", t.join(","))]
    }

    pub fn json(&self) -> String {
        let t: Vec<String> = self.coss.iter().map(|(v, c)| format!("[{v},{c:.4e}]")).collect();
        format!(
            "{{\"name\":{},\"model\":{},\"von\":{},\"voff\":{},\"rg\":{},\"rgoff\":{},\"ld\":{:e},\"temp\":{},\"id\":{:.4e},\"ron\":{:.4e},\"vf\":{:.4e},\"rd\":{:.4e},\"cossv\":[{}]}}",
            jstr(&self.name), jstr(&self.model), self.von, self.voff, self.rg, self.rgoff, self.ld, self.temp, self.id, self.ron, self.vf, self.rd, t.join(",")
        )
    }

    /// 给人看的一行
    pub fn summary(&self) -> String {
        let top = self.coss.last().map_or(0.0, |p| p.0);
        let vq = [400.0, 100.0, 48.0, 24.0, 12.0].into_iter().find(|v| *v <= 0.7 * top).unwrap_or(top);
        let (q, _) = crate::nlcap::table_qw(&self.coss, vq);
        tr!("{}：ron {:.2} mΩ，反向 {:.2} V + {:.2} mΩ（按 {:.1} A 取），Coss 表 {} 点到 {top} V，Qoss({vq} V) {:.1} nC", "{}: ron {:.2} mOhm, reverse {:.2} V + {:.2} mOhm (at {:.1} A), Coss table of {} points up to {top} V, Qoss({vq} V) {:.1} nC",
            self.model, self.ron * 1e3, self.vf, self.rd * 1e3, self.id, self.coss.len(), q * 1e9)
    }
}

/// 不经网表直接算一颗（`ohmseek model` 用）
pub fn one(file: &Path, model: &str, kv: &[(String, String)]) -> Result<Dev, String> {
    if let Some((k, _)) = kv.iter().find(|(k, _)| !KEYS[1..].contains(&k.as_str())) {
        return Err(tr!("不认识的键 {k}=（可用的键：{}）", "unknown key {k}= (valid keys: {})", KEYS[1..].join(" ")));
    }
    let file = std::path::absolute(file).unwrap_or(file.into());
    let mut d = Dev::find(model, model, &[file], kv.iter().find(|x| x.0 == "pins").map(|x| x.1.as_str()))?;
    d.set(kv)?;
    d.extract()?;
    Ok(d)
}

/// 网表里引用了厂家模型的 M 改写成普通的 M；行号不变。没有引用时原样返回
pub fn resolve(text: &str, path: &str) -> Result<(String, Vec<Dev>), String> {
    let dir = Path::new(path).parent().unwrap_or(Path::new(""));
    let is_lib = |w: &str| [".lib", ".include", ".inc"].iter().any(|k| w.eq_ignore_ascii_case(k));
    let body = |l: &str| l.split(';').next().unwrap().trim().to_string();
    let mut libs: Vec<PathBuf> = vec![];
    for l in text.lines().map(body) {
        if let Some(w) = l.split_whitespace().next().filter(|w| is_lib(w)) {
            let p = dir.join(l[w.len()..].trim().trim_matches('"'));
            libs.push(std::path::absolute(&p).unwrap_or(p));
        }
    }
    let mut devs: Vec<Dev> = vec![];
    let mut asked: Vec<f64> = vec![]; // 各只管子网表里写的 id=
    let mut out = String::with_capacity(text.len());
    for (ln, raw) in text.lines().enumerate() {
        let l = body(raw);
        let w: Vec<&str> = l.split_whitespace().collect();
        let err = |e: String| tr!("第 {} 行：{}：{e}\n  {l}", "line {}: {}: {e}\n  {l}", ln + 1, w.get(1).unwrap_or(&"?"));
        if w.first().is_some_and(|w| is_lib(w)) {
            out += "*\n";
            continue;
        }
        if !(w.len() > 4 && w[0].eq_ignore_ascii_case("m") && w[4..].iter().any(|t| t.to_ascii_lowercase().starts_with("model="))) {
            out += raw;
            out.push('\n');
            continue;
        }
        let mine = |t: &str| t.split_once('=').map(|(k, v)| (k.to_ascii_lowercase(), v.to_string())).filter(|(k, _)| KEYS.contains(&k.as_str()));
        let kv: Vec<(String, String)> = w[4..].iter().filter_map(|t| mine(t)).collect();
        let rest: Vec<&str> = w[4..].iter().copied().filter(|t| mine(t).is_none()).collect();
        if let Some(i) = (1..kv.len()).find(|&i| kv[..i].iter().any(|x| x.0 == kv[i].0)) {
            let k = &kv[i].0;
            return Err(err(tr!("{k}= 写了两次", "{k}= is given twice")));
        }
        let get = |k: &str| kv.iter().find(|x| x.0 == k).map(|x| x.1.as_str());
        let mut d = Dev::find(w[1], get("model").unwrap_or(""), &libs, get("pins")).map_err(err)?;
        d.set(&kv).map_err(err)?;
        // 同一个模型、同样条件的只算一次
        let key = |d: &Dev| (d.model.clone(), d.file.clone(), d.pins.clone(), [d.von, d.voff, d.temp]);
        let id = d.id;
        match devs.iter().zip(&asked).find(|(x, i)| key(x) == key(&d) && **i == id) {
            Some((x, _)) => (d.id, d.ron, d.vf, d.rd, d.coss) = (x.id, x.ron, x.vf, x.rd, x.coss.clone()),
            None => d.extract().map_err(err)?,
        }
        out += &[&w[..4], &rest[..]].concat().join(" ");
        let own = |k: &str| rest.iter().any(|t| t.to_ascii_lowercase().starts_with(&format!("{k}=")));
        for (k, v) in d.params() {
            if !own(k) && !(k == "cossv" && own("coss")) {
                out += &format!(" {k}={v}");
            }
        }
        out.push('\n');
        devs.push(d);
        asked.push(id);
    }
    Ok(if libs.is_empty() { (text.into(), vec![]) } else { (out, devs) })
}
