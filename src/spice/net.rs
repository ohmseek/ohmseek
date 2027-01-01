// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 网表：读文件、展开 .include / .subckt，把元件变成方程里的条目。语法收厂家模型库的几种常见写法。

use super::expr::{parse, Ast, Builder, Env, Tape};
use std::cell::RefCell;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

/// 报错开头的记号：已经带了行号
const AT: char = '\u{1}';

#[derive(Clone, Debug)]
pub enum Wave {
    Dc(f64),
    Pwl(Vec<(f64, f64)>),
    Pulse { v1: f64, v2: f64, td: f64, tr: f64, tf: f64, pw: f64, per: f64 },
    Sin { vo: f64, va: f64, f: f64, td: f64, df: f64, ph: f64 },
}

impl Wave {
    pub fn at(&self, t: f64) -> f64 {
        match self {
            Wave::Dc(v) => *v,
            Wave::Pwl(p) => {
                let i = p.partition_point(|q| q.0 <= t);
                if i == 0 {
                    p[0].1
                } else if i == p.len() {
                    p[i - 1].1
                } else {
                    let (a, b) = (p[i - 1], p[i]);
                    a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0)
                }
            }
            Wave::Pulse { v1, v2, td, tr, tf, pw, per } => {
                if t < *td {
                    return *v1;
                }
                let x = if *per > 0.0 { (t - td) % per } else { t - td };
                if x < *tr {
                    v1 + (v2 - v1) * x / tr
                } else if x < tr + pw {
                    *v2
                } else if x < tr + pw + tf {
                    v2 + (v1 - v2) * (x - tr - pw) / tf
                } else {
                    *v1
                }
            }
            Wave::Sin { vo, va, f, td, df, ph } => {
                let x = (t - td).max(0.0);
                vo + va * (-x * df).exp() * (std::f64::consts::TAU * f * x + ph.to_radians()).sin()
            }
        }
    }
    /// t 之后的下一个拐点
    pub fn next(&self, t: f64) -> f64 {
        let e = 1e-15 + t.abs() * 1e-12;
        match self {
            Wave::Pwl(p) => p.iter().map(|q| q.0).find(|&x| x > t + e).unwrap_or(f64::INFINITY),
            Wave::Pulse { td, tr, tf, pw, per, .. } => {
                let k = if *per > 0.0 && t > *td { ((t - td) / per).floor() } else { 0.0 };
                for k in [k, k + 1.0] {
                    let b = td + k * per;
                    for x in [b, b + tr, b + tr + pw, b + tr + pw + tf] {
                        if x > t + e {
                            return x;
                        }
                    }
                }
                f64::INFINITY
            }
            _ => f64::INFINITY,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Diode {
    pub p: Option<usize>,
    pub n: Option<usize>,
    pub is: f64,
    pub nvt: f64,
    pub bv: f64,
    pub ibv: f64,
    /// 击穿段的 n·Vt
    pub nvb: f64,
    pub cjo: f64,
    pub vj: f64,
    pub m: f64,
    pub fc: f64,
    pub tt: f64,
}

#[derive(Debug)]
pub enum Charge {
    /// q = C·(vp − vn)
    Cap(Option<usize>, Option<usize>, f64),
    /// q = expr(x)，从 p 流向 n
    Expr(Option<usize>, Option<usize>, usize),
    /// 磁链 = Σ M·i，方程行 v − dφ/dt = 0
    Flux(usize, Vec<(usize, f64)>),
    Diode(usize),
}

#[derive(Default, Debug)]
pub struct Circuit {
    /// 未知量名字：v(节点) 或 i(元件)
    pub names: Vec<String>,
    /// 节点电压（true）还是支路电流
    pub is_v: Vec<bool>,
    /// 常数电导类条目：方程行、未知量、系数
    pub g: Vec<(usize, usize, f64)>,
    /// 从 p 流向 n 的电流 = tapes[k]
    pub isrc: Vec<(Option<usize>, Option<usize>, usize)>,
    /// 支路方程 v(p) − v(n) = tapes[k]（左边在 g 里）
    pub vsrc: Vec<(usize, usize)>,
    pub vw: Vec<(usize, usize)>,
    pub iw: Vec<(Option<usize>, Option<usize>, usize)>,
    pub waves: Vec<(String, Wave, f64)>,
    pub charges: Vec<Charge>,
    pub diodes: Vec<Diode>,
    pub tapes: Vec<Tape>,
    pub tran: Option<(f64, f64, f64)>,
    /// 起始条件：电感支路的电流、两点间的电压
    pub ic_i: Vec<(usize, f64)>,
    pub ic_v: Vec<(Option<usize>, Option<usize>, f64)>,
    pub dc: Option<(String, f64, f64, f64)>,
    pub warn: Vec<String>,
}

pub struct Sub {
    ports: Vec<String>,
    params: Vec<(String, String)>,
    body: Vec<(usize, String)>,
}

#[derive(Default)]
pub struct Lib {
    subs: HashMap<String, Sub>,
}

/// 一层作用域：参数懒求值，函数、模型按名查，找不到往外层找
pub struct Scope<'a> {
    up: Option<&'a Scope<'a>>,
    expr: HashMap<String, String>,
    val: RefCell<HashMap<String, Option<f64>>>,
    funcs: HashMap<String, (Vec<String>, Ast)>,
    models: HashMap<String, (String, Vec<(String, String)>)>,
    prefix: String,
    ports: HashMap<String, Option<usize>>,
    nodes: &'a RefCell<HashMap<String, usize>>,
    branches: &'a RefCell<HashMap<String, usize>>,
    names: &'a RefCell<Vec<(String, bool)>>,
}

impl<'a> Scope<'a> {
    /// 按名找模型：(类型, 参数, 参数该在哪层求值)
    fn model(&self, name: &str) -> Option<(&str, &[(String, String)], &Scope<'a>)> {
        if let Some((t, kv)) = self.models.get(name) {
            return Some((t, kv, self));
        }
        // 外层的生命周期更长，用循环找
        let mut u = self.up?;
        loop {
            if let Some((t, kv)) = u.models.get(name) {
                return Some((t, kv, u));
            }
            u = u.up?;
        }
    }
    pub fn eval(&self, text: &str) -> Result<f64, String> {
        Builder::constant(&parse(text)?, self)
    }
}

impl Env for Scope<'_> {
    fn node(&self, name: &str) -> Result<Option<usize>, String> {
        if name == "0" || name == "gnd" {
            return Ok(None);
        }
        if let Some(&p) = self.ports.get(name) {
            return Ok(p);
        }
        let full = format!("{}{name}", self.prefix);
        let mut m = self.nodes.borrow_mut();
        if let Some(&i) = m.get(&full) {
            return Ok(Some(i));
        }
        let mut n = self.names.borrow_mut();
        n.push((full.clone(), true));
        m.insert(full, n.len() - 1);
        Ok(Some(n.len() - 1))
    }
    fn branch(&self, name: &str) -> Result<usize, String> {
        let full = format!("{}{name}", self.prefix);
        self.branches.borrow().get(&full).copied().ok_or_else(|| tr!("i({name})：没有这个元件，或者它不是电压源、电感", "i({name}): no such element, or it is not a voltage source or an inductor"))
    }
    fn param(&self, name: &str) -> Result<Option<f64>, String> {
        if let Some(v) = self.val.borrow().get(name) {
            return v.map(Some).ok_or_else(|| tr!("参数 {name} 的定义绕成了圈", "parameter {name} is defined in terms of itself"));
        }
        if let Some(t) = self.expr.get(name) {
            self.val.borrow_mut().insert(name.into(), None);
            let v = self.eval(t).map_err(|e| tr!("参数 {name}：{e}", "parameter {name}: {e}"))?;
            self.val.borrow_mut().insert(name.into(), Some(v));
            return Ok(Some(v));
        }
        match self.up {
            Some(u) => u.param(name),
            None => Ok(None),
        }
    }
    fn func(&self, name: &str) -> Option<(Vec<String>, Ast)> {
        self.funcs.get(name).cloned().or_else(|| self.up.and_then(|u| u.func(name)))
    }
}

/// 读模型文件。老模型库常是 Latin-1，有的是带 BOM 的 UTF-16
fn read(path: &Path) -> Result<String, String> {
    let b = std::fs::read(path).map_err(|e| tr!("读 {}：{e}", "cannot read {}: {e}", path.display()))?;
    if let [0xff, 0xfe, r @ ..] = &b[..] {
        return Ok(String::from_utf16_lossy(&r.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect::<Vec<_>>()));
    }
    Ok(String::from_utf8(b).unwrap_or_else(|e| e.into_bytes().iter().map(|&c| c as char).collect()))
}

/// 接好续行，去掉注释，展开 .include；返回 (行号, 小写文本)。`path` 是 `t` 所在的文件，相对路径从它的目录找
fn lines(t: &str, path: &Path, seen: &mut Vec<PathBuf>, top: bool) -> Result<Vec<(usize, String)>, String> {
    if seen.len() > 50 {
        return Err(tr!("include 套得太深", "too many nested includes"));
    }
    seen.push(path.into());
    let mut out: Vec<(usize, String)> = vec![];
    for (i, l) in t.lines().enumerate() {
        let l = l.split(';').next().unwrap_or("").trim();
        if (top && i == 0) || l.is_empty() || l.starts_with('*') {
            continue;
        }
        if let Some(r) = l.strip_prefix('+') {
            if let Some(p) = out.last_mut() {
                p.1.push(' ');
                p.1.push_str(r);
            }
            continue;
        }
        out.push((i + 1, l.to_string()));
    }
    let mut r = vec![];
    for (i, l) in out {
        let low = l.to_lowercase();
        let w = low.split_whitespace().next().unwrap_or("");
        if w == ".include" || w == ".inc" || w == ".lib" {
            let f = l[w.len()..].trim().trim_matches('"');
            let p = Path::new(f);
            let p = if p.is_absolute() { p.to_path_buf() } else { path.parent().unwrap_or(Path::new("")).join(p) };
            r.extend(lines(&read(&p)?, &p, seen, false)?);
        } else {
            r.push((i, low));
        }
    }
    Ok(r)
}

/// 按空白切开，括号、花括号里的不切
fn words(s: &str) -> Vec<String> {
    let (mut r, mut c, mut d) = (vec![], String::new(), 0i32);
    for ch in s.chars() {
        match ch {
            '(' | '{' => d += 1,
            ')' | '}' => d -= 1,
            _ => {}
        }
        if ch.is_whitespace() && d <= 0 {
            if !c.is_empty() {
                r.push(std::mem::take(&mut c));
            }
        } else {
            c.push(ch);
        }
    }
    if !c.is_empty() {
        r.push(c);
    }
    r
}

/// 拆出「名字 = 值」：返回 (第一个名字之前的部分, 名值对)
pub fn pairs(s: &str) -> (String, Vec<(String, String)>) {
    let b = s.as_bytes();
    let mut eq = vec![];
    let mut d = 0i32;
    for (i, &c) in b.iter().enumerate() {
        match c {
            b'(' | b'{' => d += 1,
            b')' | b'}' => d -= 1,
            b'=' if d <= 0 => {
                let prev = if i > 0 { b[i - 1] } else { b' ' };
                if b.get(i + 1) != Some(&b'=') && !b"=<>!".contains(&prev) {
                    let mut e = i;
                    while e > 0 && b[e - 1].is_ascii_whitespace() {
                        e -= 1;
                    }
                    let mut a = e;
                    while a > 0 && (b[a - 1].is_ascii_alphanumeric() || b"_$.".contains(&b[a - 1])) {
                        a -= 1;
                    }
                    if a < e {
                        eq.push((a, e, i + 1));
                    }
                }
            }
            _ => {}
        }
    }
    let head = s[..eq.first().map_or(s.len(), |x| x.0)].trim().to_string();
    let v = (0..eq.len())
        .map(|k| {
            let end = eq.get(k + 1).map_or(s.len(), |x| x.0);
            (s[eq[k].0..eq[k].1].to_string(), s[eq[k].2..end].trim().trim_end_matches(',').trim().to_string())
        })
        .collect();
    (head, v)
}

fn wave(s: &str, sc: &Scope) -> Result<Wave, String> {
    let s = s.trim();
    let args = |k: &str| -> Result<Vec<f64>, String> {
        let t = s[k.len()..].trim().trim_start_matches('(').trim_end_matches(')').replace(',', " ");
        words(&t).iter().map(|x| sc.eval(x)).collect()
    };
    if s.starts_with("pwl") {
        let a = args("pwl")?;
        if a.len() < 2 || a.len() % 2 == 1 {
            return Err(tr!("PWL 要成对的时间和数值", "PWL needs pairs of time and value"));
        }
        let mut p: Vec<(f64, f64)> = a.chunks(2).map(|c| (c[0], c[1])).collect();
        p.dedup_by(|b, a| b.0 <= a.0);
        return Ok(Wave::Pwl(p));
    }
    if s.starts_with("pulse") {
        let a = args("pulse")?;
        let g = |i: usize, d: f64| a.get(i).copied().unwrap_or(d);
        return Ok(Wave::Pulse { v1: g(0, 0.0), v2: g(1, 0.0), td: g(2, 0.0), tr: g(3, 1e-9).max(1e-12), tf: g(4, 1e-9).max(1e-12), pw: g(5, 1e30), per: g(6, 0.0) });
    }
    if s.starts_with("sin") {
        let a = args(if s.starts_with("sine") { "sine" } else { "sin" })?;
        let g = |i: usize| a.get(i).copied().unwrap_or(0.0);
        return Ok(Wave::Sin { vo: g(0), va: g(1), f: g(2), td: g(3), df: g(4), ph: g(5) });
    }
    // DC 值，后面可能还有 AC 1 或波形
    let w = words(s);
    let mut dc = 0.0;
    let mut i = 0;
    while i < w.len() {
        match w[i].as_str() {
            "dc" => {
                dc = sc.eval(w.get(i + 1).ok_or_else(|| tr!("DC 后面缺数值", "a value is missing after DC"))?)?;
                i += 2;
            }
            "ac" => i += 1 + usize::from(w.get(i + 1).is_some()),
            x if ["pwl", "pulse", "sin"].iter().any(|k| x.starts_with(k)) => return wave(&w[i..].join(" "), sc),
            x => {
                dc = sc.eval(x)?;
                i += 1;
            }
        }
    }
    Ok(Wave::Dc(dc))
}

/// 结电势、零偏结电容随温度（SPICE 标准式）
pub fn junction(vj: f64, m: f64, cj: f64, t: f64, t0: f64) -> (f64, f64) {
    let e = |t: f64| 1.16 - 7.02e-4 * t * t / (t + 1108.0);
    let v = vj * t / t0 - 3.0 * 8.617333e-5 * t * (t / t0).ln() - e(t0) * t / t0 + e(t);
    (v, cj * (1.0 + m * (4e-4 * (t - t0) + 1.0 - v / vj)))
}

pub struct Flat<'a> {
    lib: &'a Lib,
    pub c: RefCell<Circuit>,
    nodes: RefCell<HashMap<String, usize>>,
    branches: RefCell<HashMap<String, usize>>,
    names: RefCell<Vec<(String, bool)>>,
    pub temp: f64,
    inductors: RefCell<HashMap<String, (usize, f64)>>,
}

impl<'a> Flat<'a> {
    fn scope<'s>(&'s self, up: Option<&'s Scope<'s>>, prefix: String, body: &[(usize, String)]) -> Result<Scope<'s>, String> {
        let mut s = Scope {
            up,
            expr: HashMap::new(),
            val: RefCell::default(),
            funcs: HashMap::new(),
            models: HashMap::new(),
            prefix,
            ports: HashMap::new(),
            nodes: &self.nodes,
            branches: &self.branches,
            names: &self.names,
        };
        for (n, l) in body {
            let w = l.split_whitespace().next().unwrap_or("");
            let rest = l[w.len()..].trim();
            let at = |e: String| tr!("第 {n} 行：{e}", "line {n}: {e}");
            match w {
                ".param" | ".params" => s.expr.extend(pairs(rest).1),
                ".func" | ".function" => {
                    let (a, b) = (rest.find('(').ok_or_else(|| at(tr!("函数定义缺左括号", "'(' expected in the function definition")))?, rest.find(')').ok_or_else(|| at(tr!("函数定义缺右括号", "')' expected in the function definition")))?);
                    let ps = rest[a + 1..b].split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect();
                    let body = rest[b + 1..].trim().trim_start_matches('=');
                    s.funcs.insert(rest[..a].trim().into(), (ps, parse(body).map_err(at)?));
                }
                ".model" => {
                    let t = rest.replacen('(', " ", 1);
                    let t = t.trim_end().trim_end_matches(')');
                    let (h, mut p) = pairs(t);
                    let h = words(&h);
                    if h.len() >= 2 {
                        // 没写等号的标志（VDMOS 的 pchan），在最前面或夹在参数中间
                        for k in ["pchan", "nchan"] {
                            let mut hit = h[2..].iter().any(|x| x == k);
                            for (_, v) in &mut p {
                                if v.split_whitespace().any(|x| x == k) {
                                    hit = true;
                                    *v = v.replace(k, "").trim().into();
                                }
                            }
                            if hit {
                                p.push((k.into(), "1".into()));
                            }
                        }
                        s.models.insert(h[0].clone(), (h[1].clone(), p));
                    }
                }
                _ => {}
            }
        }
        Ok(s)
    }

    fn new_branch(&self, sc: &Scope, name: &str) -> usize {
        let full = format!("{}{name}", sc.prefix);
        let mut n = self.names.borrow_mut();
        n.push((full.clone(), false));
        self.branches.borrow_mut().insert(full, n.len() - 1);
        n.len() - 1
    }

    pub fn tape(&self, text: &str, sc: &Scope) -> Result<usize, String> {
        let a = parse(text)?;
        let mut b = Builder::default();
        let i = b.lower(&a, sc, &HashMap::new())?;
        let t = b.finish(i);
        let c = &mut self.c.borrow_mut().tapes;
        c.push(t);
        Ok(c.len() - 1)
    }

    /// 支路方程左边：v(p) − v(n)，以及电流进节点方程
    fn stamp_branch(&self, p: Option<usize>, n: Option<usize>, k: usize) {
        let g = &mut self.c.borrow_mut().g;
        for (x, s) in [(p, 1.0), (n, -1.0)] {
            if let Some(x) = x {
                g.push((x, k, s));
                g.push((k, x, s));
            }
        }
    }

    pub fn resistor(&self, p: Option<usize>, n: Option<usize>, r: f64) {
        // 阻值很小的按支路电流列方程：写成电导的话，节点电压的末位误差（1e-15 V）乘上 1e7 S
        // 就是 1e-8 A 的假电流，灌进寄生电感，步长小时迭代永远到不了容差
        if r.abs() < 1e-3 {
            let k = {
                let mut n = self.names.borrow_mut();
                let k = n.len();
                n.push((format!("r#{k}"), false));
                k
            };
            self.stamp_branch(p, n, k);
            self.c.borrow_mut().g.push((k, k, -r));
            return;
        }
        let y = 1.0 / r;
        let g = &mut self.c.borrow_mut().g;
        for (a, b, s) in [(p, p, y), (n, n, y), (p, n, -y), (n, p, -y)] {
            if let (Some(a), Some(b)) = (a, b) {
                g.push((a, b, s));
            }
        }
    }

    /// MOS LEVEL 1 / 3 的静态电流（厂家简化模型用它当沟道），写成公式交给同一套求导。
    /// 沟道电容按 SPICE 默认值只有 1e-16 F 量级，不算；模型里写了会影响结果的其他参数就报错，不悄悄忽略。
    fn mosfet(&self, sc: &Scope, w: &[String], l: &str) -> Result<(), String> {
        let n = |i: usize| w.get(i).map(String::as_str).ok_or_else(|| tr!("M 元件要写 漏 栅 源 衬底 模型名", "an M element needs drain, gate, source, bulk and a model name"));
        let (d, g, s, b, m) = (n(1)?, n(2)?, n(3)?, n(4)?, n(5)?);
        let (ty, kv, ms) = sc.model(m).ok_or_else(|| tr!("没有模型 {m}", "no model {m}"))?;
        let pol = match ty {
            "nmos" => 1.0,
            "pmos" => -1.0,
            _ => return Err(tr!("还不支持 {ty} 类模型", "models of type {ty} are not supported yet")),
        };
        const KNOWN: [&str; 15] = ["level", "kp", "vto", "lambda", "theta", "vmax", "eta", "uo", "u0", "is", "tox", "rd", "rs", "tnom", "phi"];
        for (k, v) in kv {
            if !KNOWN.contains(&k.as_str()) && ms.eval(v)? != 0.0 {
                return Err(tr!("模型 {m} 用了还不支持的参数 {k}", "model {m} uses parameter {k}, which is not supported yet"));
            }
        }
        let q = |k: &str, d: f64| -> Result<f64, String> { kv.iter().find(|(x, _)| x == k).map_or(Ok(d), |x| ms.eval(&x.1)) };
        let inst = pairs(l).1;
        let p = |k: &str, d: f64| -> Result<f64, String> { inst.iter().find(|(x, _)| x == k).map_or(Ok(d), |x| sc.eval(&x.1)) };
        let (wd, len, mult) = (p("w", 1e-4)?, p("l", 1e-4)?, p("m", 1.0)?);
        let (t, t0) = (self.temp + 273.15, q("tnom", 27.0)? + 273.15);
        let r4 = (t / t0).powf(1.5);
        let eg = |t: f64| 1.16 - 7.02e-4 * t * t / (t + 1108.0);
        let (kq, phi) = (8.617333e-5, q("phi", 0.6)?);
        let phit = phi * t / t0 - 3.0 * kq * t * (t / t0).ln() - eg(t0) * t / t0 + eg(t);
        let vto = pol * q("vto", 0.0)? + 0.5 * (eg(t0) - eg(t)) + 0.5 * (phit - phi);
        let beta = q("kp", 2e-5)? / r4 * wd / len * mult;
        let level = q("level", 1.0)?;
        let (mut di, mut si) = (sc.node(d)?, sc.node(s)?);
        let (mut dn, mut sn) = (d.to_string(), s.to_string());
        for (k, y, nm) in [("rd", &mut di, &mut dn), ("rs", &mut si, &mut sn)] {
            let v = q(k, 0.0)?;
            if v > 0.0 {
                *nm = format!("{}_{k}", w[0]);
                let o = *y;
                *y = sc.node(nm)?;
                self.resistor(o, *y, v);
            }
        }
        let ids = |gs: &str, ds: &str| -> Result<String, String> {
            Ok(if level == 1.0 {
                let vo = format!("({gs}-({vto:e}))");
                let x = format!("min({ds},{vo})");
                format!("(({vo}>0)?({beta:e}*(1+{:e}*{ds})*({vo}-0.5*{x})*{x}):0)", q("lambda", 0.0)?)
            } else {
                let cox = 3.9 * 8.854214871e-12 / q("tox", 1e-7)?;
                let sig = q("eta", 0.0)? * 8.15e-22 / (cox * len * len * len);
                let vo = format!("({gs}-({vto:e})+{sig:e}*{ds})");
                let fg = format!("(1+{:e}*max({vo},0))", q("theta", 0.0)?);
                let (vmax, uo) = (q("vmax", 0.0)?, q("uo", q("u0", 600.0)?)? * 1e-4 / r4);
                let (sat, fd) = if vmax > 0.0 {
                    let c = format!("({:e}*{fg})", len * vmax / uo);
                    (format!("({vo}+{c}-sqrt({vo}*{vo}+{c}*{c}))"), c)
                } else {
                    (vo.clone(), String::new())
                };
                let x = format!("min({ds},{sat})");
                let k = if fd.is_empty() { "1".into() } else { format!("(1+{x}/{fd})") };
                format!("(({vo}>0)?({beta:e}*({vo}-0.5*{x})*{x}/{fg}/{k}):0)")
            })
        };
        if level != 1.0 && level != 3.0 {
            return Err(tr!("模型 {m}：还不支持 MOS LEVEL={level}", "model {m}: MOS LEVEL={level} is not supported yet"));
        }
        let v = |a: &str, b: &str| if pol > 0.0 { format!("v({a},{b})") } else { format!("v({b},{a})") };
        let (ds, sd) = (v(&dn, &sn), v(&sn, &dn));
        let text = format!("({ds}>=0)?{}:(-{})", ids(&v(g, &sn), &ds)?, ids(&v(g, &dn), &sd)?);
        let t_ = self.tape(&if pol > 0.0 { text } else { format!("-({text})") }, sc)?;
        let bn = sc.node(b)?;
        let c = &mut self.c.borrow_mut();
        c.isrc.push((di, si, t_));
        // 衬底到漏、源的两个结
        let is = q("is", 1e-14)? * mult * (eg(t0) / (kq * t0) - eg(t) / (kq * t)).exp();
        for y in [di, si] {
            if y != bn {
                let (p, n) = if pol > 0.0 { (bn, y) } else { (y, bn) };
                c.diodes.push(Diode { p, n, is, nvt: kq * t, bv: f64::INFINITY, ibv: 1e-3, nvb: kq * t, cjo: 0.0, vj: 1.0, m: 0.5, fc: 0.5, tt: 0.0 });
                let k = c.diodes.len() - 1;
                c.charges.push(Charge::Diode(k));
            }
        }
        Ok(())
    }

    fn expand(&self, sc: &Scope, body: &[(usize, String)], depth: usize) -> Result<(), String> {
        if depth > 30 {
            return Err(tr!("子电路套得太深", "subcircuits are nested too deeply"));
        }
        // 电流要能被前面的公式引用：先给电压源、电感、受控电压源编号
        for (_, l) in body {
            let name = l.split_whitespace().next().unwrap_or("");
            let isv = name.starts_with('b') && pairs(l).1.iter().any(|(k, _)| k == "v");
            if name.starts_with(['v', 'l', 'e', 'h']) || isv {
                self.new_branch(sc, name);
            }
        }
        for (n, l) in body {
            self.element(sc, l, depth).map_err(|e| {
                // 里层子电路的报错已经带行号，用一个控制字符记着，不再套一层
                let w = l.split_whitespace().next().unwrap_or("");
                if e.starts_with(AT) { e } else { format!("{AT}{}", tr!("第 {n} 行 {w}：{e}", "line {n} {w}: {e}")) }
            })?;
        }
        Ok(())
    }

    fn element(&self, sc: &Scope, l: &str, depth: usize) -> Result<(), String> {
        let w = words(l);
        let name = w[0].as_str();
        let node = |i: usize| -> Result<Option<usize>, String> { sc.node(w.get(i).ok_or_else(|| tr!("节点不够", "not enough nodes"))?) };
        let after = |i: usize| -> &str {
            // 第 i 个词开始的原文
            let mut r = l;
            for x in &w[..i] {
                r = r[r.find(x.as_str()).unwrap_or(0) + x.len()..].trim_start();
            }
            r
        };
        let tc = |kv: &[(String, String)]| -> Result<f64, String> {
            let Some((_, v)) = kv.iter().find(|(k, _)| k == "tc" || k == "tc1") else { return Ok(1.0) };
            let p: Vec<f64> = v.split([',', ' ']).filter(|x| !x.is_empty()).map(|x| sc.eval(x)).collect::<Result<_, _>>()?;
            let dt = self.temp - 27.0;
            Ok(1.0 + p.first().unwrap_or(&0.0) * dt + p.get(1).unwrap_or(&0.0) * dt * dt)
        };
        match name.as_bytes()[0] {
            b'.' => match name {
                ".ic" => {
                    // .ic v(a)=5 v(a,b)=2 i(l1)=3
                    let mut r = after(1);
                    while !r.is_empty() {
                        let bad = || tr!("看不懂 .ic：写成 .ic v(节点)=5 i(电感)=3", "cannot parse .ic: write .ic v(node)=5 i(inductor)=3");
                        let (k, rest) = r.split_once('=').ok_or_else(bad)?;
                        let rest = rest.trim_start();
                        let end = if rest.starts_with('{') { rest.find('}').map_or(rest.len(), |i| i + 1) } else { rest.find([' ', '\t', ',']).unwrap_or(rest.len()) };
                        let v = sc.eval(&rest[..end])?;
                        let k: String = k.split_whitespace().collect();
                        let arg = |p: &str| k.strip_prefix(p).and_then(|x| x.strip_suffix(')'));
                        if let Some(x) = arg("v(") {
                            let (p, n) = x.split_once(',').unwrap_or((x, "0"));
                            let (p, n) = (sc.node(p)?, sc.node(n)?);
                            self.c.borrow_mut().ic_v.push((p, n, v));
                        } else if let Some(x) = arg("i(").filter(|x| x.starts_with('l')) {
                            let b = sc.branch(x)?;
                            self.c.borrow_mut().ic_i.push((b, v));
                        } else {
                            return Err(bad());
                        }
                        r = rest[end..].trim_start_matches([' ', '\t', ',']);
                    }
                }
                ".param" | ".params" | ".func" | ".function" | ".model" | ".ends" | ".end" | ".options" | ".option" | ".temp" | ".tran" | ".dc" | ".backanno" | ".save" | ".probe" | ".global" => {}
                _ => self.c.borrow_mut().warn.push(tr!("没处理的语句 {name}", "statement {name} is ignored")),
            },
            b'r' => {
                let (p, n) = (node(1)?, node(2)?);
                let (h, kv) = pairs(after(3));
                let v = if h.is_empty() { kv.iter().find(|(k, _)| k == "r").map(|x| x.1.clone()).ok_or_else(|| tr!("缺阻值", "the resistance is missing"))? } else { h };
                let r = sc.eval(&v)? * tc(&kv)?;
                self.resistor(p, n, r);
            }
            b'c' => {
                let (p, n) = (node(1)?, node(2)?);
                let (h, kv) = pairs(after(3));
                if let Some((_, q)) = kv.iter().find(|(k, _)| k == "q") {
                    let t = self.tape(q, sc)?;
                    self.c.borrow_mut().charges.push(Charge::Expr(p, n, t));
                } else {
                    let v = if h.is_empty() { kv.iter().find(|(k, _)| k == "c").map(|x| x.1.clone()).ok_or_else(|| tr!("缺容值", "the capacitance is missing"))? } else { h };
                    self.c.borrow_mut().charges.push(Charge::Cap(p, n, sc.eval(&v)?));
                }
                if let Some((_, v)) = kv.iter().find(|(k, _)| k == "ic") {
                    self.c.borrow_mut().ic_v.push((p, n, sc.eval(v)?));
                }
            }
            b'l' => {
                let (p, n) = (node(1)?, node(2)?);
                let k = sc.branch(name)?;
                let (h, kv) = pairs(after(3));
                let v = sc.eval(&h)?;
                self.stamp_branch(p, n, k);
                if let Some((_, r)) = kv.iter().find(|(k, _)| k == "rser") {
                    self.c.borrow_mut().g.push((k, k, -sc.eval(r)?));
                }
                if let Some((_, i)) = kv.iter().find(|(k, _)| k == "ic") {
                    self.c.borrow_mut().ic_i.push((k, sc.eval(i)?));
                }
                self.inductors.borrow_mut().insert(format!("{}{name}", sc.prefix), (k, v));
                self.c.borrow_mut().charges.push(Charge::Flux(k, vec![(k, v)]));
            }
            b'k' => {
                let t = self.inductors.borrow();
                let g = |i: usize| w.get(i).and_then(|x| t.get(&format!("{}{x}", sc.prefix))).copied().ok_or_else(|| tr!("K 里的电感要写在 K 前面", "the inductors of a K element must come before it"));
                let ((a, la), (b, lb)) = (g(1)?, g(2)?);
                let m = sc.eval(after(3))? * (la * lb).sqrt();
                for c in &mut self.c.borrow_mut().charges {
                    if let Charge::Flux(r, v) = c {
                        if *r == a {
                            v.push((b, m));
                        } else if *r == b {
                            v.push((a, m));
                        }
                    }
                }
            }
            b'v' | b'i' => {
                let (p, n) = (node(1)?, node(2)?);
                let wv = wave(after(3), sc)?;
                let c = &self.c;
                c.borrow_mut().waves.push((format!("{}{name}", sc.prefix), wv, 0.0));
                let k = c.borrow().waves.len() - 1;
                if name.starts_with('v') {
                    let b = sc.branch(name)?;
                    self.stamp_branch(p, n, b);
                    c.borrow_mut().vw.push((b, k));
                } else {
                    c.borrow_mut().iw.push((p, n, k));
                }
            }
            b'e' | b'g' | b'b' => {
                let (p, n) = (node(1)?, node(2)?);
                let rest = after(3);
                let (h, kv) = pairs(rest);
                let pick = |k: &str| kv.iter().find(|(x, _)| x == k).map(|x| x.1.clone());
                let first = name.as_bytes()[0];
                let (is_v, text) = if first == b'b' {
                    if let Some(t) = pick("i") {
                        (false, t)
                    } else {
                        (true, pick("v").ok_or_else(|| tr!("B 源要写 I= 或 V=", "a B source needs I= or V="))?)
                    }
                } else if h.starts_with("value") || pick("value").is_some() {
                    (first == b'e', pick("value").unwrap_or_else(|| h["value".len()..].trim().to_string()))
                } else if h.starts_with("poly") || h.starts_with("table") || h.starts_with("laplace") || h.starts_with("freq") {
                    return Err(tr!("还不支持 {} 写法", "the {} form is not supported yet", words(&h)[0]));
                } else {
                    let q = words(&h);
                    if q.len() != 3 {
                        return Err(tr!("受控源要写 VALUE={{公式}}，或 控制正 控制负 增益", "write a controlled source as VALUE={{expression}}, or as positive control node, negative control node, gain"));
                    }
                    (first == b'e', format!("({})*v({},{})", q[2], q[0], q[1]))
                };
                let t = self.tape(&text, sc)?;
                if is_v {
                    let b = sc.branch(name)?;
                    self.stamp_branch(p, n, b);
                    self.c.borrow_mut().vsrc.push((b, t));
                } else {
                    self.c.borrow_mut().isrc.push((p, n, t));
                }
                if let Some(r) = pick("rpar") {
                    self.resistor(p, n, sc.eval(&r)?);
                }
                if let Some(x) = pick("cpar") {
                    let x = sc.eval(&x)?;
                    self.c.borrow_mut().charges.push(Charge::Cap(p, n, x));
                }
            }
            b'd' => {
                let (p, n) = (node(1)?, node(2)?);
                let m = w.get(3).ok_or_else(|| tr!("二极管缺模型名", "the diode needs a model name"))?;
                let (ty, kv, ms) = sc.model(m).ok_or_else(|| tr!("没有模型 {m}", "no model {m}"))?;
                if ty != "d" {
                    return Err(tr!("模型 {m} 是 {ty}，不是二极管", "model {m} is of type {ty}, not a diode"));
                }
                let area = match w.get(4) {
                    Some(a) if !a.contains('=') => sc.eval(a)?,
                    _ => 1.0,
                };
                let g = |k: &str, d: f64| -> Result<f64, String> { kv.iter().find(|(x, _)| x == k).map_or(Ok(d), |x| ms.eval(&x.1)) };
                let t = self.temp + 273.15;
                let (t0, kq) = (g("tnom", 27.0)? + 273.15, 8.617333e-5);
                let (nn, eg, xti) = (g("n", 1.0)?, g("eg", 1.11)?, g("xti", 3.0)?);
                let is = g("is", 1e-14)? * area * ((t / t0 - 1.0) * eg / (nn * kq * t)).exp() * (t / t0).powf(xti / nn);
                let dt = t - t0;
                let rs = g("rs", 0.0)? / area * (1.0 + g("trs1", 0.0)? * dt + g("trs2", 0.0)? * dt * dt);
                let mut a = p;
                if rs > 0.0 {
                    a = sc.node(&format!("{name}#rs"))?;
                    self.resistor(p, a, rs);
                }
                // 结电势、结电容随温度（SPICE 标准式）
                let (vj, m, cj) = (g("vj", 1.0)?, g("m", 0.5)?, g("cjo", g("cj0", 0.0)?)? * area);
                let (vjt, cjt) = junction(vj, m, cj, t, t0);
                let d = Diode { p: a, n, is, nvt: nn * kq * t, bv: g("bv", f64::INFINITY)?, ibv: g("ibv", 1e-3)?, nvb: kq * t * g("nbv", nn)?, cjo: cjt, vj: vjt, m, fc: g("fc", 0.5)?, tt: g("tt", 0.0)? };
                let c = &mut self.c.borrow_mut();
                c.diodes.push(d);
                let k = c.diodes.len() - 1;
                c.charges.push(Charge::Diode(k));
            }
            b'x' => {
                let (h, mut kv) = pairs(&l[name.len()..]);
                let h = h.trim_end_matches("params:");
                let mut t = words(h);
                let sub = t.pop().ok_or_else(|| tr!("缺子电路名", "the subcircuit name is missing"))?;
                let s = self.lib.subs.get(&sub).ok_or_else(|| tr!("没有子电路 {sub}", "no subcircuit {sub}"))?;
                if t.len() != s.ports.len() {
                    return Err(tr!("子电路 {sub} 有 {} 个脚，这里接了 {} 个", "subcircuit {sub} has {} pins, {} are connected here", s.ports.len(), t.len()));
                }
                let mut inner = self.scope(Some(sc), format!("{}{name}.", sc.prefix), &s.body)?;
                // 子电路里只看得到全局的，不该看到调用者的局部参数；函数和模型同理
                let mut g = sc;
                while let Some(u) = g.up {
                    g = u;
                }
                inner.up = Some(g);
                for (k, v) in &s.params {
                    inner.expr.entry(k.clone()).or_insert_with(|| v.clone());
                }
                for (k, v) in kv.drain(..) {
                    let v = sc.eval(&v).map_err(|e| tr!("参数 {k}：{e}", "parameter {k}: {e}"))?;
                    inner.val.borrow_mut().insert(k, Some(v));
                }
                for (q, x) in s.ports.iter().zip(&t) {
                    inner.ports.insert(q.clone(), sc.node(x)?);
                }
                self.expand(&inner, &s.body, depth + 1).map_err(|e| format!("{AT}{}", tr!("子电路 {sub} {}", "subcircuit {sub} {}", e.trim_start_matches(AT))))?;
            }
            // VDMOS 写三个脚或四个脚（衬底不用）都行
            b'm' => match w[1..].iter().skip(3).take(2).find_map(|m| sc.model(m)) {
                Some(("vdmos", kv, ms)) => super::vdmos::add(self, sc, &w, l, kv, ms)?,
                _ => self.mosfet(sc, &w, l)?,
            },
            b'q' | b'j' | b's' | b'w' | b't' | b'f' | b'h' | b'a' => return Err(tr!("还不支持 {} 类元件", "{} elements are not supported yet", &name[..1].to_uppercase())),
            _ => return Err(tr!("不认识的元件", "unknown element")),
        }
        Ok(())
    }
}

pub fn load(path: &str) -> Result<Circuit, String> {
    load_text(&read(Path::new(path))?, Path::new(path))
}

/// 模型文件里有什么：(名字, 类型；子电路是空的, 子电路的引脚)，都是小写
pub fn catalog(path: &Path) -> Result<Vec<(String, String, Vec<String>)>, String> {
    let (mut r, mut depth) = (vec![], 0);
    for (_, l) in lines(&read(path)?, path, &mut vec![], false)? {
        let (h, _) = pairs(&l.replacen('(', " ", usize::from(l.starts_with(".model"))));
        let w = words(h.trim_end().trim_end_matches("params:"));
        match w.first().map(String::as_str) {
            Some(".subckt") if w.len() > 1 => {
                if depth == 0 {
                    r.push((w[1].clone(), String::new(), w[2..].to_vec()));
                }
                depth += 1;
            }
            Some(".ends") => depth -= 1,
            Some(".model") if depth == 0 && w.len() > 2 => r.push((w[1].clone(), w[2].clone(), vec![])),
            _ => {}
        }
    }
    Ok(r)
}

/// 网表正文（第一行是标题）；`path` 用来找 .include 的相对路径
pub fn load_text(text: &str, path: &Path) -> Result<Circuit, String> {
    build(text, path).map_err(|e| e.trim_start_matches(AT).into())
}

fn build(text: &str, path: &Path) -> Result<Circuit, String> {
    let all = lines(text, path, &mut vec![], true)?;
    let mut lib = Lib::default();
    let (mut top, mut cur): (Vec<(usize, String)>, Vec<(String, Sub)>) = (vec![], vec![]);
    let mut skip = false;
    for (i, l) in all {
        let w = l.split_whitespace().next().unwrap_or("").to_string();
        if w == ".control" {
            skip = true;
        }
        if skip {
            skip = w != ".endc";
            continue;
        }
        if w == ".subckt" {
            let (h, mut p) = pairs(&l[w.len()..]);
            let h = h.trim_end().trim_end_matches("params:");
            let mut t = words(h);
            if t.is_empty() {
                return Err(tr!("第 {i} 行：.subckt 缺名字", "line {i}: .subckt needs a name"));
            }
            let n = t.remove(0);
            p.retain(|(k, _)| !k.is_empty());
            cur.push((n, Sub { ports: t, params: p, body: vec![] }));
        } else if w == ".ends" {
            let (n, s) = cur.pop().ok_or_else(|| tr!("第 {i} 行：多余的 .ends", "line {i}: .ends without .subckt"))?;
            lib.subs.entry(n).or_insert(s);
        } else if let Some((_, s)) = cur.last_mut() {
            s.body.push((i, l));
        } else {
            top.push((i, l));
        }
    }
    let mut temp = 27.0;
    for (_, l) in &top {
        if let Some(t) = l.strip_prefix(".temp") {
            temp = t.trim().parse().map_err(|_| tr!("看不懂 .temp", "cannot parse .temp"))?;
        }
    }
    let f = Flat { lib: &lib, c: RefCell::default(), nodes: RefCell::default(), branches: RefCell::default(), names: RefCell::default(), temp, inductors: RefCell::default() };
    let mut g = f.scope(None, String::new(), &top)?;
    for (k, v) in [("temp", temp), ("gmin", 1e-12)] {
        g.expr.entry(k.into()).or_insert(format!("{v}"));
    }
    f.expand(&g, &top, 0)?;
    let (mut tran, mut dc) = (None, None);
    for (_, l) in &top {
        let w = words(l);
        if w[0] == ".tran" {
            if w.iter().any(|x| x == "uic") {
                f.c.borrow_mut().warn.push(tr!("uic：没写 ic= 的电容、电感从静态工作点起，不当成 0", "uic: capacitors and inductors without ic= start from the operating point, not from zero"));
            }
            let v: Vec<f64> = w[1..].iter().filter(|x| *x != "uic" && *x != "startup").map(|x| g.eval(x)).collect::<Result<_, _>>()?;
            let (stop, start) = if v.len() == 1 { (v[0], 0.0) } else { (v[1], v.get(2).copied().unwrap_or(0.0)) };
            tran = Some((stop, start, v.get(3).copied().unwrap_or(stop / 50.0)));
        } else if w[0] == ".dc" && w.len() >= 5 {
            dc = Some((w[1].clone(), g.eval(&w[2])?, g.eval(&w[3])?, g.eval(&w[4])?));
        }
    }
    drop(g);
    let mut c = f.c.into_inner();
    (c.tran, c.dc) = (tran, dc);
    for (n, v) in f.names.into_inner() {
        c.names.push(format!("{}({n})", if v { "v" } else { "i" }));
        c.is_v.push(v);
    }
    Ok(c)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn splitting() {
        let (h, p) = pairs("x1 a b sub params: a={1 + 2} b = 3k c=if(a==1,2,3)");
        assert_eq!(h, "x1 a b sub params:");
        assert_eq!(p, [("a".into(), "{1 + 2}".into()), ("b".into(), "3k".into()), ("c".into(), "if(a==1,2,3)".into())]);
        assert_eq!(words("e1 a b value {v(a, b) + 1}"), ["e1", "a", "b", "value", "{v(a, b) + 1}"]);
    }
}
