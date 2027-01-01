// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 电路图数据：网表是唯一事实源，`.layout` 文件只存位置和走线。
//!
//! 网页上的电路图由解析后的网表（[`Circuit::parts`]）生成，不是另画的一张图。布局文件和网表同名（`x.cir` ↔ `x.layout`）：
//!
//! ```text
//! # 注释
//! at Q1 8 4 v          元件中心 x y（格）、朝向：v = 第 1 脚在上，-v = 第 1 脚在下，h = 第 1 脚在左，-h = 第 1 脚在右
//! wire sw 8,6 8,8      节点 sw 的一段走线（折线，可以有斜线段；不相连的线可以交叉）
//! ```
//!
//! 两脚元件长 4 格。变压器只有 v：原边在左（脚距 4 格），副边在右、从上到下（每绕组 3 格，间隔 2 格）。
//!
//! 朝向后面可以再写画法（只影响显示）：
//!
//! ```text
//! at T 8 4 v flip=2,3 mirror   变压器：第 2、3 绕组上下翻（同名端在下；1 = 原边）；mirror = 原边在右
//! at T 8 4 v left=3          第 3 绕组和原边画在同一侧，排在原边下面（隔 2 格），如正激的去磁绕组；可以和 flip 合用
//! at T 8 4 h coupled=12      两个绕组画成两只横放的耦合电感，中心相距 12 格，(8,4) 在正中；原边在左，各自第 1 脚在左（flip 对调），
//!                              上方用虚线连起来表示同一磁芯
//! at U1 8 4 h opamp            受控电压源画成运放：表达式要是 增益*v(正,负) 这样的一项，负端接地。
//!                              朝向是信号方向：h 输出在右，-h 在左，v 在下，-v 在上。输出脚离中心 2 格；
//!                              两个输入脚在另一头 2 格处、相距 2 格，h、-h 时反相端在上，再写 flip 就对调
//! at S1 8 4 v gated            开关画成绝缘栅的可控开关，不画机械触点
//! ```
//!
//! 布局和网表对不上时以网表为准：
//! - 走线碰到别的节点的引脚或走线，或节点不存在：这段不画，并给出提示；
//! - 布局里没有的元件：排在图的下方；
//! - 同一节点没有用线连到一起的几部分：各标节点名（同名 = 相连），地画地符号。
//!
//! 没有布局文件也能看：元件排成几行，引脚全用节点名标注。

use crate::circuit::{Circuit, Part};
use crate::trace::jstr;
use std::collections::HashMap;

type Pt = (f64, f64);

fn same(a: Pt, b: Pt) -> bool {
    (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6
}

/// p 在线段 ab 上（含端点）
fn on_seg(p: Pt, a: Pt, b: Pt) -> bool {
    let within = |v: f64, x: f64, y: f64| v >= x.min(y) - 1e-6 && v <= x.max(y) + 1e-6;
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let off = (dx * (p.1 - a.1) - dy * (p.0 - a.0)).abs(); // 到直线的距离 × 线段长
    within(p.0, a.0, b.0) && within(p.1, a.1, b.1) && off <= 1e-6 * dx.hypot(dy).max(1e-6)
}

fn on_wire(p: Pt, w: &[Pt]) -> bool {
    w.windows(2).any(|s| on_seg(p, s[0], s[1]))
}

/// 一个元件的摆法
struct Place {
    at: Pt,
    dir: String,
    /// 上下翻的绕组（0 = 原边）；运放：非空 = 两个输入对调
    flip: Vec<usize>,
    mirror: bool,
    /// 和原边画在同一侧的副边绕组
    left: Vec<usize>,
    /// 画成两只横放的耦合电感：中心距，0 = 不是
    gap: f64,
    /// 画法：`opamp`、`gated` 或空
    style: &'static str,
}

impl Place {
    fn new(at: Pt, dir: &str) -> Place {
        Place { at, dir: dir.into(), flip: vec![], mirror: false, left: vec![], gap: 0.0, style: "" }
    }
}

/// `增益*v(正,负)`、`增益*v(正)`、`-增益*v(负)` → (同相端, 反相端) 的节点名；别的写法返回 None
fn opamp_inputs(ex: &str) -> Option<(String, String)> {
    let s: String = ex.chars().filter(|c| !c.is_whitespace()).collect();
    let (mut neg, s) = match s.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, s.strip_prefix('+').unwrap_or(&s)),
    };
    let name = match s.split_once('*') {
        Some((k, n)) => {
            neg ^= crate::circuit::parse_num(k).ok()? < 0.0;
            n
        }
        None => s,
    };
    let inner = name.strip_prefix("v(")?.strip_suffix(')')?;
    if inner.contains(['(', ')']) {
        return None;
    }
    let (p, n) = inner.split_once(',').unwrap_or((inner, "0"));
    let gnd = |s: &str| if s.eq_ignore_ascii_case("gnd") { "0".to_string() } else { s.to_string() };
    Some(if neg { (gnd(n), gnd(p)) } else { (gnd(p), gnd(n)) })
}

/// 图上各引脚的节点，顺序同 `pins`
fn pin_nodes(p: &Part, w: &Place) -> Vec<String> {
    match opamp_inputs(&p.text) {
        Some((pos, neg)) if w.style == "opamp" => vec![p.nodes[0].clone(), neg, pos],
        _ => p.nodes.clone(),
    }
}

/// 各引脚相对中心的位置，顺序同 `Part::nodes`；运放是 输出、反相、同相
fn pins(p: &Part, w: &Place) -> Vec<Pt> {
    let o = w.dir.as_str();
    if w.style == "opamp" {
        let s = if w.flip.is_empty() { 1.0 } else { -1.0 };
        return [(2.0, 0.0), (-2.0, -s), (-2.0, s)]
            .map(|(x, y): Pt| match o {
                "-h" => (-x, y),
                "v" => (-y, x),
                "-v" => (y, -x),
                _ => (x, y),
            })
            .to_vec();
    }
    if p.kind == 'K' {
        let mut v = if w.gap > 0.0 {
            let c = w.gap / 2.0;
            vec![(-c - 2.0, 0.0), (-c + 2.0, 0.0), (c - 2.0, 0.0), (c + 2.0, 0.0)]
        } else {
            let n = p.nodes.len() / 2 - 1;
            // 原边一侧从原边下面往下排，另一侧上下居中
            let (mut l, mut r) = (4.0, -(5.0 * (n - w.left.len()) as f64 - 2.0) / 2.0);
            let mut v = vec![(-2.0, -2.0), (-2.0, 2.0)];
            for k in 1..=n {
                let (x, y) = if w.left.contains(&k) { (-2.0, &mut l) } else { (2.0, &mut r) };
                v.extend([(x, *y), (x, *y + 3.0)]);
                *y += 5.0;
            }
            v
        };
        for &k in &w.flip {
            v.swap(2 * k, 2 * k + 1);
        }
        if w.mirror {
            v.iter_mut().for_each(|q| q.0 = -q.0);
        }
        return v;
    }
    if p.kind == 'W' {
        let s = if o == "-h" { -1.0 } else { 1.0 };
        return vec![(-2.0 * s, -1.0), (-2.0 * s, 1.0), (2.0 * s, -1.0), (2.0 * s, 1.0)];
    }
    match o {
        "-v" => vec![(0.0, 2.0), (0.0, -2.0)],
        "h" => vec![(-2.0, 0.0), (2.0, 0.0)],
        "-h" => vec![(2.0, 0.0), (-2.0, 0.0)],
        _ => vec![(0.0, -2.0), (0.0, 2.0)],
    }
}

struct Wire {
    net: String,
    pts: Vec<Pt>,
}

/// 生成网页用的电路图 JSON；`text` 是布局文件内容（没有就自动排）。布局语法错误报错，和网表对不上只提示。
pub fn drawing(c: &Circuit, text: Option<&str>) -> Result<String, String> {
    let mut at: HashMap<String, Place> = HashMap::new();
    let mut wires: Vec<Wire> = vec![];
    let mut warn: Vec<[String; 2]> = vec![]; // [中文, 英文]
    for (ln, line) in text.unwrap_or("").lines().enumerate() {
        let line = line.split('#').next().unwrap().trim();
        if line.is_empty() {
            continue;
        }
        let err = |m: &str| tr!("布局第 {} 行：{m}\n  {line}", "layout line {}: {m}\n  {line}", ln + 1);
        let num = |s: &str| s.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| err(&tr!("坐标看不懂", "cannot parse coordinate")));
        let t: Vec<&str> = line.split_whitespace().collect();
        match (t[0], t.len()) {
            ("at", n) if n >= 4 => {
                let o = t.get(4).copied().unwrap_or("v");
                if !["v", "-v", "h", "-h"].contains(&o) {
                    return Err(err(&tr!("朝向只能是 v、-v、h、-h", "orientation must be v, -v, h or -h")));
                }
                let Some(p) = c.parts.iter().find(|p| p.name == t[1]) else {
                    warn.push(both!("布局里的 {} 不在网表里，没有画", "{} is in the layout but not in the netlist; not drawn", t[1]));
                    continue;
                };
                let mut w = Place::new((num(t[2])?, num(t[3])?), o);
                for s in t.iter().skip(5) {
                    match (p.kind, *s) {
                        ('K', "mirror") => w.mirror = true,
                        ('K', s) if s.starts_with("flip=") => {
                            for k in s[5..].split(',') {
                                let k = k.parse::<usize>().ok().filter(|&k| k >= 1 && 2 * k <= p.nodes.len() && !w.flip.contains(&(k - 1)));
                                w.flip.push(k.ok_or_else(|| err(&tr!("flip= 要写绕组号（1 = 原边），逗号隔开", "flip= takes winding numbers (1 = primary) separated by commas")))? - 1);
                            }
                        }
                        ('K', s) if s.starts_with("left=") => {
                            for k in s[5..].split(',') {
                                let k = k.parse::<usize>().ok().filter(|&k| k >= 2 && 2 * k <= p.nodes.len() && !w.left.contains(&(k - 1)));
                                w.left.push(k.ok_or_else(|| err(&tr!("left= 要写副边绕组号（从 2 起），逗号隔开", "left= takes secondary winding numbers (from 2) separated by commas")))? - 1);
                            }
                        }
                        ('K', s) if s.starts_with("coupled=") => {
                            w.gap = s[8..].parse::<f64>().ok().filter(|&g| g >= 4.0 && g.is_finite() && o == "h" && p.nodes.len() == 4).ok_or_else(|| {
                                err(&tr!("coupled= 要写两个绕组的中心距（不小于 4 格），只用于两个绕组、朝向 h", "coupled= takes the distance between the two winding centres (at least 4); two windings and orientation h only"))
                            })?;
                        }
                        ('E', "opamp") => {
                            if opamp_inputs(&p.text).is_none() || p.nodes[1] != "0" {
                                return Err(err(&tr!("画成运放要求负端接地、表达式是 增益*v(正,负) 这样的一项", "opamp needs the negative end grounded and an expression with a single term such as GAIN*v(p,n)")));
                            }
                            w.style = "opamp";
                        }
                        ('E', "flip") => w.flip.push(0),
                        ('S', "gated") => w.style = "gated",
                        _ => return Err(err(&tr!("{} 不能用画法 {s}（K：flip=绕组号 left=绕组号 coupled=中心距 mirror；E：opamp flip；S：gated）", "{} cannot take {s} (K: flip=WINDINGS left=WINDINGS coupled=DISTANCE mirror; E: opamp flip; S: gated)", p.name))),
                    }
                }
                if w.gap > 0.0 && !w.left.is_empty() {
                    return Err(err(&tr!("left= 和 coupled= 不能一起用", "left= and coupled= cannot be combined")));
                }
                if at.insert(t[1].into(), w).is_some() {
                    return Err(err(&tr!("同一个元件写了两次", "the same element is placed twice")));
                }
            }
            ("wire", n) if n >= 4 => {
                let pts = t[2..]
                    .iter()
                    .map(|s| s.split_once(',').ok_or_else(|| err(&tr!("点写成 x,y", "write points as x,y"))).and_then(|(x, y)| Ok((num(x)?, num(y)?))))
                    .collect::<Result<Vec<Pt>, String>>()?;
                wires.push(Wire { net: if t[1].eq_ignore_ascii_case("gnd") { "0".into() } else { t[1].into() }, pts });
            }
            _ => return Err(err(&tr!("只认 at 名字 x y [朝向] [画法] 和 wire 节点 x,y x,y …", "expected: at NAME x y [ORIENTATION] [STYLE], or wire NODE x,y x,y ..."))),
        }
    }
    // 没写位置的元件：排在已有图的下方，每行 6 个
    let bottom = at.values().map(|w| w.at.1 + 5.0).chain(wires.iter().flat_map(|w| w.pts.iter().map(|p| p.1 + 1.0))).fold(0.0, f64::max);
    let mut k = 0;
    for p in &c.parts {
        if !at.contains_key(&p.name) {
            at.insert(p.name.clone(), Place::new((3.0 + 7.0 * (k % 6) as f64, bottom + 4.0 + 10.0 * (k / 6) as f64), "v"));
            if text.is_some() {
                warn.push(both!("{} 没有写位置，排在图下方", "{} has no position; placed below the schematic", p.name));
            }
            k += 1;
        }
    }
    // 全部引脚：(节点, 位置, 向外的方向)
    let nodes: Vec<Vec<String>> = c.parts.iter().map(|p| pin_nodes(p, &at[&p.name])).collect();
    let mut pin: Vec<(&str, Pt, Pt)> = vec![];
    for (p, nds) in c.parts.iter().zip(&nodes) {
        let w = &at[&p.name];
        let o = w.at;
        for (nd, q) in nds.iter().zip(pins(p, w)) {
            let out = if p.kind == 'K' || p.kind == 'W' || w.dir.ends_with('h') { (q.0.signum(), 0.0) } else { (0.0, q.1.signum()) };
            pin.push((nd, (o.0 + q.0, o.1 + q.1), out));
        }
    }
    for i in 0..pin.len() {
        for j in 0..i {
            if pin[i].0 != pin[j].0 && same(pin[i].1, pin[j].1) {
                warn.push(both!("节点 {} 和 {} 的引脚叠在一起，请挪开", "pins of nodes {} and {} overlap; move them apart", pin[j].0, pin[i].0));
            }
        }
    }
    // 走线和网表核对，对不上的不画
    let mut ok: Vec<Wire> = vec![];
    for w in wires {
        let bad = if !c.nodes.contains(&w.net) {
            Some(both!("网表里没有这个节点", "no such node in the netlist"))
        } else if let Some(q) = pin.iter().find(|q| q.0 != w.net && on_wire(q.1, &w.pts)) {
            Some(both!("碰到了节点 {} 的引脚", "it touches a pin of node {}", q.0))
        } else {
            ok.iter()
                .find(|v| v.net != w.net && (v.pts.iter().any(|&p| on_wire(p, &w.pts)) || w.pts.iter().any(|&p| on_wire(p, &v.pts))))
                .map(|v| both!("碰到了节点 {} 的走线", "it touches a wire of node {}", v.net))
        };
        match bad {
            Some(why) => warn.push([
                format!("节点 {} 的一段走线没有画：{}", w.net, why[0]),
                format!("part of the wire for node {} is not drawn: {}", w.net, why[1]),
            ]),
            None => ok.push(w),
        }
    }
    // 每个节点按「实际连在一起」分组：引脚 0..np，走线 np..
    let np = pin.len();
    let mut g: Vec<usize> = (0..np + ok.len()).collect();
    fn find(g: &[usize], mut i: usize) -> usize {
        while g[i] != i {
            i = g[i];
        }
        i
    }
    let mut join = |a: usize, b: usize| {
        let (x, y) = (find(&g, a), find(&g, b));
        g[x.max(y)] = x.min(y);
    };
    for i in 0..np {
        for j in 0..i {
            if pin[i].0 == pin[j].0 && same(pin[i].1, pin[j].1) {
                join(i, j);
            }
        }
        for (k, w) in ok.iter().enumerate() {
            if w.net == pin[i].0 && on_wire(pin[i].1, &w.pts) {
                join(i, np + k);
            }
        }
    }
    for i in 0..ok.len() {
        for j in 0..i {
            let (a, b) = (&ok[i], &ok[j]);
            if a.net == b.net && (a.pts.iter().any(|&p| on_wire(p, &b.pts)) || b.pts.iter().any(|&p| on_wire(p, &a.pts))) {
                join(np + i, np + j);
            }
        }
    }
    let mut groups: HashMap<&str, Vec<usize>> = HashMap::new();
    for i in 0..np + ok.len() {
        let net = if i < np { pin[i].0 } else { ok[i - np].net.as_str() };
        let r = find(&g, i);
        let v = groups.entry(net).or_default();
        if !v.contains(&r) {
            v.push(r);
        }
    }
    // 标注：地每组一个地符号；其余节点分成几组时每组标节点名
    let mut labels = vec![];
    for nd in &c.nodes {
        let Some(gs) = groups.get(nd.as_str()) else { continue };
        if nd != "0" && gs.len() == 1 {
            continue;
        }
        for &r in gs {
            // 地符号放在组里最低的点，节点名放在组里第一个引脚
            let mem: Vec<(Pt, Pt)> = (0..np).filter(|&i| find(&g, i) == r).map(|i| (pin[i].1, pin[i].2)).collect();
            let mut spot = mem.first().copied().unwrap_or_else(|| (ok[r - np].pts[0], (0.0, -1.0)));
            if nd == "0" {
                let corner = (0..ok.len()).filter(|&k| find(&g, np + k) == r).flat_map(|k| ok[k].pts.iter().map(|&p| (p, (0.0, 1.0))));
                for q in mem.iter().copied().chain(corner) {
                    if q.0 .1 > spot.0 .1 + 1e-6 {
                        spot = q;
                    }
                }
            }
            labels.push(format!("[{},{},{},{},{}]", jstr(nd), spot.0 .0, spot.0 .1, spot.1 .0, spot.1 .1));
        }
    }
    // 接点：同一位置汇合 3 路以上（引脚算 1 路，走线端点 1 路，走线穿过 2 路）
    let mut dots: Vec<Pt> = vec![];
    for p in pin.iter().map(|q| q.1).chain(ok.iter().flat_map(|w| [w.pts[0], w.pts[w.pts.len() - 1]])) {
        let mut n = pin.iter().filter(|q| same(q.1, p)).count();
        for w in &ok {
            if same(w.pts[0], p) || same(w.pts[w.pts.len() - 1], p) {
                n += 1;
            } else if on_wire(p, &w.pts) {
                n += 2;
            }
        }
        if n >= 3 && !dots.iter().any(|&d| same(d, p)) {
            dots.push(p);
        }
    }
    let list = |v: &[String]| v.join(",");
    let parts: Vec<String> = c
        .parts
        .iter()
        .map(|p| {
            let w = &at[&p.name];
            let (o, dir) = (w.at, &w.dir);
            let mut more = String::new();
            if !w.flip.is_empty() {
                more += &format!(",\"f\":{:?}", w.flip);
            }
            if !w.left.is_empty() {
                more += &format!(",\"l\":{:?}", w.left);
            }
            if w.gap > 0.0 {
                more += &format!(",\"c\":{}", w.gap);
            }
            if w.mirror {
                more += ",\"m\":1";
            }
            if !w.style.is_empty() {
                more += &format!(",\"s\":\"{}\"", w.style);
            }
            format!(
                "{{\"k\":\"{}\",\"n\":{},\"p\":[{}],\"v\":{},\"x\":{},\"y\":{},\"o\":\"{dir}\"{more}}}",
                p.kind,
                jstr(&p.name),
                list(&p.nodes.iter().map(|s| jstr(s)).collect::<Vec<_>>()),
                jstr(&p.text),
                o.0,
                o.1
            )
        })
        .collect();
    let pj = |p: &Pt| format!("[{},{}]", p.0, p.1);
    let ws: Vec<String> = ok.iter().map(|w| format!("{{\"n\":{},\"p\":[{}]}}", jstr(&w.net), list(&w.pts.iter().map(pj).collect::<Vec<_>>()))).collect();
    Ok(format!(
        "{{\"parts\":[{}],\"wires\":[{}],\"labels\":[{}],\"dots\":[{}],\"warn\":[{}]}}",
        list(&parts),
        list(&ws),
        list(&labels),
        list(&dots.iter().map(pj).collect::<Vec<_>>()),
        list(&warn.iter().map(|w| format!("[{},{}]", jstr(&w[0]), jstr(&w[1]))).collect::<Vec<_>>())
    ))
}

/// 网表文件旁边有同名 `.layout` 就用它
pub fn drawing_for(c: &Circuit, netlist: &str) -> Result<String, String> {
    let p = std::path::Path::new(netlist).with_extension("layout");
    match std::fs::read_to_string(&p) {
        Ok(t) => drawing(c, Some(&t)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => drawing(c, None),
        Err(e) => Err(tr!("读 {}：{e}", "cannot read {}: {e}", p.display())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 自带例子的布局必须和网表完全对上：没有提示，除了地以外不靠节点名连接
    #[test]
    fn shipped_layouts_match_netlists() {
        fn walk(dir: &std::path::Path, n: &mut usize) {
            for f in std::fs::read_dir(dir).unwrap().map(|f| f.unwrap().path()) {
                if f.is_dir() {
                    walk(&f, n);
                } else if f.extension().is_some_and(|e| e == "layout") {
                    let cir = f.with_extension("cir");
                    let (text, _) = crate::spice::device::resolve(&std::fs::read_to_string(&cir).unwrap(), cir.to_str().unwrap()).unwrap();
                    let c = Circuit::parse(&text).unwrap();
                    let j = drawing(&c, Some(&std::fs::read_to_string(&f).unwrap())).unwrap();
                    assert!(j.ends_with("\"warn\":[]}"), "{}：{j}", f.display());
                    let labels = j.split("\"labels\":[").nth(1).unwrap().split("],\"dots\"").next().unwrap();
                    assert!(labels.split("],").all(|l| l.is_empty() || l.starts_with("[\"0\"")), "{} 有节点没连上：{labels}", f.display());
                    *n += 1;
                }
            }
        }
        let mut n = 0;
        walk(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples"), &mut n);
        assert!(n >= 44, "只找到 {n} 份布局");
    }

    const NET: &str = "V V1 a 0 10\nR R1 a b 1k\nC C1 b 0 1u\n";

    /// 网表改了、布局没改：错的走线不画并提示，绝不画出网表里没有的连接
    #[test]
    fn stale_wires_are_dropped() {
        let c = Circuit::parse(NET).unwrap();
        let good = "at V1 0 4 v\nat R1 4 2 h\nat C1 6 4 v\nwire a 0,2 2,2\nwire 0 0,6 6,6\n";
        assert!(drawing(&c, Some(good)).unwrap().ends_with("\"warn\":[]}"));
        let j = drawing(&c, Some(&good.replace("wire a 0,2 2,2", "wire b 0,2 2,2"))).unwrap();
        assert!(j.contains("碰到了节点 a 的引脚") && j.contains("it touches a pin of node a") && !j.contains("{\"n\":\"b\",\"p\""), "{j}");
        let j = drawing(&c, Some("at V1 0 4 v\nat R9 1 1\n")).unwrap();
        assert!(j.contains("R9 不在网表里") && j.contains("R1 没有写位置"), "{j}");
    }

    /// 斜线段：经过引脚照样连上，擦过别的节点照样不画；只是交叉的可以画
    #[test]
    fn slanted_wires() {
        let c = Circuit::parse("V V1 a 0 10\nC C1 a b 1u\nC C2 c 0 1u\nR R1 b c 1\n").unwrap();
        let base = "at V1 0 0 v\nat C1 20 0 v\nat C2 30 0 v\nat R1 40 0 v\n"; // a: (0,-2)、(20,-2)；b: (20,2)、(40,-2)；c: (30,-2)、(40,2)
        let j = drawing(&c, Some(&format!("{base}wire b 20,2 40,-2\nwire c 30,-2 40,2\n"))).unwrap();
        assert!(j.ends_with("\"dots\":[],\"warn\":[]}"), "{j}");
        assert!(!j.split("\"labels\"").nth(1).unwrap().contains("[\"b\""), "{j}");
        let j = drawing(&c, Some(&format!("{base}wire b 20,2 20,-6 40,2\n"))).unwrap();
        assert!(j.contains("碰到了节点"), "{j}");
    }

    /// 变压器翻绕组、左右镜像，运放的三个引脚：位置和节点都对得上，写错会报
    #[test]
    fn styles() {
        let c = Circuit::parse("V V1 a 0 10\nK T 2:1:1 a 0 s1 0 s2 0\nR R1 s1 0 1\nR R2 s2 0 1\nE U1 o 0 -1e5*v(s1,s2)\nR R3 o 0 1\nS S1 o a gate=G\nGATE G ext\n").unwrap();
        let t = c.parts.iter().find(|p| p.name == "T").unwrap();
        let mut w = Place::new((0.0, 0.0), "v");
        w.flip = vec![1];
        assert_eq!(pins(t, &w), [(-2.0, -2.0), (-2.0, 2.0), (2.0, -1.0), (2.0, -4.0), (2.0, 1.0), (2.0, 4.0)]);
        w.mirror = true;
        assert_eq!(pins(t, &w)[2], (-2.0, -1.0));
        let mut w = Place::new((0.0, 0.0), "v");
        w.left = vec![2]; // 第 3 绕组排在原边下面，剩下的一个副边居中
        assert_eq!(pins(t, &w), [(-2.0, -2.0), (-2.0, 2.0), (2.0, -1.5), (2.0, 1.5), (-2.0, 4.0), (-2.0, 7.0)]);
        let two = Circuit::parse("V V1 a 0 10
K T 1:1 a 0 b 0
R R1 b 0 1
").unwrap();
        let mut w = Place::new((0.0, 0.0), "h");
        (w.gap, w.flip) = (12.0, vec![1]);
        assert_eq!(pins(&two.parts[1], &w), [(-8.0, 0.0), (-4.0, 0.0), (8.0, 0.0), (4.0, 0.0)]);
        for bad in ["at T 0 0 v coupled=12", "at T 0 0 h coupled=3", "at T 0 0 h coupled=12 left=2"] {
            assert!(drawing(&two, Some(bad)).is_err(), "{bad}");
        }
        let u = c.parts.iter().find(|p| p.name == "U1").unwrap();
        let mut w = Place::new((0.0, 0.0), "h");
        w.style = "opamp";
        assert_eq!(pin_nodes(u, &w), ["o", "s1", "s2"]); // 增益是负的：s1 是反相端
        assert_eq!(pins(u, &w), [(2.0, 0.0), (-2.0, -1.0), (-2.0, 1.0)]);
        w.dir = "v".into();
        assert_eq!(pins(u, &w), [(0.0, 2.0), (1.0, -2.0), (-1.0, -2.0)]);
        assert_eq!(opamp_inputs("1e5*v(p)"), Some(("p".into(), "0".into())));
        assert_eq!(opamp_inputs("-2*v(n)"), Some(("0".into(), "n".into())));
        assert_eq!(opamp_inputs("v(p)-v(n)"), None);
        let ok = drawing(&c, Some("at T 0 0 v flip=2 mirror\nat U1 9 0 h opamp flip\nat S1 20 0 v gated\n")).unwrap();
        assert!(ok.contains("\"f\":[1],\"m\":1") && ok.contains("\"s\":\"opamp\"") && ok.contains("\"s\":\"gated\""), "{ok}");
        for bad in ["at T 0 0 v flip=4", "at R1 0 0 v opamp", "at S1 0 0 v flip", "at T 0 0 v flip=x", "at T 0 0 v left=1", "at T 0 0 v left=4", "at T 0 0 h coupled=12"] {
            assert!(drawing(&c, Some(bad)).is_err(), "{bad}");
        }
    }

    /// 没有布局：每个引脚都有节点名或地符号
    #[test]
    fn no_layout_labels_every_pin() {
        let c = Circuit::parse(NET).unwrap();
        let j = drawing(&c, None).unwrap();
        // 只看标注部分（元件的引脚表里也有节点名）
        let labels = j.split("\"labels\":[").nth(1).unwrap().split("],\"dots\"").next().unwrap();
        for n in ["a", "b", "0"] {
            assert_eq!(labels.matches(&format!("[\"{n}\",")).count(), 2, "{n}：{labels}");
        }
    }
}
