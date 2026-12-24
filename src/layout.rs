// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 电路图数据：网表是唯一事实源，`.layout` 文件只存位置和走线。
//!
//! 网页上的电路图由解析后的网表（[`Circuit::parts`]）生成，不是另画的一张图。布局文件和网表同名（`x.cir` ↔ `x.layout`）：
//!
//! ```text
//! # 注释
//! at Q1 8 4 v          元件中心 x y（格）、朝向：v = 第 1 脚在上，-v = 第 1 脚在下，h = 第 1 脚在左，-h = 第 1 脚在右
//! wire sw 8,6 8,8      节点 sw 的一段走线（折线，每段横平竖直）
//! ```
//!
//! 两脚元件长 4 格。变压器只有 v：原边在左（脚距 4 格），副边在右、从上到下（每绕组 3 格，间隔 2 格）。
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

/// p 在横平竖直的线段 ab 上（含端点）
fn on_seg(p: Pt, a: Pt, b: Pt) -> bool {
    let within = |v: f64, x: f64, y: f64| v >= x.min(y) - 1e-6 && v <= x.max(y) + 1e-6;
    within(p.0, a.0, b.0) && within(p.1, a.1, b.1)
}

fn on_wire(p: Pt, w: &[Pt]) -> bool {
    w.windows(2).any(|s| on_seg(p, s[0], s[1]))
}

/// 各引脚相对中心的位置，顺序同 `Part::nodes`
fn pins(p: &Part, o: &str) -> Vec<Pt> {
    if p.kind == 'K' {
        let mut v = vec![(-2.0, -2.0), (-2.0, 2.0)];
        let n = p.nodes.len() / 2 - 1;
        let top = -(5.0 * n as f64 - 2.0) / 2.0;
        for k in 0..n {
            let y = top + 5.0 * k as f64;
            v.extend([(2.0, y), (2.0, y + 3.0)]);
        }
        return v;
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
    let mut at: HashMap<String, (Pt, String)> = HashMap::new();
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
            ("at", 4 | 5) => {
                let o = t.get(4).copied().unwrap_or("v");
                if !["v", "-v", "h", "-h"].contains(&o) {
                    return Err(err(&tr!("朝向只能是 v、-v、h、-h", "orientation must be v, -v, h or -h")));
                }
                if !c.parts.iter().any(|p| p.name == t[1]) {
                    warn.push(both!("布局里的 {} 不在网表里，没有画", "{} is in the layout but not in the netlist; not drawn", t[1]));
                    continue;
                }
                if at.insert(t[1].into(), ((num(t[2])?, num(t[3])?), o.into())).is_some() {
                    return Err(err(&tr!("同一个元件写了两次", "the same element is placed twice")));
                }
            }
            ("wire", n) if n >= 4 => {
                let pts = t[2..]
                    .iter()
                    .map(|s| s.split_once(',').ok_or_else(|| err(&tr!("点写成 x,y", "write points as x,y"))).and_then(|(x, y)| Ok((num(x)?, num(y)?))))
                    .collect::<Result<Vec<Pt>, String>>()?;
                if pts.windows(2).any(|s| (s[0].0 - s[1].0).abs() > 1e-6 && (s[0].1 - s[1].1).abs() > 1e-6) {
                    return Err(err(&tr!("走线要横平竖直", "wires must be horizontal or vertical")));
                }
                wires.push(Wire { net: if t[1].eq_ignore_ascii_case("gnd") { "0".into() } else { t[1].into() }, pts });
            }
            _ => return Err(err(&tr!("只认 at 名字 x y [朝向] 和 wire 节点 x,y x,y …", "expected: at NAME x y [ORIENTATION], or wire NODE x,y x,y ..."))),
        }
    }
    // 没写位置的元件：排在已有图的下方，每行 6 个
    let bottom = at.values().map(|(p, _)| p.1 + 5.0).chain(wires.iter().flat_map(|w| w.pts.iter().map(|p| p.1 + 1.0))).fold(0.0, f64::max);
    let mut k = 0;
    for p in &c.parts {
        if !at.contains_key(&p.name) {
            at.insert(p.name.clone(), ((3.0 + 7.0 * (k % 6) as f64, bottom + 4.0 + 10.0 * (k / 6) as f64), "v".into()));
            if text.is_some() {
                warn.push(both!("{} 没有写位置，排在图下方", "{} has no position; placed below the schematic", p.name));
            }
            k += 1;
        }
    }
    // 全部引脚：(节点, 位置, 向外的方向)
    let mut pin: Vec<(&str, Pt, Pt)> = vec![];
    for p in &c.parts {
        let (o, dir) = &at[&p.name];
        for (nd, q) in p.nodes.iter().zip(pins(p, dir)) {
            let out = if p.kind == 'K' || dir.ends_with('h') { (q.0.signum(), 0.0) } else { (0.0, q.1.signum()) };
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
            let (o, dir) = &at[&p.name];
            format!(
                "{{\"k\":\"{}\",\"n\":{},\"p\":[{}],\"v\":{},\"x\":{},\"y\":{},\"o\":\"{dir}\"}}",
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
        for (net, lay) in [
            (include_str!("../examples/buck_sync.cir"), include_str!("../examples/buck_sync.layout")),
            (include_str!("../examples/llc_400v12v.cir"), include_str!("../examples/llc_400v12v.layout")),
            (include_str!("../examples/totem_pfc.cir"), include_str!("../examples/totem_pfc.layout")),
        ] {
            let c = Circuit::parse(net).unwrap();
            let j = drawing(&c, Some(lay)).unwrap();
            assert!(j.ends_with("\"warn\":[]}"), "{j}");
            let labels = j.split("\"labels\":[").nth(1).unwrap().split("],\"dots\"").next().unwrap();
            assert!(labels.split("],").all(|l| l.starts_with("[\"0\"")), "有节点没连上：{labels}");
        }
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
        assert!(drawing(&c, Some("wire a 0,0 3,3")).is_err());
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
