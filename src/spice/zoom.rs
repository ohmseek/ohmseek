// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 放大一次开关：整机（理想开关）跑完后，从波形表里取出某次开关前一刻的电压、电流，
//! 把整个电路换成 SPICE 网表、管子换回厂家模型，重算几百纳秒。
//!
//! - 起点：电感电流、电容电压按波形表给定。已经被导通的开关、电源或别的电容定住的电压不再给，
//!   免得和模型自己的压降打架（见 [`Uf`]）；
//! - 门极：在整机的边沿时刻变，栅压 voff → von 走 2 ns，经 rg / rgoff；
//! - 受控源（E、G）在这几百纳秒里保持起点的值。

use super::device::Dev;
use super::net;
use super::sim::{Opt, Sim};
use crate::circuit::{parse_num, Circuit, Ctl};
use crate::trace::jstr;
use std::fmt::Write as _;
use std::io::{BufRead, Write as _};
use std::path::Path;

/// 事件前、后各算多久；起点至少离前一个边沿多远；总长上限（s）
const PRE: f64 = 300e-9;
const POST: f64 = 500e-9;
const SETTLE: f64 = 200e-9;
const MAX: f64 = 5e-6;
/// 栅压变化用的时间
const EDGE: f64 = 2e-9;

/// 放大的一次开关
pub struct Shot {
    pub dev: String,
    pub on: bool,
    /// 结果文件
    pub path: String,
    pub json: String,
    /// 给人看的一行
    pub text: String,
    /// 网页一开始显示的列
    pub show: Vec<String>,
    /// 这只管子的能量（J）
    pub energy: f64,
}

impl Shot {
    /// 网页里的名字：[中文, 英文]
    pub fn label(&self) -> [String; 2] {
        let (n, e) = (&self.dev, self.energy * 1e6);
        if self.on { [format!("{n} 开通 {e:.3} µJ"), format!("{n} on {e:.3} µJ")] } else { [format!("{n} 关断 {e:.3} µJ"), format!("{n} off {e:.3} µJ")] }
    }
}

/// 要算的一段
struct Job<'a> {
    dev: &'a Dev,
    on: bool,
    te: f64,
    ts: f64,
    end: f64,
    /// 波形表里从起点到终点的行
    rows: Vec<String>,
}

/// 波形表的表头；列名里可能有逗号，例如 v(a,b)
fn columns(head: &str) -> Vec<String> {
    let (mut r, mut buf) = (vec![], String::new());
    for p in head.trim().split(',') {
        if !buf.is_empty() {
            buf.push(',');
        }
        buf += p;
        if buf.matches('(').count() == buf.matches(')').count() {
            r.push(std::mem::take(&mut buf));
        }
    }
    r
}

fn open(path: &str) -> Result<impl Iterator<Item = Result<String, String>> + '_, String> {
    let err = move |e: std::io::Error| tr!("读 {path}：{e}", "cannot read {path}: {e}");
    Ok(std::io::BufReader::new(std::fs::File::open(path).map_err(err)?).lines().map(move |l| l.map_err(err)))
}

fn time(l: &str) -> f64 {
    l.split(',').next().and_then(|t| t.parse().ok()).unwrap_or(f64::NAN)
}

/// 已经由别的支路定住相对电压的节点归成一组
struct Uf(Vec<usize>);

impl Uf {
    fn find(&self, mut a: usize) -> usize {
        while self.0[a] != a {
            a = self.0[a];
        }
        a
    }
    /// 原来就在一组返回 false
    fn join(&mut self, a: usize, b: usize, wind: &[Vec<(usize, usize)>]) -> bool {
        let (x, y) = (self.find(a), self.find(b));
        if x == y {
            return false;
        }
        self.0[x] = y;
        // 变压器一个绕组的电压定了，别的绕组也就定了
        for w in wind {
            if w.iter().any(|&(p, m)| self.find(p) == self.find(m)) {
                for &(p, m) in w {
                    if self.find(p) != self.find(m) {
                        self.join(p, m, wind);
                    }
                }
            }
        }
        true
    }
}

/// 起点、终点：离别的边沿太近就往前挪；终点盖住随后那次开关（对管开通、反向恢复）
fn window(te: f64, on: bool, gate: usize, edges: &[(f64, usize, bool)]) -> (f64, f64) {
    let mut ts = te - PRE;
    while let Some(e) = edges.iter().map(|e| e.0).filter(|&e| e < te && e > ts - SETTLE && e < ts + 50e-9).reduce(f64::min) {
        if te - (e - 50e-9) > MAX - POST {
            break;
        }
        ts = e - 50e-9;
    }
    let mut end = te + POST;
    if let Some(e) = edges.iter().find(|e| e.0 > te && e.1 != gate && e.0 < te + 2e-6) {
        end = end.max(e.0 + 300e-9);
    }
    if let Some(e) = edges.iter().find(|e| e.0 > te && e.1 == gate && e.2 != on) {
        end = end.min(e.0);
    }
    (ts, end)
}

/// 整机波形表 `csv` 里每只管子最后一次开通、最后一次关断各算一遍；`who` 指定一只，None = 全部用厂家模型的管子。
/// 结果写到 `<stem>.zoom.<管子>.on.csv` / `.off.csv`
pub fn run(c: &Circuit, devs: &[Dev], csv: &str, stem: &str, who: Option<&str>) -> Result<(Vec<Shot>, Vec<String>), String> {
    if devs.is_empty() {
        return Err(tr!("--zoom 要有用厂家模型的管子：写 .lib 文件名 和 M … model=名字 von=…", "--zoom needs a transistor that uses a vendor model: add .lib FILE and M ... model=NAME von=..."));
    }
    if !c.lines.is_empty() {
        return Err(tr!("--zoom 还不支持有传输线（W）的电路", "--zoom does not support circuits with transmission lines (W) yet"));
    }
    let want: Vec<&Dev> = devs.iter().filter(|d| who.is_none_or(|w| w == d.name)).collect();
    if want.is_empty() {
        let list: Vec<&str> = devs.iter().map(|d| d.name.as_str()).collect();
        return Err(tr!("--zoom {}：不是用厂家模型的管子（可选：{}）", "--zoom {}: not a transistor with a vendor model (choose from {})", who.unwrap_or(""), list.join(" ")));
    }
    // 第一遍：各门极的边沿
    let ng = c.gates.len();
    let mut it = open(csv)?;
    let head = columns(&it.next().transpose()?.unwrap_or_default());
    let (mut edges, mut now, mut t0, mut t1): (Vec<(f64, usize, bool)>, Option<Vec<bool>>, f64, f64) = (vec![], None, f64::NAN, f64::NAN);
    for l in it {
        let l = l?;
        let t = time(&l);
        let g: Vec<bool> = l.splitn(4 + ng, ',').skip(3).take(ng).map(|x| x == "1").collect();
        if let Some(p) = &now {
            edges.extend((0..ng).filter(|&k| p[k] != g[k]).map(|k| (t, k, g[k])));
        } else {
            t0 = t;
        }
        (now, t1) = (Some(g), t);
    }
    let (mut jobs, mut notes): (Vec<Job>, Vec<String>) = (vec![], vec![]);
    for d in want {
        let m = c.mosfets.iter().find(|m| m.name == d.name).expect("the transistor is in the circuit");
        let gate = c.gates.iter().position(|g| g.name == m.gate).expect("the gate exists");
        for on in [true, false] {
            let hit = edges.iter().rev().filter(|e| e.1 == gate && e.2 == on).map(|e| (e.0, window(e.0, on, gate, &edges)));
            match hit.clone().find(|(_, w)| w.0 >= t0 && w.1 <= t1) {
                Some((te, (ts, end))) => jobs.push(Job { dev: d, on, te, ts, end, rows: vec![] }),
                None => notes.push(what(&d.name, on) + &if hit.count() == 0 {
                    tr!("：记录的波形里没有", ": not in the recorded waveforms")
                } else {
                    tr!("：离记录的开头或末尾太近，没有放大；多记一些（稳态用 --record 3，瞬态调 --from、--tend 或 --trace）", ": too close to the start or the end of the record, skipped; record more (--record 3 with --pss, otherwise --from, --tend or --trace)")
                }),
            }
        }
    }
    if jobs.is_empty() {
        return Err(tr!("没有可以放大的开关：\n  {}", "no switching event can be zoomed:\n  {}", notes.join("\n  ")));
    }
    // 第二遍：各段用到的行，第一行是起点前（含）最后一行
    for l in open(csv)?.skip(1) {
        let l = l?;
        let t = time(&l);
        for j in &mut jobs {
            if t <= j.ts {
                j.rows.clear();
            }
            if t <= j.end {
                j.rows.push(l.clone());
            }
        }
    }
    let res: Vec<Result<Shot, String>> = std::thread::scope(|s| {
        let h: Vec<_> = jobs.iter().map(|j| s.spawn(|| j.run(c, devs, &head, &edges, stem).map_err(|e| tr!("放大 {}：{e}", "zoom on {}: {e}", what(&j.dev.name, j.on))))).collect();
        h.into_iter().map(|h| h.join().unwrap_or_else(|_| Err(tr!("放大时程序出错", "the zoom calculation crashed")))).collect()
    });
    Ok((res.into_iter().collect::<Result<_, _>>()?, notes))
}

pub fn what(dev: &str, on: bool) -> String {
    if on { tr!("{dev} 开通", "{dev} turn-on") } else { tr!("{dev} 关断", "{dev} turn-off") }
}

/// 折线源的文字；时刻逐个增大
fn pwl(p: &[(f64, f64)]) -> String {
    let (mut s, mut last) = (String::from("PWL("), -1.0f64);
    for &(t, v) in p {
        let t = if t > last { t } else { last + 1e-12 };
        let _ = write!(s, "{t:.9e} {v:.9e} ");
        last = t;
    }
    s + ")"
}

impl Job<'_> {
    fn run(&self, c: &Circuit, devs: &[Dev], head: &[String], edges: &[(f64, usize, bool)], stem: &str) -> Result<Shot, String> {
        let col = |n: &str| head.iter().position(|h| h == n).ok_or_else(|| tr!("波形表里没有 {n}", "no column {n} in the waveforms"));
        let row = |l: &str| -> Vec<f64> { l.split(',').map(|x| x.parse().unwrap_or(f64::NAN)).collect() };
        let (a, z) = (row(&self.rows[0]), row(self.rows.last().unwrap()));
        let (ts, len) = (a[0], self.end - a[0]);
        let vcol: Vec<Option<usize>> = c.nodes.iter().enumerate().map(|(k, n)| if k == 0 { Ok(None) } else { col(&format!("v({n})")).map(Some) }).collect::<Result<_, _>>()?;
        let volt = |r: &[f64], p: usize, m: usize| vcol[p].map_or(0.0, |k| r[k]) - vcol[m].map_or(0.0, |k| r[k]);
        let cur = |n: &str| col(&format!("i({n})")).map(|k| a[k]);
        let node = |k: usize| if k == 0 { "0".to_string() } else { format!("n{k}") };
        // 门极：起点的状态 + 段内的边沿 → 折线（低 lo、高 hi）
        let gate = |g: usize, lo: f64, hi: f64| -> String {
            let lv = |on: bool| if on { hi } else { lo };
            let mut v = lv(a[3 + g] == 1.0);
            let mut p = vec![(0.0, v)];
            for e in edges.iter().filter(|e| e.1 == g && e.0 > ts && e.0 < self.end) {
                p.extend([(e.0 - ts, v), (e.0 - ts + EDGE, lv(e.2))]);
                v = lv(e.2);
            }
            pwl(&p)
        };
        let gid = |n: &str| c.gates.iter().position(|g| g.name == n).expect("the gate exists");
        let dev = |n: &str| devs.iter().position(|d| n.strip_prefix(d.name.as_str()).is_some_and(|x| [".ch", ".d", ".coss"].contains(&x)));

        // ---- 网表 ----
        let mut s = format!("zoom\n.temp {}\n", self.dev.temp);
        let mut files: Vec<&Path> = devs.iter().map(|d| d.file.as_path()).collect();
        files.sort();
        files.dedup();
        for f in files {
            let _ = writeln!(s, ".include \"{}\"", f.display());
        }
        for g in 0..c.gates.len() {
            let _ = writeln!(s, "VGATE{g} gate{g} 0 {}", gate(g, 0.0, 1.0));
        }
        let wind: Vec<(Vec<f64>, Vec<(usize, usize)>)> = c.parts.iter().filter(|p| p.kind == 'K').map(|p| {
            let id = |n: &str| c.nodes.iter().position(|x| x == n).expect("the node exists");
            Ok((p.text.split(':').map(parse_num).collect::<Result<_, _>>()?, p.nodes.chunks(2).map(|w| (id(&w[0]), id(&w[1]))).collect()))
        }).collect::<Result<_, String>>()?;
        for (j, (n, w)) in wind.iter().enumerate() {
            let mut i = String::new();
            for k in 1..n.len() {
                let r = n[k] / n[0];
                let _ = writeln!(s, "EK{j}_{k} {} {} VALUE={{{r:e}*v({},{})}}", node(w[k].0), node(w[k].1), node(w[0].0), node(w[0].1));
                let _ = write!(i, "-({r:e})*i(ek{j}_{k})");
            }
            let _ = writeln!(s, "GK{j} {} {} VALUE={{{i}}}", node(w[0].0), node(w[0].1));
        }
        let wn: Vec<_> = wind.into_iter().map(|w| w.1).collect();
        let mut uf = Uf((0..c.nodes.len()).collect());
        let (mut il, mut caps) = (vec![], vec![]);
        for (k, e) in c.elems.iter().enumerate() {
            let (p, m) = (node(e.a), node(e.b));
            match e.kind {
                'R' => s += &format!("R{k} {p} {m} {:e}\n", e.v),
                'V' => {
                    s += &format!("V{k} {p} {m} {}\n", pwl(&[(0.0, volt(&a, e.a, e.b)), (z[0] - ts, volt(&z, e.a, e.b))]));
                    uf.join(e.a, e.b, &wn);
                }
                'E' => {
                    s += &format!("V{k} {p} {m} {:e}\n", volt(&a, e.a, e.b));
                    uf.join(e.a, e.b, &wn);
                }
                'G' => s += &format!("I{k} {p} {m} {:e}\n", cur(&e.name)?),
                'L' => {
                    let i = cur(&e.name)?;
                    // 饱和电感取当前这一段的电感
                    let sat = c.sats.iter().find(|s| s.name == e.name).and_then(|s| s.knees.iter().rev().find(|q| i.abs() > q.0));
                    s += &format!("L{k} {p} {m} {:e}\n", e.v * sat.map_or(1.0, |q| q.2));
                    il.push((format!("i(l{k})"), i, e.name.clone()));
                }
                _ if dev(&e.name).is_some() => {} // 厂家模型自己有电容
                _ => {
                    if let Some(n) = e.nl {
                        let t = &c.nlcaps[n];
                        let mut q = format!("{:e}*v({p},{m})", t.cs[0]);
                        // 段边界处加上斜率的变化；0 V 的电荷取 0 与否不影响电流
                        for (i, b) in t.vb.iter().enumerate() {
                            let _ = write!(q, "+({:e})*max(v({p},{m})-({b:e}),0)", t.cs[i + 1] - t.cs[i]);
                        }
                        s += &format!("C{k} {p} {m} Q={{{q}}}\n");
                    } else {
                        s += &format!("C{k} {p} {m} {:e}\n", e.v);
                    }
                    caps.push((e.a, e.b));
                }
            }
        }
        for (k, w) in c.switches.iter().enumerate() {
            if a[3 + c.gates.len() + k] == 1.0 {
                uf.join(w.a, w.b, &wn);
            }
            if dev(&w.name).is_some() {
                continue;
            }
            let (p, m, r) = (node(w.a), node(w.b), w.ron.max(1e-3));
            let x = format!("(v({p},{m})-({:e}))", w.vf);
            let on = a[3 + c.gates.len() + k] == 1.0;
            let f = match (&w.ctl, w.fire, w.inhibit) {
                (Ctl::Gate(g), _, _) => format!("{x}*v(gate{g})/{r:e}"),
                (_, fire, inh) => {
                    let g = match (fire, inh) {
                        (Some(g), _) if !on => format!("v(gate{g})*"),
                        (_, Some(g)) => format!("(1-v(gate{g}))*"),
                        _ => String::new(),
                    };
                    s += &format!("CD{k} {p} {m} 1p\n"); // 理想二极管断开的瞬间给电流一个去处
                    format!("{g}ln(1+exp({x}/0.01))*0.01/{r:e}")
                }
            };
            s += &format!("B{k} {p} {m} I={{{f}}}\n");
        }
        for (j, d) in devs.iter().enumerate() {
            let m = c.mosfets.iter().find(|m| m.name == d.name).expect("the transistor is in the circuit");
            let w = &c.switches[m.ch];
            let (dr, sr) = (node(w.a), node(w.b));
            if d.ld > 0.0 {
                s += &format!("LD{j} {dr} y{j} {:e}\nRLD{j} {dr} y{j} 200\n", d.ld);
            } else {
                s += &format!("RLD{j} {dr} y{j} 1u\n");
            }
            let (k, drv, g) = (if d.pins.contains(&'k') { format!("k{j}") } else { sr.clone() }, format!("h{j}"), format!("g{j}"));
            s += &format!("VID{j} y{j} d{j} 0\nVDRV{j} {drv} {k} {}\n", gate(gid(&m.gate), d.voff, d.von));
            s += &if d.rg == d.rgoff {
                format!("RG{j} {drv} {g} {:e}\n", d.rg)
            } else {
                format!("BG{j} {drv} {g} I={{v({drv},{g})*((v({drv},{k})>{:e}) ? {:e} : {:e})}}\n", 0.5 * (d.von + d.voff), 1.0 / d.rg, 1.0 / d.rgoff)
            };
            s += &d.inst(j, &format!("d{j}"), &g, &sr, &k);
        }

        // ---- 起点 ----
        if std::env::var_os("OHMSEEK_SPICE_TRACE").is_some() {
            eprintln!("{s}");
        }
        let n = net::load_text(&(s + ".end\n"), Path::new(""))?;
        let id = |x: &str| n.names.iter().position(|y| y == x);
        let at = |k: usize| if k == 0 { None } else { id(&format!("v({})", node(k))) };
        let (mut ic_i, mut ic_v, mut ilcol) = (vec![], vec![], vec![]);
        for (x, i, name) in &il {
            let k = id(x).expect("the inductor is in the netlist");
            ic_i.push((k, *i));
            ilcol.push((format!("i({name})"), k));
        }
        let off = c.mosfets.iter().filter(|m| devs.iter().any(|d| d.name == m.name)).map(|m| (c.switches[m.ch].a, c.switches[m.ch].b));
        for (p, m) in caps.into_iter().chain(off) {
            if uf.join(p, m, &wn) {
                ic_v.push((at(p), at(m), volt(&a, p, m)));
            }
        }
        let vn: Vec<Option<usize>> = (0..c.nodes.len()).map(at).collect();
        let dcol: Vec<[Option<usize>; 5]> = devs.iter().enumerate().map(|(j, d)| {
            let w = &c.switches[c.mosfets.iter().find(|m| m.name == d.name).unwrap().ch];
            let k = if d.pins.contains(&'k') { id(&format!("v(k{j})")) } else { at(w.b) };
            [id(&format!("v(d{j})")), at(w.b), id(&format!("v(g{j})")), k, id(&format!("i(vid{j})"))]
        }).collect();
        let chs: Vec<(String, usize)> = c.mosfets.iter().map(|m| (format!("s({}.ch)", m.name), gid(&m.gate))).collect();
        let gcol: Vec<usize> = chs.iter().map(|x| id(&format!("v(gate{})", x.1)).expect("the gate is in the netlist")).collect();

        // ---- 算 ----
        let mut sim = Sim::new(n, Opt::default());
        (sim.ic_i, sim.ic_v) = (ic_i, ic_v);
        // 起点的大概值：节点取整机的电压，厂家模型里面的节点取管子源极的电压
        sim.guess = sim.c.names.iter().map(|n| {
            let Some(n) = n.strip_prefix("v(").and_then(|n| n.strip_suffix(')')) else { return 0.0 };
            let num = |p: &str| n.strip_prefix(p).and_then(|r| r.split(['.', 'p', '#', '_']).next()).and_then(|r| r.parse::<usize>().ok());
            if let Some(k) = num("n").filter(|k| *k < c.nodes.len()) {
                return volt(&a, k, 0);
            }
            let Some((ch, j)) = ["x", "y", "d", "g", "h", "k"].iter().find_map(|p| num(p).filter(|j| *j < devs.len()).map(|j| (*p, j))) else { return 0.0 };
            let m = c.mosfets.iter().find(|m| m.name == devs[j].name).unwrap();
            let w = &c.switches[m.ch];
            match ch {
                "y" | "d" => volt(&a, w.a, 0),
                "g" | "h" => volt(&a, w.b, 0) + if a[3 + gid(&m.gate)] == 1.0 { devs[j].von } else { devs[j].voff },
                _ => volt(&a, w.b, 0),
            }
        }).collect();
        let (mut t, mut vds, mut ids) = (vec![], vec![vec![]; devs.len()], vec![vec![]; devs.len()]);
        let mut out = String::from("t_s");
        for (h, _) in chs.iter().chain(&ilcol) {
            let _ = write!(out, ",{h}");
        }
        for d in devs {
            let _ = write!(out, ",v({0}.ds),v({0}.gs),i({0})", d.name);
        }
        for n in &c.nodes[1..] {
            let _ = write!(out, ",v({n})");
        }
        out.push('\n');
        let get = |x: &[f64], k: Option<usize>| k.map_or(0.0, |k| x[k]);
        let r = sim.tran(len, 20e-9, |q, x| {
            t.push(ts + q);
            let _ = write!(out, "{}", ts + q);
            for &k in &gcol {
                out += if x[k] > 0.5 { ",1" } else { ",0" };
            }
            for (_, k) in &ilcol {
                let _ = write!(out, ",{:.8e}", x[*k]);
            }
            for (j, k) in dcol.iter().enumerate() {
                let (v, i) = (get(x, k[0]) - get(x, k[1]), get(x, k[4]));
                vds[j].push(v);
                ids[j].push(i);
                let _ = write!(out, ",{v:.8e},{:.8e},{i:.8e}", get(x, k[2]) - get(x, k[3]));
            }
            for k in &vn[1..] {
                let _ = write!(out, ",{:.8e}", get(x, *k));
            }
            out.push('\n');
        });
        r?;

        // ---- 读数 ----
        let me = devs.iter().position(|d| d.name == self.dev.name).expect("the device is in the list");
        let w = &c.switches[c.mosfets.iter().find(|m| m.name == self.dev.name).unwrap().ch];
        let ideal: Vec<(f64, f64)> = self.rows.iter().map(|l| row(l)).map(|r| (r[0], volt(&r, w.a, w.b))).collect();
        let bus = ideal.iter().fold(0.0f64, |m, p| m.max(p.1.abs()));
        let peak = |v: &[f64]| v.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        let all = vds.iter().map(|v| peak(v)).fold(0.0, f64::max);
        let top = a.iter().zip(head).chain(z.iter().zip(head)).filter(|x| x.1.starts_with("v(")).fold(bus, |m, x| m.max(x.0.abs()));
        if !(all <= 3.0 * top + 50.0) {
            return Err(tr!("电压到了 {all:.0} V，不合理，结果不可信；试试换一次开关，或加大 ld= 和 rg=", "a voltage reached {all:.0} V, which is not plausible; try another event, or larger ld= and rg="));
        }
        // 只算漏源电压高于 2 % 的部分：导通损耗整机里已经有了
        let (ea, eb) = (self.te - 20e-9, (self.te + 400e-9).min(self.end));
        let energy = |j: usize| -> f64 {
            let p = |k: usize| if vds[j][k] > 0.02 * bus { vds[j][k] * ids[j][k] } else { 0.0 };
            (1..t.len()).filter(|&k| t[k - 1] >= ea && t[k] <= eb).map(|k| 0.5 * (p(k) + p(k - 1)) * (t[k] - t[k - 1])).sum()
        };
        let es: Vec<f64> = (0..devs.len()).map(energy).collect();
        // 伏秒差 ÷ 电压 = 实际开关比整机里的晚多少
        let area = |p: &mut dyn Iterator<Item = (f64, f64)>| -> f64 {
            let (mut s, mut last) = (0.0, None::<(f64, f64)>);
            for q in p {
                if let Some(l) = last {
                    s += 0.5 * (q.1 + l.1) * (q.0 - l.0);
                }
                last = Some(q);
            }
            s
        };
        let dv = area(&mut t.iter().copied().zip(vds[me].iter().copied())) - area(&mut ideal.iter().copied().chain([(self.end, ideal.last().unwrap().1)]));
        let delay = if self.on { dv } else { -dv } / bus;
        // 20 % ↔ 80 %
        let dvdt = {
            let k0 = t.partition_point(|&x| x < ea);
            let hit = |lv: f64, from: usize, up: bool| (from.max(1)..t.len()).find(|&k| if up { vds[me][k - 1] < lv && vds[me][k] >= lv } else { vds[me][k - 1] > lv && vds[me][k] <= lv })
                .map(|k| (t[k - 1] + (t[k] - t[k - 1]) * (lv - vds[me][k - 1]) / (vds[me][k] - vds[me][k - 1]), k));
            let (l1, l2) = if self.on { (0.8, 0.2) } else { (0.2, 0.8) };
            hit(l1 * bus, k0, !self.on).and_then(|(x, k)| hit(l2 * bus, k, !self.on).map(|(y, _)| 0.6 * bus / (y - x)))
        };
        let (vp, ip) = (peak(&vds[me]), peak(&ids[me]));
        let name = &self.dev.name;
        let path = format!("{stem}.zoom.{name}.{}.csv", if self.on { "on" } else { "off" });
        std::fs::File::create(&path).and_then(|mut f| f.write_all(out.as_bytes())).map_err(|e| tr!("写 {path}：{e}", "cannot write {path}: {e}"))?;
        let num = |v: Option<f64>| v.filter(|v| v.is_finite()).map_or("null".into(), |v| format!("{v:.4e}"));
        let ej: Vec<String> = devs.iter().zip(&es).map(|(d, e)| format!("{}:{e:.4e}", jstr(&d.name))).collect();
        let json = format!(
            "{{\"device\":{},\"event\":\"{}\",\"t_s\":{},\"t0_s\":{ts},\"t1_s\":{},\"csv\":{},\"energy_j\":{{{}}},\"v_peak\":{vp:.4e},\"i_peak\":{ip:.4e},\"dvdt\":{},\"delay_s\":{},\"steps\":{}}}",
            jstr(name), if self.on { "on" } else { "off" }, self.te, self.end, jstr(&path), ej.join(","), num(dvdt), num(Some(delay)), t.len() - 1
        );
        let uj = |e: f64| format!("{:.3} µJ", e * 1e6);
        let rest: Vec<String> = devs.iter().zip(&es).filter(|(d, e)| d.name != *name && e.abs() > 1e-9).map(|(d, e)| format!("{} {}", d.name, uj(*e))).collect();
        let text = tr!("{}（t = {:.6e} s）：{}{}，漏源最高 {vp:.1} V，电流最大 {ip:.2} A → {path}", "{} (t = {:.6e} s): {}{}, peak Vds {vp:.1} V, peak current {ip:.2} A -> {path}",
            what(name, self.on), self.te, uj(es[me]), if rest.is_empty() { String::new() } else { format!(" ({})", rest.join(", ")) });
        Ok(Shot { dev: name.clone(), on: self.on, path, json, text, show: ["v({}.ds)", "i({})", "v({}.gs)"].map(|x| x.replace("{}", name)).to_vec(), energy: es[me] })
    }
}
