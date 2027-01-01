// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `--stat "信号 信号" [T0 T1]`：边算边求最小、最大、平均、有效值，不用先写出波形再读回来。
//!
//! 取样点和写波形时完全一样（开关动作前后各一点、动作后加密），窗口的两头正好落在取样点上。
//! 平均和有效值按时间加权：相邻两点之间当直线积分。

use crate::circuit::{parse_num, Circuit};
use crate::numfmt::push_sci;
use crate::sim::to_ticks;
use crate::trace::{jstr, Keep};

#[derive(Clone, Copy)]
struct Acc {
    min: (f64, f64),
    max: (f64, f64),
    last: f64,
    int: f64,
    sq: f64,
}

/// 一个时间窗里的几个信号
struct Win {
    names: Vec<String>,
    probes: Vec<usize>,
    t0: i64,
    t1: i64,
    /// 第一点、最近一点的时刻（s）
    span: Option<(f64, f64)>,
    done: bool,
    acc: Vec<Acc>,
}

/// 一个信号的结果。时间单位 s
#[derive(Clone, Debug)]
pub struct Line {
    pub signal: String,
    /// 从、到、最小、最小的时刻、最大、最大的时刻、平均、有效值
    pub v: [f64; 8],
}

pub const COLUMNS: [&str; 8] = ["from", "to", "min", "t_min", "max", "t_max", "mean", "rms"];

pub struct Stat {
    wins: Vec<Win>,
}

impl Stat {
    /// 命令行里所有的 `--stat`；没写时间窗的用 `[t0, t1]`（刻度）。`fixed` = 不许自己写时间窗（稳态）
    pub fn from_args(args: &[String], c: &Circuit, t0: i64, t1: i64, fixed: bool) -> Result<Option<Stat>, String> {
        let mut wins = vec![];
        for i in (0..args.len()).filter(|&i| args[i] == "--stat") {
            let names = args.get(i + 1).filter(|s| !s.starts_with("--")).map_or("", |s| s);
            let k = Keep::parse(c, names).map_err(|e| e.replace("--keep", "--stat"))?;
            if !k.gates.is_empty() || !k.switches.is_empty() {
                return Err(tr!("--stat 只能统计电压、电流和 .probe 信号，不能写 g(…)、s(…)", "--stat takes voltages, currents and .probe signals, not g(...) or s(...)"));
            }
            let own: Vec<&String> = args[i + 2..].iter().take_while(|s| !s.starts_with("--")).collect();
            let (a, b) = match own[..] {
                [] => (t0, t1),
                [a, b] if !fixed => (to_ticks(parse_num(a)?), to_ticks(parse_num(b)?)),
                [_, _] => return Err(tr!("稳态（--pss）时 --stat 统计记录的全部周期，不能另写时间", "with --pss, --stat covers the recorded periods; do not give it a time window")),
                _ => return Err(tr!("--stat 后面是信号名（几个用空格分开、外面加引号），再后面可以写开始和结束两个时间，例如 --stat \"iL Vo\" 1m 2m", "--stat takes signal names in one pair of quotes, then optionally a start and an end time, for example --stat \"iL Vo\" 1m 2m")),
            };
            if !(t0 <= a && a < b && b <= t1) {
                let (x, y) = (crate::sim::from_ticks(t0), crate::sim::from_ticks(t1));
                return Err(tr!("--stat 的时间窗要从早到晚，并且在 {x:e} s 到 {y:e} s 之间", "the time window of --stat must run forward and lie between {x:e} s and {y:e} s"));
            }
            wins.push(Win { names: k.probes.iter().map(|&i| c.probes[i].name.clone()).collect(), probes: k.probes, t0: a, t1: b, span: None, done: false, acc: vec![] });
        }
        Ok((!wins.is_empty()).then_some(Stat { wins }))
    }

    /// 有窗口开着：要按写波形那样取样
    pub fn on(&self, tk: i64) -> bool {
        self.wins.iter().any(|w| !w.done && w.t0 <= tk)
    }

    /// 该补一点：窗口该开还没开，或者该关还没关
    pub fn due(&self, tk: i64) -> bool {
        self.wins.iter().any(|w| !w.done && (w.t1 <= tk || (w.t0 <= tk && w.span.is_none())))
    }

    /// 下一个要停下来取样的刻度
    pub fn next_edge(&self, tk: i64) -> i64 {
        self.wins.iter().flat_map(|w| [w.t0, w.t1]).filter(|&e| e > tk).min().unwrap_or(i64::MAX)
    }

    /// 取一点；`val(i)` 是探针 i 此刻的值
    pub fn put(&mut self, tk: i64, t: f64, val: impl Fn(usize) -> f64) {
        for w in self.wins.iter_mut().filter(|w| !w.done && w.t0 <= tk) {
            let dt = w.span.map_or(0.0, |s| t - s.1);
            for (k, &i) in w.probes.iter().enumerate() {
                let v = val(i);
                let Some(a) = w.acc.get_mut(k) else {
                    w.acc.push(Acc { min: (v, t), max: (v, t), last: v, int: 0.0, sq: 0.0 });
                    continue;
                };
                if v < a.min.0 {
                    a.min = (v, t);
                }
                if v > a.max.0 {
                    a.max = (v, t);
                }
                a.int += 0.5 * dt * (a.last + v);
                a.sq += dt * (a.last * a.last + a.last * v + v * v) / 3.0;
                a.last = v;
            }
            w.span = Some((w.span.map_or(t, |s| s.0), t));
            w.done = tk >= w.t1;
        }
    }

    pub fn lines(&self) -> Vec<Line> {
        let mut r = vec![];
        for w in &self.wins {
            let Some((a, b)) = w.span else { continue };
            for (n, c) in w.names.iter().zip(&w.acc) {
                let (m, q) = if b > a { (c.int / (b - a), (c.sq / (b - a)).max(0.0).sqrt()) } else { (c.last, c.last.abs()) };
                r.push(Line { signal: n.clone(), v: [a, b, c.min.0, c.min.1, c.max.0, c.max.1, m, q] });
            }
        }
        r
    }
}

fn sci(v: f64) -> String {
    let mut s = String::new();
    push_sci(&mut s, v);
    s
}

/// 表格：表头一行，每个信号一行。名字里有逗号的（v(a,b)）加引号
pub fn csv(l: &[Line]) -> String {
    let mut s = format!("signal,{}\n", COLUMNS.join(","));
    for l in l {
        s += &if l.signal.contains(',') { format!("\"{}\"", l.signal) } else { l.signal.clone() };
        for v in l.v {
            s.push(',');
            s += &sci(v);
        }
        s.push('\n');
    }
    s
}

/// meta.json 里的 `"stat":[…]`
pub fn json(l: &[Line]) -> String {
    let one = |l: &Line| format!("{{\"signal\":{},{}}}", jstr(&l.signal), COLUMNS.iter().zip(l.v).map(|(k, v)| format!("\"{k}\":{}", sci(v))).collect::<Vec<_>>().join(","));
    format!("\"stat\":[{}]", l.iter().map(one).collect::<Vec<_>>().join(","))
}
