// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 逐事件轨迹的落盘格式（ohmseek 命令行和带控制器的程序共用；下游可视化 / 模态切分脚本读它）。
//!
//! CSV 列：t_s, kind（0 子步 / 1 事件前 / 2 事件后 / 3 过零）, ev（过零的 watch 下标）, g(门极)…, s(开关)…, 全部探针。
//! meta.json：网表信息、门极 / 开关 / MOSFET 组成 / watch 名单、行数、统计；调用方可再塞额外字段。
//!
//! 带控制器的程序（固件在环等）只想记一段时间窗：用 [`Window`]（`--trace t0 t1`）在 t0 打开仿真器记录、t1 取走，
//! 结束时 [`write_files`] 写出 `<out>.trace.csv` + `<out>.trace.meta.json`。

use crate::circuit::{parse_num, Circuit};
use crate::numfmt::push_sci;
use crate::sim::{to_ticks, Row, Sim};
use std::io::Write;

/// 逐事件轨迹时间窗 [t0, t1]（刻度）。调用方把 [`Window::next_edge`] 并进自己的下一个采样时刻，
/// 每到一个采样时刻调 [`Window::poll`]；仿真结束调 [`Window::finish`] 取走记下的行（窗口还开着就收尾）。
#[derive(Debug)]
pub struct Window {
    pub t0: i64,
    pub t1: i64,
    on: bool,
    done: bool,
    rows: Option<Vec<Row>>,
}

impl Window {
    /// t0、t1 单位秒，要 0 ≤ t0 < t1
    pub fn new(t0: f64, t1: f64) -> Result<Window, String> {
        if !(t1 > t0 && t0 >= 0.0) {
            return Err(tr!("--trace t0 t1 要 0 ≤ t0 < t1", "--trace t0 t1 requires 0 <= t0 < t1"));
        }
        Ok(Window { t0: to_ticks(t0), t1: to_ticks(t1), on: false, done: false, rows: None })
    }

    /// 命令行里的 `--trace t0 t1`；没有这个参数返回 None
    pub fn from_args(args: &[String]) -> Result<Option<Window>, String> {
        let Some(i) = args.iter().position(|a| a == "--trace") else {
            return Ok(None);
        };
        let g = |k: usize| args.get(i + k).and_then(|s| s.parse::<f64>().ok()).ok_or_else(|| tr!("--trace 要两个数：t0 t1", "--trace needs two numbers: t0 t1"));
        Window::new(g(1)?, g(2)?).map(Some)
    }

    /// 下一个要停下来的刻度（窗口没开 = t0，开着 = t1，已经关了 = None）
    pub fn next_edge(&self) -> Option<i64> {
        if self.done {
            None
        } else if self.on {
            Some(self.t1)
        } else {
            Some(self.t0)
        }
    }

    pub fn is_on(&self) -> bool {
        self.on
    }

    /// 到了 now（刻度）：过了 t0 打开记录，过了 t1 取走
    pub fn poll(&mut self, sim: &mut Sim, now: i64) {
        if self.done {
            return;
        }
        if !self.on && now >= self.t0 {
            self.on = true;
            sim.rec = Some(vec![]);
        } else if self.on && now >= self.t1 {
            self.rows = sim.rec.take();
            self.on = false;
            self.done = true;
        }
    }

    /// 仿真结束：窗口还开着就收尾；返回记下的行（没进过窗口返回 None）
    pub fn finish(&mut self, sim: &mut Sim) -> Option<Vec<Row>> {
        if self.on {
            self.rows = sim.rec.take();
            self.on = false;
            self.done = true;
        }
        self.rows.take()
    }
}

/// 命令行的 `--trace t0 t1`（数值可带后缀），要 0 ≤ t0 < t1 ≤ tend；没有这个参数返回 None
pub fn window_arg(args: &[String], tend: f64) -> Result<Option<(f64, f64)>, String> {
    let Some(i) = args.iter().position(|a| a == "--trace") else { return Ok(None) };
    let g = |k: usize| args.get(i + k).ok_or_else(|| tr!("--trace 要两个数：t0 t1", "--trace needs two numbers: t0 t1")).and_then(|s| parse_num(s));
    let (a, b) = (g(1)?, g(2)?);
    if !(0.0 <= a && a < b && b <= tend) {
        return Err(tr!("--trace t0 t1 要 0 ≤ t0 < t1 ≤ tend", "--trace t0 t1 requires 0 <= t0 < t1 <= tend"));
    }
    Ok(Some((a, b)))
}

/// 只记指定的列：各类信号的下标，按用户写的顺序
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Keep {
    pub gates: Vec<usize>,
    pub switches: Vec<usize>,
    pub probes: Vec<usize>,
}

impl Keep {
    /// 空格分开的列名（和 CSV 表头一样写：探针名、v(节点)、i(元件)、g(门极)、s(开关)），重复的只算一次
    pub fn parse(c: &Circuit, names: &str) -> Result<Keep, String> {
        let mut k = Keep::default();
        for n in names.split_whitespace() {
            let inner = |p: &str| n.strip_prefix(p).and_then(|x| x.strip_suffix(')'));
            let (list, i) = if let Some(i) = c.probe_index(n) {
                (&mut k.probes, i)
            } else if let Some(i) = inner("g(").and_then(|g| c.gates.iter().position(|x| x.name == g)) {
                (&mut k.gates, i)
            } else if let Some(i) = inner("s(").and_then(|s| c.switches.iter().position(|x| x.name == s)) {
                (&mut k.switches, i)
            } else {
                return Err(tr!("--keep 里的 {n} 不是这个电路的信号（写法同 CSV 表头：探针名、v(节点)、i(元件)、g(门极)、s(开关)）", "--keep: {n} is not a signal of this circuit (write it as in the CSV header: a .probe name, v(node), i(element), g(gate) or s(switch))"));
            };
            if !list.contains(&i) {
                list.push(i);
            }
        }
        if k == Keep::default() {
            return Err(tr!("--keep 后面要写信号名，几个用空格分开、外面加引号，例如 --keep \"iL Vo\"", "--keep needs signal names, separated by spaces inside quotes, for example --keep \"iL Vo\""));
        }
        Ok(k)
    }

    fn all(c: &Circuit) -> Keep {
        Keep { gates: (0..c.gates.len()).collect(), switches: (0..c.switches.len()).collect(), probes: (0..c.probes.len()).collect() }
    }

    /// 命令行里的 `--keep "名字 名字"`；没有这个参数返回 None
    pub fn from_args(args: &[String], c: &Circuit) -> Result<Option<Keep>, String> {
        args.iter().position(|a| a == "--keep").map(|i| Keep::parse(c, args.get(i + 1).filter(|s| !s.starts_with("--")).map_or("", |s| s))).transpose()
    }
}

/// 每控制周期一行的 CSV 里落在窗口 [a, b] 的行，另加窗口开始前的最后一行（网页看开关细节时用）
pub fn samples_in(csv: &str, a: f64, b: f64) -> String {
    let t = |l: &str| l.split(',').next().and_then(|t| t.parse::<f64>().ok()).unwrap_or(f64::NAN);
    let rows: Vec<&str> = csv.lines().skip(1).collect();
    let i0 = rows.partition_point(|l| t(l) <= a).saturating_sub(1);
    csv.lines().take(1).chain(rows[i0..].iter().copied().take_while(|l| t(l) <= b)).flat_map(|l| [l, "\n"]).collect()
}

/// 写 `<out 去掉 .csv>.trace.csv` 和 `.trace.meta.json`（`extra` 同 [`meta_json`]）。返回两个路径。
pub fn write_files(c: &Circuit, sim: &Sim, rows: &[Row], out: &str, netlist: &str, extra: &str) -> Result<(String, String), String> {
    let stem = out.strip_suffix(".csv").unwrap_or(out);
    let p = format!("{stem}.trace.csv");
    write_csv(c, rows, sim.keep.as_ref(), &p)?;
    let mp = format!("{stem}.trace.meta.json");
    std::fs::write(&mp, meta_json(c, sim, netlist, rows.len(), extra)).map_err(|e| tr!("{mp}：{e}", "{mp}: {e}"))?;
    Ok((p, mp))
}

pub fn jstr(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

/// 写 CSV。`keep`：记录时用的列（和 `Sim::keep` 一致），None = 全部。`exact`：时间列用最短往返表示（同一时刻的多行要能逐位比较）；数值列 9 位有效数字。
pub fn write_csv(c: &Circuit, rows: &[Row], keep: Option<&Keep>, path: &str) -> Result<(), String> {
    let k = keep.cloned().unwrap_or_else(|| Keep::all(c));
    let mut f = std::io::BufWriter::new(std::fs::File::create(path).map_err(|e| tr!("写 {path}：{e}", "cannot write {path}: {e}"))?);
    let mut hdr = vec!["t_s".to_string(), "kind".into(), "ev".into()];
    hdr.extend(k.gates.iter().map(|&i| format!("g({})", c.gates[i].name)));
    hdr.extend(k.switches.iter().map(|&i| format!("s({})", c.switches[i].name)));
    hdr.extend(k.probes.iter().map(|&i| c.probes[i].name.clone()));
    writeln!(f, "{}", hdr.join(",")).map_err(|e| e.to_string())?;
    let mut line = String::with_capacity(64 + 16 * k.probes.len());
    for r in rows {
        line.clear();
        line += &format!("{},{},{}", r.t, r.kind, r.ev);
        for i in &k.gates {
            line += if r.gates >> i & 1 == 1 { ",1" } else { ",0" };
        }
        for i in &k.switches {
            line += if r.bits >> i & 1 == 1 { ",1" } else { ",0" };
        }
        for &v in &r.vals {
            line.push(',');
            push_sci(&mut line, v);
        }
        writeln!(f, "{line}").map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// meta.json 正文。`extra` 是额外的 `"键":值` 片段（不带外层逗号，可为空）。
pub fn meta_json(c: &Circuit, sim: &Sim, netlist: &str, rows: usize, extra: &str) -> String {
    let st = &sim.stats;
    let mosfets: Vec<String> = c
        .mosfets
        .iter()
        .map(|m| {
            format!(
                "{{\"name\":{},\"channel\":{},\"diode\":{},\"coss\":{},\"gate\":{}}}",
                jstr(&m.name),
                jstr(&c.switches[m.ch].name),
                jstr(&c.switches[m.d].name),
                jstr(&format!("{}.coss", m.name)),
                jstr(&m.gate)
            )
        })
        .collect();
    let sep = if extra.is_empty() { "" } else { "," };
    format!(
        "{{\"schema\":\"ohmseek.run/v0\",\"netlist\":{},\"title\":{},\"states\":{},\"unknowns\":{},\"modes_built\":{},\
\"gates\":[{}],\"switches\":[{}],\"mosfets\":[{}],\"watch\":[{}],\"rows\":{},\
\"stats\":{{\"substeps\":{},\"gate_events\":{},\"diode_events\":{},\"zero_crossings\":{},\"line_events\":{},\"root_iters\":{},\"expm_calls\":{},\"forced_commutations\":{},\"inductor_cuts\":{},\"inductor_cut_j\":{:e}}}{sep}{extra}}}",
        jstr(netlist),
        jstr(&c.title),
        c.nd,
        c.n,
        sim.n_modes(),
        c.gates.iter().map(|g| jstr(&g.name)).collect::<Vec<_>>().join(","),
        c.switches.iter().map(|s| jstr(&s.name)).collect::<Vec<_>>().join(","),
        mosfets.join(","),
        c.watch.iter().map(|&w| jstr(&c.probes[w].name)).collect::<Vec<_>>().join(","),
        rows,
        st.substeps,
        st.gate_events,
        st.diode_events,
        st.zero_crossings,
        st.line_events,
        st.root_iters,
        st.expm_calls,
        st.forced_commutations,
        st.inductor_cuts,
        st.inductor_cut_j,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::from_ticks;

    /// 时间窗只记 [t0, t1]：第一行在 t0 附近、最后一行不晚于 t1；窗口外不记；参数检查
    #[test]
    fn window_records_only_inside() {
        let c = Circuit::parse("V V1 a 0 1\nR R1 a b 1k\nC C1 b 0 1u\n").unwrap();
        let mut sim = Sim::new(&c, 1e-6).unwrap();
        let mut w = Window::new(2e-4, 5e-4).unwrap();
        let mut t = 0i64;
        let step = to_ticks(5e-5);
        while t < to_ticks(1e-3) {
            let nxt = (t + step).min(w.next_edge().unwrap_or(i64::MAX));
            sim.run_until_tk(nxt).unwrap();
            t = nxt;
            w.poll(&mut sim, t);
        }
        assert!(w.next_edge().is_none() && sim.rec.is_none());
        let rows = w.finish(&mut sim).expect("窗口里应有记录");
        let (a, b) = (rows.first().unwrap().t, rows.last().unwrap().t);
        assert!((a - 2e-4).abs() < 1e-12 && b <= from_ticks(w.t1) + 1e-12 && b > 4.9e-4, "{a} {b}");
        assert!(Window::new(1e-3, 1e-3).is_err());
        let args: Vec<String> = ["x", "--trace", "0.1", "0.2"].iter().map(|s| s.to_string()).collect();
        assert!(Window::from_args(&args).unwrap().is_some());
        assert!(Window::from_args(&args[..1]).unwrap().is_none());
    }
}
