// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `ohmseek model`（看厂家模型、算参数）和 `ohmseek spice`（直接跑一份 SPICE 网表）。

use super::{device, net, sim};
use crate::circuit::parse_num;
use std::io::Write;
use std::path::Path;

/// ohmseek model 文件 [模型名 von=… 键=值…]
pub fn model(a: &[String]) -> Result<(), String> {
    let usage = || tr!("用法：ohmseek model 模型文件            列出里面的模型\n      ohmseek model 模型文件 名字 von=6 [voff=0] [temp=25] [id=电流] [pins=dgs]   算出 ron、vf、rd 和 Coss 表", "usage: ohmseek model FILE            list the models in it\n       ohmseek model FILE NAME von=6 [voff=0] [temp=25] [id=CURRENT] [pins=dgs]   compute ron, vf, rd and the Coss table");
    let f = a.first().ok_or_else(usage)?;
    let Some(name) = a.get(1) else {
        let all = net::catalog(Path::new(f))?;
        if all.is_empty() {
            return Err(tr!("{f} 里没有 .subckt 也没有 .model", "{f} has no .subckt and no .model"));
        }
        for (n, ty, pins) in all {
            println!("{n}  {}", if ty.is_empty() { format!(".subckt  {}", pins.join(" ")) } else { format!(".model  {ty}") });
        }
        return Ok(());
    };
    let kv: Vec<(String, String)> = a[2..].iter().map(|t| t.split_once('=').map(|(k, v)| (k.to_ascii_lowercase(), v.to_string())).ok_or_else(usage)).collect::<Result<_, _>>()?;
    let d = device::one(Path::new(f), name, &kv)?;
    eprintln!("{}", d.summary());
    eprintln!("{}", d.params().iter().map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>().join(" "));
    println!("{}", d.json());
    Ok(())
}

/// ohmseek spice 网表 [--out x.csv] [--save "v(a) i(v1)"] [--reltol 1e-3] [--hmax 秒]：跑网表里的 .tran 或 .dc
pub fn spice(a: &[String]) -> Result<(), String> {
    let f = a.first().ok_or_else(|| tr!("用法：ohmseek spice 网表 [--out x.csv] [--save \"v(a) i(v1)\"] [--reltol 1e-3] [--hmax 秒]", "usage: ohmseek spice NETLIST [--out x.csv] [--save \"v(a) i(v1)\"] [--reltol 1e-3] [--hmax SECONDS]"))?;
    let arg = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1));
    let num = |k: &str| arg(k).map(|v| parse_num(v).map_err(|e| format!("{k}: {e}"))).transpose();
    let c = net::load(f)?;
    for w in &c.warn {
        eprintln!("{}", tr!("[ohmseek] 提示：{w}", "[ohmseek] note: {w}"));
    }
    let want: Vec<String> = arg("--save").map_or_else(|| c.names.clone(), |s| s.to_lowercase().split_whitespace().map(String::from).collect());
    let idx: Vec<usize> = want
        .iter()
        .map(|w| c.names.iter().position(|n| n == w).ok_or_else(|| tr!("没有信号 {w}（有：{}）", "no signal {w} (available: {})", c.names.join(" "))))
        .collect::<Result<_, _>>()?;
    let (tran, dc) = (c.tran, c.dc.clone());
    let mut o = sim::Opt::default();
    if let Some(r) = num("--reltol")? {
        if !(1e-8..=0.1).contains(&r) {
            return Err(tr!("--reltol 要在 1e-8 到 0.1 之间", "--reltol must be between 1e-8 and 0.1"));
        }
        o.reltol = r;
    }
    let path = arg("--out").cloned().unwrap_or_else(|| "ohmseek_out.csv".into());
    let err = |e: std::io::Error| tr!("写 {path}：{e}", "cannot write {path}: {e}");
    let mut w = std::io::BufWriter::new(std::fs::File::create(&path).map_err(err)?);
    writeln!(w, "{},{}", dc.as_ref().map_or("t_s", |d| d.0.as_str()), want.join(",")).map_err(err)?;
    let (mut bad, mut rows) = (None, 0usize);
    let mut line = |t: f64, x: &[f64]| {
        let mut s = format!("{t}");
        for &i in &idx {
            s += &format!(",{:.9e}", x[i]);
        }
        rows += 1;
        if let Err(e) = writeln!(w, "{s}") {
            bad.get_or_insert(e);
        }
    };
    let mut s = sim::Sim::new(c, o);
    let r = if let Some((src, from, to, st)) = dc {
        if st == 0.0 || (to - from) * st < 0.0 {
            return Err(tr!(".dc 的步长方向不对", "the step of .dc has the wrong sign"));
        }
        s.dc(&src, from, to, st, None, |v, x, _| line(v, x))
    } else if let Some((stop, start, h)) = tran {
        s.tran(stop, num("--hmax")?.unwrap_or(h), |t, x| {
            if t >= start {
                line(t, x);
            }
        })
    } else {
        return Err(tr!("网表里没有 .tran 或 .dc", "the netlist has no .tran and no .dc"));
    };
    if let Some(e) = bad {
        return Err(err(e));
    }
    w.flush().map_err(err)?;
    r?;
    eprintln!("{}", tr!("[ohmseek] {rows} 行 → {path}", "[ohmseek] {rows} rows -> {path}"));
    Ok(())
}
