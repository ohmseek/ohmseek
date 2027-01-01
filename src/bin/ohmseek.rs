// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! ohmseek 命令行：网表 → 仿真 → CSV（+ meta.json）。
//!
//!     ohmseek <网表> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--out 文件.csv] [--html 文件.html] [--tol 1e-9] [--maxit 30] [--lang zh|en]
//!
//! --pss：先求周期稳态（打靶），再记录 K 个周期（默认 1）；周期取 `.period` 或第一个门极的周期。
//! --ctl 控制.c [--trace t0 t1] [--cc 编译器]：网表里的外部门极（`GATE 名字 ext`）由 C 控制代码驱动（接口第 2 版，见
//! `examples/ohmseek_ctl.h` 和 `src/pwm.rs`）。CSV 改成每次控制计算一行：t_s, C 代码读的输入, 登记表变量；
//! --trace 另记这段时间里每次开关动作（`<out>.trace.csv`），网页改看这一段。只编译命令行上给出的文件，网表里不能指定。
//! 收敛 = 相对残差 < --tol，或残差停滞在刻度量化 / 舍入的残差底（meta 里 floor_limited=true，见 Sim::pss_with）。
//! 不带 --pss：从 0 瞬态跑到 --tend，只记录 t ≥ --from 的部分。
//! --keep "名字 名字"：逐事件的波形只记这些列（写法同 CSV 表头），别的不算也不存；不影响仿真结果。
//! .lib + `M … model=名字`：管子的参数从厂家 SPICE 模型里算（src/spice/device.rs）；--zoom [管子]：再用厂家模型
//! 重算最后一次开通和关断（src/spice/zoom.rs），写 `<out>.zoom.<管子>.on.csv` / `.off.csv`。
//! --stat "名字 名字" [T0 T1]：边算边求最小、最大、平均、有效值（src/stat.rs），打印在标准输出，也写进 meta；
//! --no-csv：只要这些数，不写波形。--max-csv MB：波形文件的上限，默认 200，到了就抽稀、保留尖峰（src/table.rs）。
//! --html：另存一个单文件网页（电路图 + 波形），双击就能看；电路图布局取网表旁边的同名 .layout，没有就自动排。
//! 退出码：0 正常；2 出错（含状态发散到 NaN / Inf、稳态打靶没收敛——后者 CSV / meta 照写，meta 里 converged=false）。
//! 电感电流因无续流通路被强制清零时，结束时在 stderr 汇总警告（次数、丢弃储能），meta 的 stats 里也有。
//! CSV 列：t_s, kind（0 子步 / 1 事件前 / 2 事件后 / 3 过零）, ev（过零的 watch 下标）, 门极状态, s(开关) 状态, 全部探针。

use ohmseek::cctl::CtlLib;
use ohmseek::circuit::{parse_num, Circuit};
use ohmseek::pwm::PwmCtl;
use ohmseek::sim::{to_ticks, Sim};
use ohmseek::spice::device::{self, Dev};
use ohmseek::spice::{cmd, zoom::Shot};
use ohmseek::{stat, table, tr, trace};
use std::time::Instant;

fn main() {
    ohmseek::cli::main("ohmseek", run);
}

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter().position(|a| a == k).and_then(|i| args.get(i + 1).cloned())
}

/// 写网页：`csv` 是波形表，C 控制代码（有的话）排在网表前面。标题只写文件名：网页发给别人时不带本机目录
fn page(h: &str, c: &Circuit, path: &str, net: &str, csv: &str, ctl: Option<ohmseek::html::Source>, shots: &[Shot]) -> Result<(), String> {
    let name = ohmseek::html::file_name(path);
    let mut src: Vec<_> = ctl.into_iter().collect();
    src.push(ohmseek::html::Source { name: &name, text: net, control: false, samples: "", vars: &[] });
    let zoom = shots.iter().map(|s| Ok((s.label(), trace::read_for_page(&s.path)?, s.show.clone()))).collect::<Result<Vec<_>, String>>()?;
    ohmseek::html::write(h, [&name, &name], csv, &ohmseek::layout::drawing_for(c, path)?, &src, &zoom)
}

/// 从初值跑瞬态时，提示网表里没写全的初值
fn notes(c: &Circuit) {
    for w in &c.notes {
        eprintln!("{}", tr!("[ohmseek] 提示：{w}", "[ohmseek] note: {w}"));
    }
}

/// 仿真中途停下时，说清楚波形存到了哪、只有一部分
fn partial(e: String, out: &str) -> String {
    tr!("{e}\n  停下之前算好的波形存在 {out}（不完整）", "{e}\n  the waveforms computed before that are in {out} (incomplete)")
}

/// C 控制代码闭环
fn run_ctl(args: &[String], c: &Circuit, path: &str, net: &str, file: &str, devs: &[Dev]) -> Result<(), String> {
    if args.iter().any(|a| a == "--pss" || a == "--from") {
        return Err(tr!("--ctl 不能和 --pss、--from 一起用：控制代码要从 0 开始跑，用 --tend 给时长，用 --trace t0 t1 看其中一段", "--ctl cannot be combined with --pss or --from: control code runs from 0; set the length with --tend and use --trace t0 t1 to look at part of the run"));
    }
    let tend = arg(args, "--tend").ok_or_else(|| tr!("--ctl 要用 --tend 给出仿真时长，例如 --tend 20m", "--ctl needs --tend, the length of the simulation, for example --tend 20m")).and_then(|s| parse_num(&s))?;
    let win = trace::window_arg(args, tend)?;
    let keep = trace::Keep::from_args(args, c)?;
    if keep.is_some() && win.is_none() {
        return Err(tr!("--ctl 时 --keep 只管 --trace 记的波形，要和 --trace t0 t1 一起用；每次控制计算一行的 CSV 有哪些列由 C 代码决定", "with --ctl, --keep selects the columns of --trace, so give --trace t0 t1 too; the columns of the per-step CSV are set by the C code"));
    }
    if flag(args, "--zoom") && win.is_none() {
        return Err(tr!("--ctl 时 --zoom 要和 --trace t0 t1 一起用：从这段逐次开关的波形里挑一次放大", "with --ctl, --zoom needs --trace t0 t1: it picks an event from that window"));
    }
    let bare = no_csv(args)?;
    if bare && win.is_some() {
        return Err(tr!("--no-csv 是不写波形文件，--trace 是要写，只能用一个", "--no-csv writes no waveform files and --trace asks for one; use only one of them"));
    }
    let cap = table::cap_arg(args)?;
    let hmax = arg(args, "--hmax").map(|s| parse_num(&s)).transpose()?.unwrap_or_else(|| c.period.map_or(1e-7, |p| p / 400.0));
    let out = arg(args, "--out").unwrap_or_else(|| "ohmseek_out.csv".into());
    let (lib, ctl_name, ctl_text) = CtlLib::load(c, Some(file), (b"", ""), arg(args, "--cc").as_deref(), 2)?;
    let mut sim = Sim::new(c, hmax)?;
    sim.keep = keep;
    sim.stat = stat::Stat::from_args(args, c, 0, to_ticks(tend), false)?;
    let mut ctl = PwmCtl::new(&lib, c)?;
    notes(c);
    let t0 = Instant::now();
    ctl.no_csv = bare;
    if !bare {
        ctl.csv_to(&out, cap)?;
    }
    let (tp, tmp) = trace::trace_paths(&out);
    let sink = win.map(|w| trace::Sink::create(c, sim.keep.as_ref(), &tp, cap).map(|s| (w, s.strict(flag(args, "--zoom"))))).transpose()?;
    let r = ohmseek::ctl::run_traced(&mut sim, &mut ctl, tend, sink);
    let saved = ctl.csv_end();
    let rows = r.map_err(|e| if bare { e } else { partial(e, &out) })?;
    let saved = saved?;
    let wall = t0.elapsed().as_secs_f64();
    let shots = zoom(args, c, devs, &tp, &out)?;
    let save = |p: &str, s: &str| std::fs::write(p, s).map_err(|e| tr!("写 {p}：{e}", "cannot write {p}: {e}"));
    let extra = format!("\"control\":{},\"wall_s\":{{\"sim\":{wall:.6}}}{}{}", trace::jstr(&ctl_name), extra_json(devs, &shots), results(&sim));
    let extra_out = saved.map_or(String::new(), |n| thinned(&out, n));
    let meta = trace::meta_json(c, &sim, path, saved.map_or(0, |n| n.rows), &format!("{extra}{extra_out}"));
    save(&(out.trim_end_matches(".csv").to_string() + ".meta.json"), &meta)?;
    if let Some(n) = rows {
        save(&tmp, &trace::meta_json(c, &sim, path, n.rows, &format!("{extra}{}", thinned(&tp, n))))?;
    }
    if let Some(h) = arg(args, "--html") {
        let samples = win.map_or(Ok(String::new()), |(a, b)| trace::samples_from(&out, a, b))?;
        let csv = trace::read_for_page(if win.is_some() { &tp } else { &out })?;
        let vars = lib.var_units();
        let src = ohmseek::html::Source { name: &ctl_name, text: &ctl_text, control: true, samples: &samples, vars: &vars };
        page(&h, c, path, net, &csv, Some(src), &shots)?;
    }
    eprintln!("{meta}");
    for w in sim.warnings() {
        eprintln!("{}", tr!("[ohmseek] 警告：{w}", "[ohmseek] warning: {w}"));
    }
    Ok(())
}

/// --no-csv：只要 --stat 的结果，不写波形文件
fn no_csv(args: &[String]) -> Result<bool, String> {
    let on = flag(args, "--no-csv");
    if on && !flag(args, "--stat") {
        return Err(tr!("--no-csv 要和 --stat 一起用，否则没有任何结果", "--no-csv needs --stat, otherwise there is no result"));
    }
    if on && (flag(args, "--html") || flag(args, "--zoom")) {
        return Err(tr!("--html 和 --zoom 要用波形文件，不能和 --no-csv 一起用", "--html and --zoom need the waveform file; do not combine them with --no-csv"));
    }
    Ok(on)
}

/// 打印 --stat 的结果（标准输出，CSV），返回 meta 里的片段
fn results(sim: &Sim) -> String {
    let Some(s) = &sim.stat else { return String::new() };
    let l = s.lines();
    print!("{}", stat::csv(&l));
    format!(",{}", stat::json(&l))
}

/// 波形抽稀过：提示一句，返回 meta 里的片段
fn thinned(path: &str, n: table::Saved) -> String {
    let Some(t) = table::note(path, n) else { return String::new() };
    eprintln!("{}", tr!("[ohmseek] 提示：{t}", "[ohmseek] note: {t}"));
    format!(",\"thinned\":true,\"rows_computed\":{}", n.all)
}

fn flag(args: &[String], k: &str) -> bool {
    args.iter().any(|a| a == k)
}

/// --zoom [管子]：放大最后一次开通、关断；没写这个参数返回空
fn zoom(args: &[String], c: &Circuit, devs: &[Dev], csv: &str, out: &str) -> Result<Vec<Shot>, String> {
    let Some(i) = args.iter().position(|a| a == "--zoom") else { return Ok(vec![]) };
    let who = args.get(i + 1).filter(|a| !a.starts_with("--")).map(String::as_str);
    let (shots, notes) = ohmseek::spice::zoom::run(c, devs, csv, out.trim_end_matches(".csv"), who)?;
    for s in &shots {
        eprintln!("{}", tr!("[ohmseek] 放大 {}", "[ohmseek] zoom: {}", s.text));
    }
    for n in notes {
        eprintln!("{}", tr!("[ohmseek] 提示：{n}", "[ohmseek] note: {n}"));
    }
    Ok(shots)
}

/// meta 里厂家模型和放大的结果
fn extra_json(devs: &[Dev], shots: &[Shot]) -> String {
    let list = |k: &str, v: Vec<String>| if v.is_empty() { String::new() } else { format!(",\"{k}\":[{}]", v.join(",")) };
    list("spice", devs.iter().map(Dev::json).collect()) + &list("zoom", shots.iter().map(|s| s.json.clone()).collect())
}

/// 说明厂家模型算出了什么、哪些用了默认值
fn models(devs: &[Dev], zoom: bool) {
    for (i, d) in devs.iter().enumerate() {
        if devs[..i].iter().all(|x| x.summary() != d.summary()) {
            eprintln!("[ohmseek] {}", d.summary());
        }
    }
    for k in ["rg", "ld"].iter().filter(|_| zoom) {
        let q: Vec<&str> = devs.iter().filter(|d| d.defaults.contains(k)).map(|d| d.name.as_str()).collect();
        if !q.is_empty() {
            let (q, v) = (q.join(" "), if *k == "rg" { "rg=10" } else { "ld=5n" });
            eprintln!("{}", tr!("[ohmseek] 提示：{q} 没写 {k}=，按 {v} 算；开关损耗和它关系很大", "[ohmseek] note: no {k}= given for {q}, {v} is assumed; the switching loss depends strongly on it"));
        }
    }
}

/// 命令行主体（args 不含程序名）；Err = 退出码 2
fn run(args: Vec<String>) -> Result<(), String> {
    let path = args.first().ok_or_else(|| tr!("用法：ohmseek <网表> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--keep \"信号 信号\"] [--stat \"信号 信号\" [T0 T1]] [--no-csv] [--max-csv MB] [--zoom [管子]] [--out x.csv] [--html x.html] [--tol 1e-9] [--maxit 30] [--lang zh|en]\n      ohmseek <网表> --ctl 控制.c --tend T [--trace T0 T1 [--keep \"信号 信号\"]] [--cc 编译器] [--out x.csv] [--html x.html]\n      ohmseek batch    按清单批量跑，按内存和核数自动定同时跑几个\n      ohmseek model    看厂家器件模型，算出 ron、vf、rd 和 Coss 表\n      ohmseek spice    直接跑一份 SPICE 网表（试验）\n      ohmseek report   把问题发给开发者（先给您看内容，按回车才发）\n      ohmseek update   更新到最新版\nOhmseek，Copyright (C) 2026 宁波锐克尔电子有限公司，按 AGPL-3.0-only 发布", "usage: ohmseek <netlist> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--keep \"signal signal\"] [--stat \"signal signal\" [T0 T1]] [--no-csv] [--max-csv MB] [--zoom [Q1]] [--out x.csv] [--html x.html] [--tol 1e-9] [--maxit 30] [--lang en|zh]\n       ohmseek <netlist> --ctl control.c --tend T [--trace T0 T1 [--keep \"signal signal\"]] [--cc compiler] [--out x.csv] [--html x.html]\n       ohmseek batch    run a list of cases, as many at once as memory and cores allow\n       ohmseek model    list a vendor model file, or compute ron, vf, rd and the Coss table\n       ohmseek spice    run a SPICE netlist (experimental)\n       ohmseek report   send a problem to the developers (shows the content first)\n       ohmseek update   update to the latest version\nOhmseek is free software under AGPL-3.0-only; copyright holder: see README"))?;
    match path.as_str() {
        "model" => return cmd::model(&args[1..]),
        "spice" => return cmd::spice(&args[1..]),
        "batch" => return ohmseek::cli::batch::command(&args[1..]),
        _ => {}
    }
    let text = std::fs::read_to_string(path).map_err(|e| tr!("读 {path}：{e}", "cannot read {path}: {e}"))?;
    if flag(&args, "--zoom") && flag(&args, "--keep") {
        return Err(tr!("--zoom 要用到全部波形，不能和 --keep 一起用", "--zoom needs all the waveforms; do not combine it with --keep"));
    }
    let (net, devs) = device::resolve(&text, path)?;
    models(&devs, flag(&args, "--zoom"));
    let num = |k: &str, d: f64| -> Result<f64, String> { arg(&args, k).map(|s| parse_num(&s)).transpose().map(|v| v.unwrap_or(d)) };
    let t_build = Instant::now();
    let c = Circuit::parse(&net)?;
    if args.iter().any(|a| a == "--ctl") {
        let f = arg(&args, "--ctl").ok_or_else(|| tr!("--ctl 后面要写控制代码文件", "--ctl needs a control file after it"))?;
        return run_ctl(&args, &c, path, &text, &f, &devs);
    }
    if let Some(g) = c.gates.iter().find(|g| g.ext) {
        let g = &g.name;
        return Err(tr!("门极 {g} 是外部门极（GATE {g} ext），要用 --ctl 控制.c 给出驱动它的控制代码", "gate {g} is external (GATE {g} ext); give the control code that drives it with --ctl FILE.c"));
    }
    let bare = no_csv(&args)?;
    let cap = table::cap_arg(&args)?;
    let period = c.period.or(c.gates.iter().find(|g| !g.ext).map(|g| g.period));
    let hmax = num("--hmax", period.map_or(1e-6, |p| p / 400.0))?;
    let out = arg(&args, "--out").unwrap_or_else(|| "ohmseek_out.csv".into());
    let mut sim = Sim::new(&c, hmax)?;
    sim.keep = trace::Keep::from_args(&args, &c)?;
    // 从现在记到 t1：波形文件、统计
    let start = |sim: &mut Sim, t1: f64, pss: bool| -> Result<(), String> {
        sim.stat = stat::Stat::from_args(&args, &c, sim.s.tk, to_ticks(t1), pss)?;
        if !bare {
            sim.record_to(trace::Sink::create(&c, sim.keep.as_ref(), &out, cap)?.strict(flag(&args, "--zoom")));
        }
        Ok(())
    };
    let t0 = Instant::now();
    let mut pss_info = String::from("null");
    let mut pss_fail = None;
    let done;
    if args.iter().any(|a| a == "--pss") {
        let p = period.ok_or_else(|| tr!("--pss 要 .period 或门极", "--pss needs .period or a gate"))?;
        let warm = num("--warm", 20.0)? as usize;
        let tol = num("--tol", 1e-9)?;
        let maxit = num("--maxit", 30.0)?;
        if !(maxit >= 1.0) {
            return Err(tr!("--maxit {maxit} 要 ≥ 1", "--maxit {maxit} must be >= 1"));
        }
        let r = sim.pss_with(p, warm, tol, maxit as usize)?;
        let (it, res, fl) = (r.iters, r.residual, r.floor_ratio);
        if !r.converged {
            let why = if r.stalled { ohmseek::lang::pick("残差停滞在残差底以上", "residual stalled above the noise floor") } else { ohmseek::lang::pick("迭代次数用完", "iteration limit reached") };
            let e = tr!(
                "稳态打靶 {it} 次没收敛（{why}）：残差 {res:e}（要求 < {tol:e}；是刻度量化 / 舍入残差底的 {fl:.3e} 倍）；\
                 CSV / meta 照写（converged=false），波形不是稳态", "steady-state shooting did not converge in {it} iterations ({why}): residual {res:e} (required < {tol:e}; {fl:.3e} times the time-tick / rounding noise floor); CSV and meta were still written (converged=false), but the waveforms are not a steady state"
            );
            // 自己把迭代次数调小的不算软件的问题
            pss_fail = Some(if maxit < 30.0 { e } else { ohmseek::cli::report::suspect(e) });
        } else if r.floor_limited {
            eprintln!("{}", tr!("[ohmseek] 提示：稳态打靶残差 {res:e} 达不到 --tol {tol:e}，但已停在刻度量化 / 舍入的残差底以内（{fl:.3e} 倍），按收敛处理", "[ohmseek] note: the shooting residual {res:e} does not reach --tol {tol:e}, but it is within the time-tick / rounding noise floor ({fl:.3e} times), so it is accepted as converged"));
        }
        let hist: Vec<String> = r.history.iter().map(|v| format!("{v:e}")).collect();
        pss_info = format!(
            "{{\"period\":{p},\"warm\":{warm},\"newton_iters\":{it},\"residual\":{res:e},\"tol\":{tol:e},\"floor_ratio\":{fl:e},\
\"converged\":{},\"floor_limited\":{},\"history\":[{}]}}",
            r.converged,
            r.floor_limited,
            hist.join(",")
        );
        let k = num("--record", 1.0)?;
        let t1 = sim.s.t + k * p;
        start(&mut sim, t1, true)?;
        done = sim.run_until(t1);
    } else {
        let tend = num("--tend", period.map_or(1e-3, |p| 10.0 * p))?;
        let from = num("--from", 0.0)?;
        notes(&c);
        if from > 0.0 {
            sim.run_until(from)?;
        }
        start(&mut sim, tend, false)?;
        done = sim.run_until(tend);
    }
    let wall = t0.elapsed().as_secs_f64();
    let rows = sim.record_end();
    done.map_err(|e| if bare { e } else { partial(e, &out) })?;
    let rows = rows?.unwrap_or(table::Saved { rows: 0, all: 0 });
    let shots = if pss_fail.is_none() { zoom(&args, &c, &devs, &out, &out)? } else { vec![] };
    if let Some(h) = arg(&args, "--html") {
        let csv = trace::read_for_page(&out)?;
        page(&h, &c, path, &text, &csv, None, &shots)?;
    }
    let extra = format!(
        "\"pss\":{pss_info},\"wall_s\":{{\"build\":{:.6},\"sim\":{:.6}}}{}{}{}",
        (t0 - t_build).as_secs_f64(),
        wall,
        extra_json(&devs, &shots),
        results(&sim),
        thinned(&out, rows)
    );
    let meta = trace::meta_json(&c, &sim, path, rows.rows, &extra);
    let mpath = out.trim_end_matches(".csv").to_string() + ".meta.json";
    std::fs::write(&mpath, &meta).map_err(|e| tr!("写 {mpath}：{e}", "cannot write {mpath}: {e}"))?;
    eprintln!("{meta}");
    for w in sim.warnings() {
        eprintln!("{}", tr!("[ohmseek] 警告：{w}", "[ohmseek] warning: {w}"));
    }
    pss_fail.map_or(Ok(()), Err)
}

#[cfg(test)]
mod tests {
    use super::run;

    /// 稳态打靶没收敛时命令行返回错误（main 里退出码 2），CSV / meta 照写且 converged=false；
    /// 收敛时正常返回
    #[test]
    fn pss_not_converged_is_error() {
        let dir = std::env::temp_dir().join(format!("ohmseek_cli_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let net = dir.join("llc.cir");
        std::fs::write(&net, include_str!("../../examples/llc_400v12v.cir")).unwrap();
        let go = |extra: &[&str], out: &str| {
            let out = dir.join(out);
            let mut a = vec![net.to_string_lossy().into_owned(), "--pss".into(), "--out".into(), out.to_string_lossy().into_owned()];
            a.extend(extra.iter().map(|s| s.to_string()));
            let r = run(a);
            let meta = std::fs::read_to_string(out.with_extension("meta.json")).unwrap();
            (r, meta)
        };
        let (r, meta) = go(&["--maxit", "1"], "a.csv");
        let e = r.expect_err("1 次迭代不可能收敛，应报错");
        assert!(e.contains("did not converge"), "{e}");
        assert!(meta.contains("\"converged\":false"), "{meta}");
        let (r, meta) = go(&[], "b.csv");
        r.unwrap();
        assert!(meta.contains("\"converged\":true"), "{meta}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
