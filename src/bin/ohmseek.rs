// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! ohmseek 命令行：网表 → 仿真 → CSV（+ meta.json）。
//!
//!     ohmseek <网表> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--out 文件.csv] [--html 文件.html] [--tol 1e-9] [--maxit 30] [--lang zh|en]
//!
//! --pss：先求周期稳态（打靶），再记录 K 个周期（默认 1）；周期取 `.period` 或第一个门极的周期。
//! 收敛 = 相对残差 < --tol，或残差停滞在刻度量化 / 舍入的残差底（meta 里 floor_limited=true，见 Sim::pss_with）。
//! 不带 --pss：从 0 瞬态跑到 --tend，只记录 t ≥ --from 的部分。
//! --html：另存一个单文件网页（电路图 + 波形），双击就能看；电路图布局取网表旁边的同名 .layout，没有就自动排。
//! 退出码：0 正常；2 出错（含状态发散到 NaN / Inf、稳态打靶没收敛——后者 CSV / meta 照写，meta 里 converged=false）。
//! 电感电流因无续流通路被强制清零时，结束时在 stderr 汇总警告（次数、丢弃储能），meta 的 stats 里也有。
//! CSV 列：t_s, kind（0 子步 / 1 事件前 / 2 事件后 / 3 过零）, ev（过零的 watch 下标）, 门极状态, s(开关) 状态, 全部探针。

use ohmseek::circuit::{parse_num, Circuit};
use ohmseek::sim::Sim;
use ohmseek::{lang, tr, trace};
use std::time::Instant;

fn main() {
    if let Err(e) = lang::init(std::env::args().skip(1)).and_then(run) {
        eprintln!("{}", tr!("[ohmseek] 错误：{e}", "[ohmseek] error: {e}"));
        std::process::exit(2);
    }
}

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter().position(|a| a == k).and_then(|i| args.get(i + 1).cloned())
}


/// 命令行主体（args 不含程序名）；Err = 退出码 2
fn run(args: Vec<String>) -> Result<(), String> {
    let path = args.first().ok_or_else(|| tr!("用法：ohmseek <网表> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--out x.csv] [--html x.html] [--tol 1e-9] [--maxit 30] [--lang zh|en]\nOhmseek，Copyright (C) 2026 宁波锐克尔电子有限公司，按 AGPL-3.0-only 发布", "usage: ohmseek <netlist> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H] [--out x.csv] [--html x.html] [--tol 1e-9] [--maxit 30] [--lang en|zh]\nOhmseek is free software under AGPL-3.0-only; copyright holder: see README"))?;
    let text = std::fs::read_to_string(path).map_err(|e| tr!("读 {path}：{e}", "cannot read {path}: {e}"))?;
    let num = |k: &str, d: f64| -> Result<f64, String> { arg(&args, k).map(|s| parse_num(&s)).transpose().map(|v| v.unwrap_or(d)) };
    let t_build = Instant::now();
    let c = Circuit::parse(&text)?;
    let period = c.period.or(c.gates.iter().find(|g| !g.ext).map(|g| g.period));
    let hmax = num("--hmax", period.map_or(1e-6, |p| p / 400.0))?;
    let out = arg(&args, "--out").unwrap_or_else(|| "ohmseek_out.csv".into());
    let mut sim = Sim::new(&c, hmax)?;
    let t0 = Instant::now();
    let mut pss_info = String::from("null");
    let mut pss_fail = None;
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
            pss_fail = Some(tr!(
                "稳态打靶 {it} 次没收敛（{why}）：残差 {res:e}（要求 < {tol:e}；是刻度量化 / 舍入残差底的 {fl:.3e} 倍）；\
                 CSV / meta 照写（converged=false），波形不是稳态", "steady-state shooting did not converge in {it} iterations ({why}): residual {res:e} (required < {tol:e}; {fl:.3e} times the time-tick / rounding noise floor); CSV and meta were still written (converged=false), but the waveforms are not a steady state"
            ));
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
        sim.rec = Some(vec![]);
        let t1 = sim.s.t + k * p;
        sim.run_until(t1)?;
    } else {
        let tend = num("--tend", period.map_or(1e-3, |p| 10.0 * p))?;
        let from = num("--from", 0.0)?;
        if from > 0.0 {
            sim.run_until(from)?;
        }
        sim.rec = Some(vec![]);
        sim.run_until(tend)?;
    }
    let wall = t0.elapsed().as_secs_f64();
    let rows = sim.rec.take().unwrap();
    trace::write_csv(&c, &rows, &out)?;
    if let Some(h) = arg(&args, "--html") {
        let csv = std::fs::read_to_string(&out).map_err(|e| tr!("读 {out}：{e}", "cannot read {out}: {e}"))?;
        // 标题只写文件名：网页发给别人时不带本机目录
        let name = ohmseek::html::file_name(path);
        let src = [ohmseek::html::Source { name: &name, text: &text, control: false, samples: "", vars: &[] }];
        ohmseek::html::write(&h, [&name, &name], &csv, &ohmseek::layout::drawing_for(&c, path)?, &src)?;
    }
    let extra = format!(
        "\"pss\":{pss_info},\"wall_s\":{{\"build\":{:.6},\"sim\":{:.6}}}",
        (t0 - t_build).as_secs_f64(),
        wall
    );
    let meta = trace::meta_json(&c, &sim, path, rows.len(), &extra);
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
