// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! ohmseek_ac：小信号频率响应与环路补偿（设计和全部格式见 docs/ac.md）。
//!
//!     ohmseek_ac sweep  <配置.ac> [-o 结果.csv] [--set "行"]…     第 1 层：时域注入扫频
//!     ohmseek_ac lin    <配置.ac> [-o 结果.csv] [--set "行"]…     第 2 层：周期小信号模型（同一配置，只认 inject duty）
//!     ohmseek_ac design <被控对象.csv> --col 名 --type pi|t2|t3|pr --fc F --pm P [--fs F] [--delay N]
//!                     [--disc prewarp|tustin|zoh] [--f0 --fb --kr] [--probe 名 --ref V] [-o 环路.csv]   第 3 层

use ohmseek::ac::comp::{self, Disc, Kind, Spec};
use ohmseek::ac::{lin, spec, sweep, Cx};
use ohmseek::circuit::parse_num;
use ohmseek::{lang, tr};
use std::path::Path;
use std::time::Instant;

fn main() {
    ohmseek::cores::allow_big_cores();
    if let Err(e) = run() {
        eprintln!("{}", tr!("[ohmseek_ac] 错误：{e}", "[ohmseek_ac] error: {e}"));
        std::process::exit(2);
    }
}

fn usage() -> &'static str {
    lang::pick(
        "用法（格式详见 docs/ac.md）：
  ohmseek_ac sweep  <配置.ac> [-o 结果.csv] [--set \"行\"]…   时域注入扫频
  ohmseek_ac lin    <配置.ac> [-o 结果.csv] [--set \"行\"]…   周期小信号模型（开环占空比输入）
  ohmseek_ac design <被控对象.csv> --col 列名 --type pi|t2|t3|pr --fc 穿越频率 --pm 相位裕度
                  [--fs 采样频率] [--delay 周期数(默认 1)] [--disc prewarp|tustin|zoh(默认 prewarp)]
                  [--f0 谐振频率 --fb 带宽 --kr Kr/Kp（pr 用）] [--probe 探针 --ref 参考值] [--fmin --fmax] [-o 环路.csv]
  --lang zh|en   提示语言
Ohmseek，Copyright (C) 2026 宁波锐克尔电子有限公司，按 AGPL-3.0-only 发布",
        "usage (file formats: docs/ac.md):
  ohmseek_ac sweep  <config.ac> [-o result.csv] [--set \"line\"]...   frequency sweep by time-domain injection
  ohmseek_ac lin    <config.ac> [-o result.csv] [--set \"line\"]...   periodic small-signal model (open-loop duty input)
  ohmseek_ac design <plant.csv> --col COLUMN --type pi|t2|t3|pr --fc CROSSOVER_HZ --pm PHASE_MARGIN_DEG
                  [--fs SAMPLE_RATE] [--delay PERIODS (default 1)] [--disc prewarp|tustin|zoh (default prewarp)]
                  [--f0 RESONANCE --fb BANDWIDTH --kr Kr/Kp (for pr)] [--probe PROBE --ref REFERENCE] [--fmin --fmax] [-o loop.csv]
  --lang zh|en   message language
Ohmseek is free software under AGPL-3.0-only; copyright holder: see README",
    )
}

/// 位置参数、-o、--set（可重复）、其余 --键 值
struct Args {
    pos: Vec<String>,
    out: Option<String>,
    sets: Vec<String>,
    kv: Vec<(String, String)>,
}

impl Args {
    fn get(&self, k: &str) -> Option<&str> {
        self.kv.iter().find(|e| e.0 == k).map(|e| e.1.as_str())
    }
    fn num(&self, k: &str) -> Result<Option<f64>, String> {
        self.get(k).map(|v| parse_num(v).map_err(|e| tr!("--{k}：{e}", "--{k}: {e}"))).transpose()
    }
}

fn parse_args(a: &[String]) -> Result<Args, String> {
    let mut r = Args { pos: vec![], out: None, sets: vec![], kv: vec![] };
    let mut i = 0;
    while i < a.len() {
        let s = a[i].as_str();
        let val = || a.get(i + 1).cloned().ok_or_else(|| tr!("{s} 后面要值", "{s} needs a value"));
        match s {
            "-o" | "--out" => {
                r.out = Some(val()?);
                i += 1;
            }
            "--set" => {
                r.sets.push(val()?);
                i += 1;
            }
            _ if s.starts_with("--") => {
                r.kv.push((s[2..].to_string(), val()?));
                i += 1;
            }
            _ => r.pos.push(s.to_string()),
        }
        i += 1;
    }
    Ok(r)
}

fn default_out(spec_path: &str, suffix: &str) -> String {
    let p = Path::new(spec_path);
    let stem = p.file_stem().and_then(|s| s.to_str()).unwrap_or("ohmseek_ac");
    p.with_file_name(format!("{stem}_{suffix}.csv")).to_string_lossy().into_owned()
}

fn load_spec(args: &Args) -> Result<(String, sweep::Cfg), String> {
    if !args.kv.is_empty() {
        return Err(tr!("sweep / lin 不认识选项 --{}\n{}", "unknown option --{} for sweep / lin\n{}", args.kv[0].0, usage()));
    }
    let path = args.pos.first().ok_or(usage())?.clone();
    let text = std::fs::read_to_string(&path).map_err(|e| tr!("读 {path}：{e}", "cannot read {path}: {e}"))?;
    let dir = Path::new(&path).parent().unwrap_or(Path::new("."));
    let cfg = spec::parse(&text, dir, &args.sets)?;
    Ok((path, cfg))
}

fn fmt_list(v: &[f64]) -> String {
    v.iter().map(|x| format!("{x:e}")).collect::<Vec<_>>().join(",")
}

fn fmt_margins(m: &comp::Margins) -> String {
    let o = |v: Option<f64>, d: usize| v.map_or(tr!("无", "none"), |x| format!("{x:.d$}"));
    let cr: Vec<String> = m.crossings.iter().map(|(f, p)| format!("{f:.2} Hz/{p:.2}°")).collect();
    format!(
        "fc_hz={} pm_deg={} gm_db={} f180_hz={} crossings=[{}]",
        o(m.fc, 3), o(m.pm, 3), o(m.gm_db, 3), o(m.f180, 3), cr.join(" ")
    )
}

fn design_cmd(args: &Args) -> Result<(), String> {
    let path = args.pos.first().ok_or(usage())?;
    let col = args.get("col").ok_or_else(|| tr!("要 --col（被控对象列名，如 v(vo)@tk）", "--col is required (plant column name, e.g. v(vo)@tk)"))?;
    let plant = comp::read_plant_csv(path, col)?;
    let req = |k: &str| args.num(k)?.ok_or_else(|| tr!("要 --{k}", "--{k} is required"));
    let kind = match args.get("type").ok_or_else(|| tr!("要 --type pi|t2|t3|pr", "--type pi|t2|t3|pr is required"))? {
        "pi" => Kind::Pi,
        "t2" => Kind::Type2,
        "t3" => Kind::Type3,
        "pr" => Kind::Pr { f0: req("f0")?, fb: args.num("fb")?.unwrap_or(1.0), kr: req("kr")? },
        t => return Err(tr!("--type 不认识 {t}", "unknown --type {t}")),
    };
    let fs = args.num("fs")?;
    let disc = match args.get("disc").unwrap_or("prewarp") {
        "prewarp" => Disc::Prewarp,
        "tustin" => Disc::Tustin,
        "zoh" => Disc::Zoh,
        d => return Err(tr!("--disc 不认识 {d}", "unknown --disc {d}")),
    };
    let delay = args.num("delay")?.unwrap_or(if fs.is_some() { 1.0 } else { 0.0 }) as usize;
    let sp = Spec { kind, fc: req("fc")?, pm: args.num("pm")?.unwrap_or(45.0), fs, delay, disc };
    let (pf1, pf2) = plant.range();
    let frange = (args.num("fmin")?.unwrap_or(pf1).max(pf1), args.num("fmax")?.unwrap_or(pf2).min(pf2));
    let g = |f: f64| plant.at(f);
    let d = comp::design(&g, frange, &sp)?;
    println!("{}", tr!("plant: {path} 列 {col}，{:.4e} ~ {:.4e} Hz", "plant: {path} column {col}, {:.4e} to {:.4e} Hz", pf1, pf2));
    println!("type: {:?}  fc_spec_hz={} pm_spec_deg={} fs={} delay={} disc={:?}", sp.kind, sp.fc, sp.pm,
        fs.map_or(tr!("无", "none"), |v| format!("{v}")), delay, disc);
    for (k, v) in &d.params {
        println!("param {k}={v:e}");
    }
    println!("{}", tr!("cs_num={}  # C(s) 分子，s 升幂", "cs_num={}  # numerator of C(s), ascending powers of s", fmt_list(&d.cs.num)));
    println!("{}", tr!("cs_den={}  # C(s) 分母，s 升幂", "cs_den={}  # denominator of C(s), ascending powers of s", fmt_list(&d.cs.den)));
    println!("margins_cont: {}", fmt_margins(&d.cont));
    if let (Some(cd), Some(m)) = (&d.cd, &d.disc) {
        println!("{}", tr!("cd_b={}  # C_d 分子，z^-1 升幂", "cd_b={}  # numerator of C_d, ascending powers of z^-1", fmt_list(&cd.b)));
        println!("{}", tr!("cd_a={}  # C_d 分母，z^-1 升幂，a0 = 1", "cd_a={}  # denominator of C_d, ascending powers of z^-1, a0 = 1", fmt_list(&cd.a)));
        println!("margins_disc: {}", fmt_margins(m));
        println!(
            "ctl probe={} ref={} b={} a={} delay={delay}",
            args.get("probe").unwrap_or(ohmseek::lang::pick("<探针>", "<probe>")),
            args.get("ref").unwrap_or(ohmseek::lang::pick("<参考值>", "<reference>")),
            fmt_list(&cd.b),
            fmt_list(&cd.a)
        );
    }
    if let Some(out) = &args.out {
        // 在被控对象数据的频点上列出 C、L（连续设计环路、数字环路）
        let dl = |f: f64| fs.map_or(Cx::real(1.0), |fs| Cx::cis(-2.0 * std::f64::consts::PI * f * delay as f64 / fs));
        let mut s = String::from("f,G.db,G.deg,C.db,C.deg,L.db,L.deg");
        if d.cd.is_some() {
            s.push_str(",Cd.db,Cd.deg,Ld.db,Ld.deg");
        }
        s.push('\n');
        let mut f = pf1;
        let n = 400;
        for i in 0..=n {
            if i > 0 {
                f = pf1 * (pf2 / pf1).powf(i as f64 / n as f64);
            }
            let gv = plant.at(f).unwrap();
            let c = d.cs.at_f(f);
            let l = c * gv * dl(f);
            s.push_str(&format!("{f:e},{:.6},{:.4},{:.6},{:.4},{:.6},{:.4}", gv.db(), gv.deg(), c.db(), c.deg(), l.db(), l.deg()));
            if let (Some(cd), Some(fs)) = (&d.cd, fs) {
                if f < fs / 2.0 {
                    let c = cd.at_f(f, fs);
                    let l = c * gv * dl(f);
                    s.push_str(&format!(",{:.6},{:.4},{:.6},{:.4}", c.db(), c.deg(), l.db(), l.deg()));
                } else {
                    s.push_str(",,,,");
                }
            }
            s.push('\n');
        }
        std::fs::write(out, s).map_err(|e| tr!("写 {out}：{e}", "cannot write {out}: {e}"))?;
        eprintln!("{}", tr!("写 {out}", "wrote {out}"));
    }
    Ok(())
}

fn run() -> Result<(), String> {
    let all: Vec<String> = lang::init(std::env::args().skip(1))?;
    let cmd = all.first().ok_or(usage())?.clone();
    let args = parse_args(&all[1..])?;
    match cmd.as_str() {
        "sweep" => {
            let (path, cfg) = load_spec(&args)?;
            let out = args.out.clone().unwrap_or_else(|| default_out(&path, "sweep"));
            let t0 = Instant::now();
            let pts = sweep::run(&cfg, |p| {
                let first = p.t.or(p.g.first().copied()).unwrap_or_default();
                eprintln!("{}", tr!(
                    "f = {:.6e} Hz（要求 {:.4e}）M = {:5} 迭代 {} 残差 {:.1e}  {:.3} dB {:.2}°{}", "f = {:.6e} Hz (requested {:.4e}) M = {:5} iterations {} residual {:.1e}  {:.3} dB {:.2} deg{}",
                    p.f, p.f_req, p.m, p.iters, p.res, first.db(), first.deg(),
                    if p.clipped > 0 { tr!("  限幅 {} 次！", "  duty clipped {} times!", p.clipped) } else { String::new() }
                ));
            })?;
            sweep::write_csv(&out, &cfg.outs, &pts)?;
            eprintln!("{}", tr!("写 {out}：{} 个频点，{:.2} s，稳态单周期雅可比谱半径 ρ = {:.6}", "wrote {out}: {} frequency points, {:.2} s, spectral radius of the one-period steady-state Jacobian = {:.6}", pts.len(), t0.elapsed().as_secs_f64(),
                pts.first().map_or(f64::NAN, |p| p.rho)));
            Ok(())
        }
        "lin" => {
            let (path, cfg) = load_spec(&args)?;
            let out = args.out.clone().unwrap_or_else(|| default_out(&path, "lin"));
            let t0 = Instant::now();
            let pts = lin::run(&cfg)?;
            sweep::write_csv(&out, &cfg.outs, &pts)?;
            eprintln!("{}", tr!("写 {out}：{} 个频点，{:.3} s（周期小信号模型）", "wrote {out}: {} frequency points, {:.3} s (periodic small-signal model)", pts.len(), t0.elapsed().as_secs_f64()));
            Ok(())
        }
        "design" => design_cmd(&args),
        _ => Err(usage().into()),
    }
}
