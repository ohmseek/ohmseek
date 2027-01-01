// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `ohmseek_ac` 配置文件：一行一项，`键 参数…`，`#` 起注释。格式见 docs/ac.md「命令行」。

use super::sweep::{Cfg, CtlCfg, Inject, PwmCfg};
use crate::circuit::parse_num;
use std::path::Path;

fn num(s: &str) -> Result<f64, String> {
    parse_num(s)
}

fn list(s: &str) -> Result<Vec<f64>, String> {
    s.split(',').filter(|t| !t.trim().is_empty()).map(num).collect()
}

/// 键值对（k=v）和位置参数分开
fn split_kv<'a>(toks: &[&'a str]) -> (Vec<&'a str>, Vec<(&'a str, &'a str)>) {
    let (mut pos, mut kv) = (vec![], vec![]);
    for t in toks {
        match t.split_once('=') {
            Some((k, v)) => kv.push((k, v)),
            None => pos.push(*t),
        }
    }
    (pos, kv)
}

/// 先把 `--set` 的行按键替换 / 追加，再逐行解析。netlist 路径相对 dir。
pub fn parse(text: &str, dir: &Path, sets: &[String]) -> Result<Cfg, String> {
    let mut lines: Vec<(String, String)> = vec![];
    for l in text.lines().chain(sets.iter().map(|s| s.as_str())) {
        let body = l.split('#').next().unwrap().trim();
        if body.is_empty() {
            continue;
        }
        let (k, rest) = body.split_once(char::is_whitespace).unwrap_or((body, ""));
        let k = k.to_ascii_lowercase();
        if let Some(e) = lines.iter_mut().find(|e| e.0 == k) {
            e.1 = rest.trim().to_string();
        } else {
            lines.push((k, rest.trim().to_string()));
        }
    }
    let mut cfg = Cfg::default();
    let mut have_net = false;
    for (k, rest) in &lines {
        let toks: Vec<&str> = rest.split_whitespace().collect();
        let err = |m: &str| tr!("配置 {k}：{m}", "config {k}: {m}");
        let one = || toks.first().copied().ok_or_else(|| err(&tr!("缺参数", "missing argument")));
        match k.as_str() {
            "netlist" => {
                let p = dir.join(one()?);
                let t = std::fs::read_to_string(&p).map_err(|e| err(&tr!("读 {}：{e}", "cannot read {}: {e}", p.display())))?;
                cfg.netlist = crate::spice::device::resolve(&t, &p.to_string_lossy())?.0;
                have_net = true;
            }
            "period" => cfg.period = Some(num(one()?)?),
            "pwm" => {
                let (pos, kv) = split_kv(&toks);
                if pos.is_empty() || pos.len() > 2 {
                    return Err(err(&tr!("格式：pwm 主门极 [互补门极] d= dead= mode=natural|regular dmin= dmax=", "format: pwm MAIN_GATE [COMPLEMENTARY_GATE] d= dead= mode=natural|regular dmin= dmax=")));
                }
                let mut p = PwmCfg { gh: pos[0].into(), gl: pos.get(1).map(|s| s.to_string()), dead: 0.0, d: 0.5, natural: true, dmin: 0.0, dmax: 1.0 };
                for (key, v) in kv {
                    match key {
                        "d" => p.d = num(v)?,
                        "dead" => p.dead = num(v)?,
                        "dmin" => p.dmin = num(v)?,
                        "dmax" => p.dmax = num(v)?,
                        "mode" => {
                            p.natural = match v {
                                "natural" => true,
                                "regular" => false,
                                _ => return Err(err(&tr!("mode 只认 natural / regular", "mode must be natural or regular"))),
                            }
                        }
                        _ => return Err(err(&tr!("不认识的键 {key}", "unknown key {key}"))),
                    }
                }
                cfg.pwm = Some(p);
            }
            "ctl" => {
                let (pos, kv) = split_kv(&toks);
                if !pos.is_empty() {
                    return Err(err(&tr!("格式：ctl probe= ref= b=b0,b1,… a=1,a1,… [delay=1]", "format: ctl probe= ref= b=b0,b1,... a=1,a1,... [delay=1]")));
                }
                let mut c = CtlCfg { probe: String::new(), reference: 0.0, b: vec![], a: vec![1.0], delay: 1 };
                for (key, v) in kv {
                    match key {
                        "probe" => c.probe = v.into(),
                        "ref" => c.reference = num(v)?,
                        "b" => c.b = list(v)?,
                        "a" => c.a = list(v)?,
                        "delay" => c.delay = num(v)? as usize,
                        _ => return Err(err(&tr!("不认识的键 {key}", "unknown key {key}"))),
                    }
                }
                if c.probe.is_empty() || c.b.is_empty() {
                    return Err(err(&tr!("要 probe= 和 b=", "probe= and b= are required")));
                }
                cfg.ctl = Some(c);
            }
            "inject" => {
                let (pos, kv) = split_kv(&toks);
                cfg.inject = match (pos.first().copied(), kv.iter().find(|e| e.0 == "source")) {
                    (Some("duty"), None) => Inject::Duty,
                    (Some("loop"), None) => Inject::Loop,
                    (None, Some((_, s))) => Inject::Source(s.to_string()),
                    _ => return Err(err(&tr!("格式：inject duty | loop | source=电源名 [amp=]", "format: inject duty | loop | source=SOURCE_NAME [amp=]"))),
                };
                for (key, v) in kv {
                    match key {
                        "source" => {}
                        "amp" => cfg.amp = num(v)?,
                        _ => return Err(err(&tr!("不认识的键 {key}", "unknown key {key}"))),
                    }
                }
            }
            "out" => cfg.outs = toks.iter().map(|s| s.to_string()).collect(),
            "sweep" => {
                if toks.len() < 3 {
                    return Err(err(&tr!("格式：sweep 起始频率 终止频率 点数 [log|lin]", "format: sweep F_START F_STOP POINTS [log|lin]")));
                }
                let (f1, f2, n) = (num(toks[0])?, num(toks[1])?, num(toks[2])? as usize);
                if n < 1 || f1 <= 0.0 || f2 < f1 {
                    return Err(err(&tr!("频率范围或点数不对", "invalid frequency range or point count")));
                }
                let lin = toks.get(3) == Some(&"lin");
                cfg.freqs = (0..n)
                    .map(|i| {
                        let r = if n == 1 { 0.0 } else { i as f64 / (n - 1) as f64 };
                        if lin { f1 + (f2 - f1) * r } else { f1 * (f2 / f1).powf(r) }
                    })
                    .collect();
            }
            "freqs" => cfg.freqs = toks.iter().map(|s| num(s)).collect::<Result<_, _>>()?,
            "samples" => cfg.samples = num(one()?)? as usize,
            "warm" => cfg.warm = num(one()?)? as usize,
            "tol" => cfg.tol = num(one()?)?,
            "ftol" => cfg.ftol = num(one()?)?,
            "maxm" => cfg.maxm = num(one()?)? as usize,
            "maxit" => cfg.max_it = num(one()?)? as usize,
            _ => return Err(tr!("配置：不认识的项 {k}", "config: unknown item {k}")),
        }
    }
    if !have_net {
        return Err(tr!("配置：缺 netlist", "config: netlist is missing"));
    }
    if cfg.freqs.is_empty() {
        return Err(tr!("配置：缺 sweep / freqs", "config: sweep or freqs is missing"));
    }
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_spec_with_set() {
        let dir = std::env::temp_dir().join("ohmseek_ac_spec_test");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("n.cir"), "V V1 a 0 1\nR R1 a 0 1\n").unwrap();
        let txt = "netlist n.cir  # 网表\npwm GH GL d=0.4 dead=50n mode=regular\ninject duty amp=2e-3\nout v(vo) i(L1)\nsweep 100 10k 3\n";
        let c = parse(txt, &dir, &["inject source=Vin amp=0.1".into(), "ctl probe=v(vo) ref=5 b=0.1,-0.09 a=1,-1".into()]).unwrap();
        assert_eq!(c.inject, Inject::Source("Vin".into()));
        assert_eq!(c.amp, 0.1);
        let p = c.pwm.unwrap();
        assert!(!p.natural && p.gl.as_deref() == Some("GL") && (p.dead - 50e-9).abs() < 1e-20);
        assert_eq!(c.freqs.len(), 3);
        assert!((c.freqs[1] - 1e3).abs() < 1e-9);
        let k = c.ctl.unwrap();
        assert_eq!((k.b, k.a, k.delay), (vec![0.1, -0.09], vec![1.0, -1.0], 1));
        assert!(parse("pwm GH\n", &dir, &[]).is_err());
    }
}
