// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! VDMOS：功率管集总模型（三端），厂家低压管的模型常用这一类。公式用两套独立程序的数值核对过。
//! 反向时也乘 1+λ|Vds|；Rds 接在 Rs / Rd 里面；不写 ksubthres 就没有亚阈值电流。

use super::expr::Env;
use super::net::{junction, pairs, Charge, Diode, Flat, Scope};

const KNOWN: [&str; 43] = [
    "vto", "kp", "lambda", "mtriode", "ksubthres", "theta", "rs", "rd", "rg", "rb", "rds", "cgdmax", "cgdmin", "a", "cgs", "cjo", "vj", "m", "fc", "is", "n", "tt", "eg", "xti", "bv", "ibv", "nbv", "tnom",
    "bex", "vtotc", "trs1", "trs2", "trd1", "trd2", "trb1", "trb2", "trg1", "trg2", "pchan", "nchan", "level", "tksubthres", "cgso",
];

/// 只是标注，或只给五脚带热模型的用
fn note(k: &str) -> bool {
    ["mfg", "vds", "ron", "qg", "rthetaja", "rthetajc", "imult", "iexponent"].contains(&k) || (k.len() == 2 && k.starts_with(['r', 'c']) && k.as_bytes()[1].is_ascii_digit())
}

pub fn add(f: &Flat, sc: &Scope, w: &[String], l: &str, kv: &[(String, String)], ms: &Scope) -> Result<(), String> {
    for (k, v) in kv {
        if k == "tksubthres" || (!KNOWN.contains(&k.as_str()) && !note(k)) {
            if ms.eval(v)? != 0.0 {
                return Err(tr!("{} 的 VDMOS 模型用了还不支持的参数 {k}", "the VDMOS model of {} uses parameter {k}, which is not supported yet", w[0]));
            }
        }
    }
    let q = |k: &str, d: f64| -> Result<f64, String> { kv.iter().find(|(x, _)| x == k).map_or(Ok(d), |x| ms.eval(&x.1)) };
    let mult = pairs(l).1.iter().find(|(k, _)| k == "m").map_or(Ok(1.0), |x| sc.eval(&x.1))?;
    let pol = if q("pchan", 0.0)? != 0.0 { -1.0 } else { 1.0 };
    let (t, t0, kq) = (f.temp + 273.15, q("tnom", 27.0)? + 273.15, 8.617333e-5);
    let dt = t - t0;
    let res = |k: &str| -> Result<f64, String> { Ok(q(k, 0.0)? * (1.0 + q(&format!("t{k}1"), 0.0)? * dt + q(&format!("t{k}2"), 0.0)? * dt * dt) / mult) };
    let mut nm = [w[1].clone(), w[2].clone(), w[3].clone()];
    let ext = [sc.node(&w[1])?, sc.node(&w[2])?, sc.node(&w[3])?];
    let mut nd = ext;
    for (i, k) in ["rd", "rg", "rs"].iter().enumerate() {
        let v = res(k)?;
        if v > 0.0 {
            nm[i] = format!("{}_{k}", w[0]);
            nd[i] = sc.node(&nm[i])?;
            f.resistor(ext[i], nd[i], v);
        }
    }
    let [d, g, s] = &nm;
    let rds = q("rds", 0.0)? / mult;
    if rds > 0.0 {
        f.resistor(nd[0], nd[2], rds);
    }
    let v = |a: &str, b: &str| if pol > 0.0 { format!("v({a},{b})") } else { format!("v({b},{a})") };
    let sgn = if pol > 0.0 { "" } else { "-" };

    // 沟道：反向时漏源对调
    let vto = pol * q("vto", 0.0)? + q("vtotc", 0.0)? * dt;
    let kp = q("kp", 1.0)? * (t / t0).powf(q("bex", -1.5)?) * mult;
    let (la, mt, ks, th) = (q("lambda", 0.0)?, q("mtriode", 1.0)?, q("ksubthres", 0.0)?, q("theta", 0.0)?);
    let ids = |gs: &str, ds: &str| {
        let o = if ks > 0.0 { format!("({ks:e}*ln(1+exp(({gs}-({vto:e}))/{ks:e})))") } else { format!("max({gs}-({vto:e}),0)") };
        let x = format!("min({mt:e}*{ds},{o})");
        let den = if th != 0.0 { format!("/(1+{th:e}*{o})") } else { String::new() };
        format!("({kp:e}*(1+{la:e}*{ds})*({o}-0.5*{x})*{x}{den})")
    };
    let (ds, sd) = (v(d, s), v(s, d));
    let i = f.tape(&format!("{sgn}(({ds}>=0)?{}:(-{}))", ids(&v(g, s), &ds), ids(&v(g, d), &sd)), sc)?;
    f.c.borrow_mut().isrc.push((nd[0], nd[2], i));

    // 米勒电容：Vgd>0 走 tanh，<0 走 atan；电荷是它的积分
    let (cmax, cmin, a) = (q("cgdmax", 0.0)? * mult, q("cgdmin", 0.0)? * mult, q("a", 1.0)?);
    if cmax != 0.0 || cmin != 0.0 {
        let c1 = (cmax - cmin) / (1.0 + std::f64::consts::FRAC_PI_2);
        let (c0, k, gd) = (cmax - c1, c1 / a, format!("{a:e}*{}", v(g, d)));
        let ln2 = std::f64::consts::LN_2;
        let text = format!(
            "{sgn}({c0:e}*{}+{k:e}*(({gd}>0)?({gd}+ln(1+exp(-2*{gd}))-{ln2:e}):({gd}*atan({gd})-0.5*ln(1+({gd})*({gd})))))",
            v(g, d)
        );
        let t = f.tape(&text, sc)?;
        f.c.borrow_mut().charges.push(Charge::Expr(nd[1], nd[0], t));
    }
    // Cgso 是 Cgs 的别名，两个都写时后写的生效
    let cgs = kv.iter().rfind(|(k, _)| k == "cgs" || k == "cgso").map_or(Ok(0.0), |x| ms.eval(&x.1))?;
    f.c.borrow_mut().charges.push(Charge::Cap(nd[1], nd[2], cgs * mult));

    // 体二极管跨在外部漏源上，只串 Rb
    let nn = q("n", 1.0)?;
    let is = q("is", 1e-14)? * mult * ((t / t0 - 1.0) * q("eg", 1.11)? / (nn * kq * t)).exp() * (t / t0).powf(q("xti", 3.0)? / nn);
    let mut a = ext[2];
    let rb = res("rb")?;
    if rb > 0.0 {
        a = sc.node(&format!("{}_rb", w[0]))?;
        f.resistor(ext[2], a, rb);
    }
    let (p, n) = if pol > 0.0 { (a, ext[0]) } else { (ext[0], a) };
    let m = q("m", 0.5)?;
    let (vj, cjo) = junction(q("vj", 1.0)?, m, q("cjo", 0.0)? * mult, t, t0);
    let c = &mut f.c.borrow_mut();
    c.diodes.push(Diode { p, n, is, nvt: nn * kq * t, bv: q("bv", f64::INFINITY)?, ibv: q("ibv", 1e-10)? * mult, nvb: q("nbv", 1.0)? * kq * t, cjo, vj, m, fc: q("fc", 0.5)?, tt: q("tt", 0.0)? });
    let k = c.diodes.len() - 1;
    c.charges.push(Charge::Diode(k));
    Ok(())
}
