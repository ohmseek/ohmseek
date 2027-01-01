// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 表达式：文本 → 语法树 → 运算带（tape），反向自动求导。
//!
//! 收敛的关键在 exp：每个 exp 节点记住上一次迭代的自变量，跳得太远就在限幅点上线性化（推广的 pnjlim）。
//! 迭代收敛时自变量不再跳，值就是真指数，公式没有被改。ln(1+exp(u)) 直接认成一个运算，不溢出也不用限幅。

use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq)]
pub enum Ast {
    Num(f64),
    Id(String),
    V(String, Option<String>),
    I(String),
    Call(String, Vec<Ast>),
    Un(char, Box<Ast>),
    Bin(&'static str, Box<Ast>, Box<Ast>),
    If(Box<Ast>, Box<Ast>, Box<Ast>),
}

/// 带后缀的数：30m、1meg、2.2u、30mV；返回 (值, 用掉的字符数)
pub fn number(s: &[u8]) -> Option<(f64, usize)> {
    let mut i = 0;
    let d = |i: usize| i < s.len() && s[i].is_ascii_digit();
    while d(i) {
        i += 1;
    }
    if i < s.len() && s[i] == b'.' {
        i += 1;
        while d(i) {
            i += 1;
        }
    }
    if i == 0 || (i == 1 && s[0] == b'.') {
        return None;
    }
    if i < s.len() && s[i] == b'e' {
        let j = i + 1 + usize::from(i + 1 < s.len() && (s[i + 1] == b'+' || s[i + 1] == b'-'));
        if d(j) {
            i = j;
            while d(i) {
                i += 1;
            }
        }
    }
    let mut v: f64 = std::str::from_utf8(&s[..i]).ok()?.parse().ok()?;
    let r = &s[i..];
    let (m, _) = if r.starts_with(b"meg") {
        (1e6, 3)
    } else if r.starts_with(b"mil") {
        (25.4e-6, 3)
    } else {
        match r.first() {
            Some(b't') => (1e12, 1),
            Some(b'g') => (1e9, 1),
            Some(b'k') => (1e3, 1),
            Some(b'm') => (1e-3, 1),
            Some(b'u') => (1e-6, 1),
            Some(b'n') => (1e-9, 1),
            Some(b'p') => (1e-12, 1),
            Some(b'f') => (1e-15, 1),
            Some(b'a') => (1e-18, 1),
            _ => (1.0, 0),
        }
    };
    v *= m;
    while i < s.len() && s[i].is_ascii_alphabetic() {
        i += 1; // 单位字母
    }
    Some((v, i))
}

struct P<'a> {
    s: &'a [u8],
    i: usize,
}

pub fn parse(text: &str) -> Result<Ast, String> {
    let t = text.to_lowercase();
    let mut p = P { s: t.as_bytes(), i: 0 };
    let a = p.tern().map_err(|e| tr!("{e}，表达式：{text}", "{e}, in expression: {text}"))?;
    p.ws();
    if p.i < p.s.len() {
        return Err(tr!("看不懂「{}」，表达式：{text}", "cannot parse '{}' in expression: {text}", String::from_utf8_lossy(&p.s[p.i..])));
    }
    Ok(a)
}

const LEVELS: [&[&str]; 7] = [&["||", "|"], &["&&", "&"], &["==", "!=", "<>"], &["<=", ">=", "<", ">"], &["+", "-"], &["*", "/"], &[]];

impl P<'_> {
    fn ws(&mut self) {
        while self.i < self.s.len() && (self.s[self.i].is_ascii_whitespace() || self.s[self.i] == b'{' || self.s[self.i] == b'}') {
            self.i += 1; // 花括号在表达式里只是界限
        }
    }
    fn eat(&mut self, c: &str) -> bool {
        self.ws();
        if self.s[self.i..].starts_with(c.as_bytes()) {
            self.i += c.len();
            return true;
        }
        false
    }
    fn tern(&mut self) -> Result<Ast, String> {
        let c = self.bin(0)?;
        if self.eat("?") {
            let a = self.tern()?;
            if !self.eat(":") {
                return Err(tr!("? 后面缺 :", "':' expected after '?'"));
            }
            let b = self.tern()?;
            return Ok(Ast::If(Box::new(c), Box::new(a), Box::new(b)));
        }
        Ok(c)
    }
    fn bin(&mut self, l: usize) -> Result<Ast, String> {
        if l == 6 {
            return self.unary();
        }
        let mut a = self.bin(l + 1)?;
        'o: loop {
            self.ws();
            for op in LEVELS[l] {
                if self.s[self.i..].starts_with(op.as_bytes()) {
                    if *op == "*" && self.s[self.i..].starts_with(b"**") {
                        continue;
                    }
                    self.i += op.len();
                    let b = self.bin(l + 1)?;
                    a = Ast::Bin(op, Box::new(a), Box::new(b));
                    continue 'o;
                }
            }
            return Ok(a);
        }
    }
    fn unary(&mut self) -> Result<Ast, String> {
        for c in ['-', '+', '!', '~'] {
            if self.eat(c.encode_utf8(&mut [0; 4])) {
                let a = self.unary()?;
                return Ok(if c == '+' { a } else { Ast::Un(if c == '-' { '-' } else { '!' }, Box::new(a)) });
            }
        }
        let a = self.atom()?;
        if self.eat("**") || self.eat("^") {
            let b = self.unary()?; // 右结合，指数可带负号
            return Ok(Ast::Bin("**", Box::new(a), Box::new(b)));
        }
        Ok(a)
    }
    fn atom(&mut self) -> Result<Ast, String> {
        self.ws();
        if self.eat("(") {
            let a = self.tern()?;
            self.eat(")"); // 有的厂家库末尾少一个右括号，不计较
            return Ok(a);
        }
        if let Some((v, n)) = number(&self.s[self.i..]) {
            self.i += n;
            return Ok(Ast::Num(v));
        }
        let b = self.i;
        while self.i < self.s.len() && (self.s[self.i].is_ascii_alphanumeric() || b"_$.#".contains(&self.s[self.i])) {
            self.i += 1;
        }
        if b == self.i {
            return Err(tr!("这里缺一个数或名字（第 {} 个字符）", "a number or a name is expected at character {}", b + 1));
        }
        let id = String::from_utf8_lossy(&self.s[b..self.i]).into_owned();
        if !self.eat("(") {
            return Ok(Ast::Id(id));
        }
        if id == "v" || id == "i" {
            let b = self.i;
            while self.i < self.s.len() && self.s[self.i] != b')' {
                self.i += 1;
            }
            let raw = String::from_utf8_lossy(&self.s[b..self.i]).into_owned();
            self.i = (self.i + 1).min(self.s.len());
            let mut it = raw.split(',').map(|x| x.trim().to_string());
            let a = it.next().unwrap_or_default();
            return Ok(if id == "v" { Ast::V(a, it.next()) } else { Ast::I(a) });
        }
        let mut args = vec![];
        if !self.eat(")") {
            loop {
                args.push(self.tern()?);
                if self.eat(",") {
                    continue;
                }
                self.eat(")");
                break;
            }
        }
        Ok(Ast::Call(id, args))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum K {
    Const,
    Var, // a = 未知量序号
    Time,
    Add,
    Sub,
    Mul,
    Div,
    Pow,  // x**y：y 为整数时按符号，否则 |x|**y
    Pwr,  // |x|**y
    Pwrs, // sgn(x)|x|**y
    Neg,
    Abs,
    Sqrt,
    Exp, // a = 自变量，b = 限幅记忆序号
    Ln,
    Softplus,
    Sin,
    Cos,
    Tan,
    Atan,
    Atan2,
    Asin,
    Acos,
    Sinh,
    Cosh,
    Tanh,
    Asinh,
    Acosh,
    Atanh,
    Min,
    Max,
    Sgn,
    Floor,
    Lt,
    Le,
    Eq,
    And,
    Or,
    Not,
    Sel, // a ? b : c
}

#[derive(Clone, Copy, Debug)]
pub struct Op {
    pub k: K,
    a: u32,
    b: u32,
    c: u32,
    v: f64,
}

/// 一条编译好的表达式。`ops` 最后一个不一定是结果，结果在 `out`。
#[derive(Clone, Debug, Default)]
pub struct Tape {
    ops: Vec<Op>,
    out: u32,
    /// 用到的未知量（去重）
    pub vars: Vec<u32>,
    var_ops: Vec<u32>,
    val: Vec<f64>,
    adj: Vec<f64>,
    /// 每个 exp 上一次的自变量
    mem: Vec<f64>,
    pub uses_time: bool,
}

pub trait Env {
    fn node(&self, name: &str) -> Result<Option<usize>, String>;
    fn branch(&self, name: &str) -> Result<usize, String>;
    fn param(&self, name: &str) -> Result<Option<f64>, String>;
    fn func(&self, name: &str) -> Option<(Vec<String>, Ast)>;
}

#[derive(Default)]
pub struct Builder {
    ops: Vec<Op>,
    seen: HashMap<(u8, u32, u32, u32, u64), u32>,
    nexp: u32,
    depth: usize,
}

fn sgn(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

fn pow(x: f64, y: f64) -> f64 {
    if y.fract() == 0.0 && y.abs() < 1e9 {
        x.powi(y as i32)
    } else {
        x.abs().powf(y)
    }
}

/// 纯函数求值（不含 Var / Time / 限幅）
fn calc(k: K, x: f64, y: f64, z: f64) -> f64 {
    let b = |c: bool| f64::from(u8::from(c));
    match k {
        K::Add => x + y,
        K::Sub => x - y,
        K::Mul => x * y,
        K::Div => x / y,
        K::Pow => pow(x, y),
        K::Pwr => x.abs().powf(y),
        K::Pwrs => sgn(x) * x.abs().powf(y),
        K::Neg => -x,
        K::Abs => x.abs(),
        K::Sqrt => x.max(0.0).sqrt(),
        K::Exp => x.min(700.0).exp(),
        K::Ln => x.max(1e-300).ln(),
        K::Softplus => {
            if x > 36.0 {
                x
            } else {
                x.exp().ln_1p()
            }
        }
        K::Sin => x.sin(),
        K::Cos => x.cos(),
        K::Tan => x.tan(),
        K::Atan => x.atan(),
        K::Atan2 => x.atan2(y),
        K::Asin => x.clamp(-1.0, 1.0).asin(),
        K::Acos => x.clamp(-1.0, 1.0).acos(),
        K::Sinh => x.clamp(-300.0, 300.0).sinh(),
        K::Cosh => x.clamp(-300.0, 300.0).cosh(),
        K::Tanh => x.tanh(),
        K::Asinh => x.asinh(),
        K::Acosh => x.max(1.0).acosh(),
        K::Atanh => x.clamp(-1.0 + 1e-15, 1.0 - 1e-15).atanh(),
        K::Min => x.min(y),
        K::Max => x.max(y),
        K::Sgn => sgn(x),
        K::Floor => x.floor(),
        K::Lt => b(x < y),
        K::Le => b(x <= y),
        K::Eq => b(x == y),
        K::And => b(x > 0.5 && y > 0.5),
        K::Or => b(x > 0.5 || y > 0.5),
        K::Not => b(x <= 0.5),
        K::Sel => {
            if x > 0.5 {
                y
            } else {
                z
            }
        }
        K::Const | K::Var | K::Time => unreachable!(),
    }
}

impl Builder {
    fn push(&mut self, k: K, a: u32, b: u32, c: u32, v: f64) -> u32 {
        let key = (k as u8, a, b, c, v.to_bits());
        if let Some(&i) = self.seen.get(&key) {
            return i;
        }
        let i = self.ops.len() as u32;
        self.ops.push(Op { k, a, b, c, v });
        self.seen.insert(key, i);
        i
    }
    pub fn num(&mut self, v: f64) -> u32 {
        self.push(K::Const, 0, 0, 0, v)
    }
    fn cv(&self, i: u32) -> Option<f64> {
        let o = self.ops[i as usize];
        (o.k == K::Const).then_some(o.v)
    }
    fn op(&mut self, k: K, a: u32, b: u32, c: u32) -> u32 {
        let un = !matches!(k, K::Add | K::Sub | K::Mul | K::Div | K::Pow | K::Pwr | K::Pwrs | K::Atan2 | K::Min | K::Max | K::Lt | K::Le | K::Eq | K::And | K::Or | K::Sel);
        let (ca, cb, cc) = (self.cv(a), if un { Some(0.0) } else { self.cv(b) }, if k == K::Sel { self.cv(c) } else { Some(0.0) });
        if let (Some(x), Some(y), Some(z)) = (ca, cb, cc) {
            return self.num(calc(k, x, y, z));
        }
        match (k, ca, cb) {
            (K::Sel, Some(x), _) => return if x > 0.5 { b } else { c },
            (K::Mul, Some(x), _) if x == 0.0 => return a,
            (K::Mul, _, Some(y)) if y == 0.0 => return b,
            (K::Mul, Some(x), _) if x == 1.0 => return b,
            (K::Mul | K::Div, _, Some(y)) if y == 1.0 => return a,
            (K::Add, Some(x), _) if x == 0.0 => return b,
            (K::Add | K::Sub, _, Some(y)) if y == 0.0 => return a,
            _ => {}
        }
        if k == K::Ln {
            // ln(1 + exp(u))
            let o = self.ops[a as usize];
            if o.k == K::Add {
                for (x, y) in [(o.a, o.b), (o.b, o.a)] {
                    if self.cv(x) == Some(1.0) && self.ops[y as usize].k == K::Exp {
                        let u = self.ops[y as usize].a;
                        return self.push(K::Softplus, u, 0, 0, 0.0);
                    }
                }
            }
        }
        if un {
            self.push(k, a, 0, 0, 0.0)
        } else {
            self.push(k, a, b, c, 0.0)
        }
    }

    pub fn lower(&mut self, e: &Ast, env: &dyn Env, local: &HashMap<String, u32>) -> Result<u32, String> {
        Ok(match e {
            Ast::Num(v) => self.num(*v),
            Ast::Id(s) => {
                if let Some(&i) = local.get(s) {
                    i
                } else if let Some(v) = env.param(s)? {
                    self.num(v)
                } else {
                    match s.as_str() {
                        "time" => self.push(K::Time, 0, 0, 0, 0.0),
                        "pi" => self.num(std::f64::consts::PI),
                        _ => return Err(tr!("没定义的参数 {s}", "undefined parameter {s}")),
                    }
                }
            }
            Ast::V(a, b) => {
                let n = |s: &mut Self, x: &str| -> Result<u32, String> {
                    Ok(match env.node(x)? {
                        None => s.num(0.0),
                        Some(i) => s.push(K::Var, i as u32, 0, 0, 0.0),
                    })
                };
                let p = n(self, a)?;
                match b {
                    None => p,
                    Some(b) => {
                        let q = n(self, b)?;
                        if p == q {
                            self.num(0.0)
                        } else {
                            self.op(K::Sub, p, q, 0)
                        }
                    }
                }
            }
            Ast::I(a) => {
                let i = env.branch(a)?;
                self.push(K::Var, i as u32, 0, 0, 0.0)
            }
            Ast::Un(c, a) => {
                let a = self.lower(a, env, local)?;
                self.op(if *c == '-' { K::Neg } else { K::Not }, a, 0, 0)
            }
            Ast::If(c, a, b) => {
                let (c, a, b) = (self.lower(c, env, local)?, self.lower(a, env, local)?, self.lower(b, env, local)?);
                self.op(K::Sel, c, a, b)
            }
            Ast::Bin(o, a, b) => {
                let (a, b) = (self.lower(a, env, local)?, self.lower(b, env, local)?);
                match *o {
                    "+" => self.op(K::Add, a, b, 0),
                    "-" => self.op(K::Sub, a, b, 0),
                    "*" => self.op(K::Mul, a, b, 0),
                    "/" => self.op(K::Div, a, b, 0),
                    "**" => self.op(K::Pow, a, b, 0),
                    "<" => self.op(K::Lt, a, b, 0),
                    ">" => self.op(K::Lt, b, a, 0),
                    "<=" => self.op(K::Le, a, b, 0),
                    ">=" => self.op(K::Le, b, a, 0),
                    "==" => self.op(K::Eq, a, b, 0),
                    "&" | "&&" => self.op(K::And, a, b, 0),
                    "|" | "||" => self.op(K::Or, a, b, 0),
                    _ => {
                        let e = self.op(K::Eq, a, b, 0);
                        self.op(K::Not, e, 0, 0)
                    }
                }
            }
            Ast::Call(f, args) => {
                if let Some((ps, body)) = env.func(f) {
                    if ps.len() != args.len() {
                        return Err(tr!("函数 {f} 要 {} 个参数，给了 {} 个", "function {f} takes {} arguments, {} given", ps.len(), args.len()));
                    }
                    self.depth += 1;
                    if self.depth > 100 {
                        return Err(tr!("函数 {f} 互相调用，没完没了", "function {f} calls itself without end"));
                    }
                    let mut m = HashMap::new();
                    for (p, a) in ps.into_iter().zip(args) {
                        let v = self.lower(a, env, local)?;
                        m.insert(p, v);
                    }
                    let r = self.lower(&body, env, &m)?;
                    self.depth -= 1;
                    return Ok(r);
                }
                let a: Vec<u32> = args.iter().map(|x| self.lower(x, env, local)).collect::<Result<_, _>>()?;
                let one = |k: K| (k, 1usize);
                let (k, n) = match f.as_str() {
                    "abs" => one(K::Abs),
                    "sqrt" => one(K::Sqrt),
                    "exp" => one(K::Exp),
                    "ln" | "log" => one(K::Ln),
                    "sin" => one(K::Sin),
                    "cos" => one(K::Cos),
                    "tan" => one(K::Tan),
                    "atan" | "arctan" => one(K::Atan),
                    "asin" => one(K::Asin),
                    "acos" => one(K::Acos),
                    "sinh" => one(K::Sinh),
                    "cosh" => one(K::Cosh),
                    "tanh" => one(K::Tanh),
                    "asinh" => one(K::Asinh),
                    "acosh" => one(K::Acosh),
                    "atanh" => one(K::Atanh),
                    "sgn" | "sign" => one(K::Sgn),
                    "floor" | "int" => one(K::Floor),
                    "min" => (K::Min, 2),
                    "max" => (K::Max, 2),
                    "pow" => (K::Pow, 2),
                    "pwr" => (K::Pwr, 2),
                    "pwrs" => (K::Pwrs, 2),
                    "atan2" => (K::Atan2, 2),
                    "if" => (K::Sel, 3),
                    "log10" => {
                        let l = self.op(K::Ln, *a.first().ok_or_else(|| tr!("log10 缺参数", "log10 needs an argument"))?, 0, 0);
                        let c = self.num(std::f64::consts::LOG10_E);
                        return Ok(self.op(K::Mul, l, c, 0));
                    }
                    "stp" | "u" => {
                        let z = self.num(0.0);
                        return Ok(self.op(K::Lt, z, *a.first().ok_or_else(|| tr!("u 缺参数", "u needs an argument"))?, 0));
                    }
                    "uramp" => {
                        let z = self.num(0.0);
                        return Ok(self.op(K::Max, *a.first().ok_or_else(|| tr!("uramp 缺参数", "uramp needs an argument"))?, z, 0));
                    }
                    "limit" if a.len() == 3 => {
                        let lo = self.op(K::Min, a[1], a[2], 0);
                        let hi = self.op(K::Max, a[1], a[2], 0);
                        let x = self.op(K::Max, a[0], lo, 0);
                        return Ok(self.op(K::Min, x, hi, 0));
                    }
                    "table" if a.len() >= 3 && a.len() % 2 == 1 => {
                        // 表内线性插值，表外取端点
                        let (x, p) = (a[0], &a[1..]);
                        let m = p.len() / 2;
                        let mut r = p[2 * m - 1];
                        for i in (0..m - 1).rev() {
                            let (x0, y0, x1, y1) = (p[2 * i], p[2 * i + 1], p[2 * i + 2], p[2 * i + 3]);
                            let (dx, dy, u) = (self.op(K::Sub, x1, x0, 0), self.op(K::Sub, y1, y0, 0), self.op(K::Sub, x, x0, 0));
                            let s = self.op(K::Div, dy, dx, 0);
                            let g = self.op(K::Mul, s, u, 0);
                            let l = self.op(K::Add, y0, g, 0);
                            let c = self.op(K::Lt, x, x1, 0);
                            r = self.op(K::Sel, c, l, r);
                        }
                        let c = self.op(K::Le, x, p[0], 0);
                        return Ok(self.op(K::Sel, c, p[1], r));
                    }
                    _ => return Err(tr!("不支持的函数 {f}（{} 个参数）", "unsupported function {f} ({} arguments)", a.len())),
                };
                if a.len() != n {
                    return Err(tr!("函数 {f} 要 {n} 个参数，给了 {} 个", "function {f} takes {n} arguments, {} given", a.len()));
                }
                let g = |i: usize| a.get(i).copied().unwrap_or(0);
                self.op(k, g(0), g(1), g(2))
            }
        })
    }

    pub fn constant(e: &Ast, env: &dyn Env) -> Result<f64, String> {
        let mut b = Builder::default();
        let i = b.lower(e, env, &HashMap::new())?;
        b.cv(i).ok_or_else(|| tr!("这里只能写常数，不能含电压、电流、时间", "only a constant is allowed here, without voltages, currents or time"))
    }

    /// 只留结果用得到的运算，编成运算带
    pub fn finish(mut self, out: u32) -> Tape {
        let n = self.ops.len();
        let mut live = vec![false; n];
        live[out as usize] = true;
        for i in (0..n).rev() {
            if live[i] {
                let o = self.ops[i];
                if !matches!(o.k, K::Const | K::Var | K::Time) {
                    live[o.a as usize] = true;
                    if is2(o.k) {
                        live[o.b as usize] = true;
                    }
                    if o.k == K::Sel {
                        live[o.c as usize] = true;
                    }
                }
            }
        }
        let mut map = vec![0u32; n];
        let mut t = Tape::default();
        for i in 0..n {
            if !live[i] {
                continue;
            }
            let mut o = self.ops[i];
            if !matches!(o.k, K::Const | K::Var | K::Time) {
                o.a = map[o.a as usize];
                o.b = map[o.b as usize];
                o.c = map[o.c as usize];
            }
            map[i] = t.ops.len() as u32;
            match o.k {
                K::Exp => {
                    o.b = self.nexp;
                    self.nexp += 1;
                }
                K::Var => {
                    t.vars.push(o.a);
                    t.var_ops.push(map[i]);
                }
                K::Time => t.uses_time = true,
                _ => {}
            }
            t.ops.push(o);
        }
        t.out = map[out as usize];
        t.val = vec![0.0; t.ops.len()];
        t.adj = vec![0.0; t.ops.len()];
        t.mem = vec![0.0; self.nexp as usize];
        t
    }
}

fn is2(k: K) -> bool {
    matches!(k, K::Add | K::Sub | K::Mul | K::Div | K::Pow | K::Pwr | K::Pwrs | K::Atan2 | K::Min | K::Max | K::Lt | K::Le | K::Eq | K::And | K::Or | K::Sel)
}

/// 自变量从 old 跳到 x：往上跳得太远就收着走（SPICE 的 pnjlim 用在任意 exp 上）
pub fn exp_limit(x: f64, old: f64) -> f64 {
    const CRIT: f64 = 12.0;
    if x > CRIT && x - old > 2.0 {
        if old > 0.0 {
            old + (x - old).ln_1p().max(1.0)
        } else {
            CRIT.min(x)
        }
    } else {
        x
    }
}

impl Tape {
    /// 求值；有 exp 被限幅时把 `lim` 置真（这次迭代不能算收敛）。`grad` 按 `vars` 的顺序。
    pub fn eval(&mut self, x: &[f64], time: f64, lim: &mut bool, grad: Option<&mut Vec<f64>>) -> f64 {
        let n = self.ops.len();
        for i in 0..n {
            let o = self.ops[i];
            let g = |j: u32| self.val[j as usize];
            self.val[i] = match o.k {
                K::Const => o.v,
                K::Var => x[o.a as usize],
                K::Time => time,
                K::Exp => {
                    let u = g(o.a);
                    let m = &mut self.mem[o.b as usize];
                    let l = exp_limit(u, *m).min(600.0);
                    *m = l;
                    if l != u {
                        *lim = true;
                        l.exp() * (1.0 + u - l)
                    } else {
                        u.exp()
                    }
                }
                k if is2(k) => calc(k, g(o.a), g(o.b), g(o.c)),
                k => calc(k, g(o.a), 0.0, 0.0),
            };
        }
        let r = self.val[self.out as usize];
        if let Some(gr) = grad {
            self.adj.fill(0.0);
            self.adj[self.out as usize] = 1.0;
            for i in (0..=self.out as usize).rev() {
                let w = self.adj[i];
                if w == 0.0 {
                    continue;
                }
                let o = self.ops[i];
                let (a, b) = (o.a as usize, o.b as usize);
                if matches!(o.k, K::Const | K::Var | K::Time) {
                    continue;
                }
                let x = self.val[a];
                let y = if is2(o.k) { self.val[b] } else { 0.0 };
                let v = self.val[i];
                match o.k {
                    K::Add => {
                        self.adj[a] += w;
                        self.adj[b] += w;
                    }
                    K::Sub => {
                        self.adj[a] += w;
                        self.adj[b] -= w;
                    }
                    K::Mul => {
                        self.adj[a] += w * y;
                        self.adj[b] += w * x;
                    }
                    K::Div => {
                        self.adj[a] += w / y;
                        self.adj[b] -= w * v / y;
                    }
                    K::Pow | K::Pwr | K::Pwrs => {
                        if x != 0.0 {
                            self.adj[a] += w * y * v / x;
                            if self.ops[b].k != K::Const {
                                self.adj[b] += w * v * x.abs().ln();
                            }
                        } else if y == 1.0 {
                            self.adj[a] += w;
                        }
                    }
                    K::Atan2 => {
                        let d = (x * x + y * y).max(1e-300);
                        self.adj[a] += w * y / d;
                        self.adj[b] -= w * x / d;
                    }
                    K::Min => self.adj[if x <= y { a } else { b }] += w,
                    K::Max => self.adj[if x >= y { a } else { b }] += w,
                    K::Sel => self.adj[if x > 0.5 { b } else { o.c as usize }] += w,
                    K::Neg => self.adj[a] -= w,
                    K::Abs => self.adj[a] += w * sgn(x),
                    K::Sqrt => self.adj[a] += w * 0.5 / v.max(1e-12),
                    K::Exp => self.adj[a] += w * self.mem[b].exp(),
                    K::Ln => self.adj[a] += w / x.max(1e-300),
                    K::Softplus => self.adj[a] += w / (1.0 + (-x).exp()),
                    K::Sin => self.adj[a] += w * x.cos(),
                    K::Cos => self.adj[a] -= w * x.sin(),
                    K::Tan => self.adj[a] += w * (1.0 + v * v),
                    K::Atan => self.adj[a] += w / (1.0 + x * x),
                    K::Asin => self.adj[a] += w / (1.0 - x * x).max(1e-12).sqrt(),
                    K::Acos => self.adj[a] -= w / (1.0 - x * x).max(1e-12).sqrt(),
                    K::Sinh => self.adj[a] += w * calc(K::Cosh, x, 0.0, 0.0),
                    K::Cosh => self.adj[a] += w * calc(K::Sinh, x, 0.0, 0.0),
                    K::Tanh => self.adj[a] += w * (1.0 - v * v),
                    K::Asinh => self.adj[a] += w / (1.0 + x * x).sqrt(),
                    K::Acosh => self.adj[a] += w / (x * x - 1.0).max(1e-12).sqrt(),
                    K::Atanh => self.adj[a] += w / (1.0 - x * x).max(1e-12),
                    _ => {}
                }
            }
            gr.clear();
            gr.extend(self.var_ops.iter().map(|&i| self.adj[i as usize]));
        }
        r
    }
    pub fn len(&self) -> usize {
        self.ops.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct E;
    impl Env for E {
        fn node(&self, n: &str) -> Result<Option<usize>, String> {
            Ok(match n {
                "0" => None,
                "a" => Some(0),
                _ => Some(1),
            })
        }
        fn branch(&self, _: &str) -> Result<usize, String> {
            Ok(2)
        }
        fn param(&self, n: &str) -> Result<Option<f64>, String> {
            Ok((n == "k").then_some(3.0))
        }
        fn func(&self, n: &str) -> Option<(Vec<String>, Ast)> {
            (n == "r1").then(|| (vec!["i".into()], parse("i*i(v1)+k").unwrap()))
        }
    }
    fn tape(s: &str) -> Tape {
        let mut b = Builder::default();
        let i = b.lower(&parse(s).unwrap(), &E, &HashMap::new()).unwrap();
        b.finish(i)
    }

    #[test]
    fn values() {
        let c = |s: &str| Builder::constant(&parse(s).unwrap(), &E).unwrap();
        assert_eq!(c("-2**2"), -4.0);
        assert_eq!(c("2**-1"), 0.5);
        assert_eq!(c("1+2*3-4/2"), 5.0);
        assert!((c("30mV") - 0.03).abs() < 1e-15 && c("1Meg") == 1e6);
        assert_eq!(c("if(1>2,3,k)"), 3.0);
        assert_eq!(c("limit(5,0,1)+table(1.5,1,10,2,20)"), 16.0);
        assert_eq!(c("(1+(2*3)"), 7.0);
    }

    /// 自动求导对数值差分
    #[test]
    fn gradients() {
        for s in [
            "v(a)*exp(v(b)/2)+i(v1)**3", "tanh(v(a,b))*sqrt(1+4*abs(v(a)))", "log(1.0+exp(26*(v(a)-v(b))/2))",
            "if(v(a)>v(b),v(a)**2.5,-v(b))", "min(v(a),3)*max(v(b),0.1)/(1+v(a)*v(a))", "asinh(v(a)/0.3)+atan2(v(a),v(b))",
            "r1(v(a))", "pwr(v(a),0.7)-limit(v(b),0,2)**3",
        ] {
            let mut t = tape(s);
            let x = [1.3, 0.8, 2.1];
            let (mut g, mut l) = (vec![], false);
            for _ in 0..50 {
                t.eval(&x, 0.0, &mut l, Some(&mut g));
            }
            for (j, &v) in t.vars.clone().iter().enumerate() {
                let (mut p, mut m) = (x, x);
                p[v as usize] += 1e-6;
                m[v as usize] -= 1e-6;
                let d = (t.eval(&p, 0.0, &mut l, None) - t.eval(&m, 0.0, &mut l, None)) / 2e-6;
                assert!((d - g[j]).abs() < 1e-5 * (1.0 + d.abs()), "{s} 对 {v}：{d} 和 {}", g[j]);
            }
        }
    }

    /// 限幅收敛后是真指数，不是被截断的直线
    #[test]
    fn exp_is_exact_after_limiting() {
        let mut t = tape("1e-12*exp(v(a)/0.025)");
        let x = [1.0, 0.0, 0.0];
        let mut r = 0.0;
        for _ in 0..40 {
            let mut l = false;
            r = t.eval(&x, 0.0, &mut l, None);
            if !l {
                break;
            }
        }
        assert!((r / (1e-12 * 40f64.exp()) - 1.0).abs() < 1e-12);
    }
}
