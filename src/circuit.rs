// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 网表 → 分段线性状态方程。
//!
//! 网表一行一个元件，名字在前（名字可以直接用电路图 SVG 里的语义 ID，导出数据时不用再映射）：
//!
//! ```text
//! * 注释
//! V  Vg  vin 0 400                       直流电压源（i(Vg) = 从 + 端流出的电流）
//! V  Vac l n 0 amp=311.13 f=50 [ph=0]    交流源：v = 直流值 + amp·sin(2π f t + ph°)（ph 单位度）
//! R  RL  vo 0 1.2
//! C  CR  b 0 30n [ic=200]                ic 只对有电容的节点生效
//! L  LR  sw a 60u [ic=0]
//! L  LM  a 0 500u sat=8:50u,12:5u         会饱和的电感：|i| 超过 8 A 后增量电感 50 µH，超过 12 A 后 5 µH（正负对称）；
//!                                        另有自动探针 flux(LM) = 磁链（V·s）
//! D  D1  s1 vo [vf=0.7] [ron=0]          理想二极管：导通 = Vf 串 Ron，关断 = 开路
//! S  S1  a b gate=HS1 [ron=0]            双向开关（门极控制）
//! T  T1  a k gate=G1 [vf=1.2] [ron=0]    晶闸管：门极开着又正偏才开通；开通后不看门极，电流过零才关断
//! M  Q1  vin sw gate=HS1 ron=0.16 vf=0.7 rd=1m coss=200p
//!                                        MOSFET = 沟道 Q1.ch（d→s）+ 体二极管 Q1.d（s→d）+ Q1.coss（d→s）
//!                                        single=1：门极开时体二极管强制关断（整只管子当成一个开关，
//!                                        反向导通也只有一个 Ron，不会沟道 ∥ 体二极管并成一半）
//! M  Q1  vin sw gate=HS1 ron=0.16 vf=0.7 cossv=0:3n,10:1.5n,30:150p,100:40p,400:28p
//!                                        随电压变化的 Coss：电压:电容 表（电压递增；和 coss= 二选一），见 nlcap.rs
//! E  E1  a b 2*v(x) + 1 [min=0] [max=5]  受控电压源：v(a) − v(b) = 表达式（写法同 .probe），可限幅；i(E1) 从 a 端流出
//! G  G1  a b 0.5*i(L1) [min=] [max=]      受控电流源：从 a 经过它流向 b 的电流 = 表达式，可限幅
//!                                        运放就是 E U1 out 0 1e5*v(p,n) min=0 max=5
//! K  T   9:1:1  a b  s1 ct  ct s2         理想多绕组变压器（Lm = ∞，励磁另接电感），每绕组 p m，p 是同名端
//! W  T1  a 0  b 0  z0=50 td=1n [ic=0]     无损传输线：两端各一对节点（信号、参考），特征阻抗、单程延时；ic = 开始时线上的电压。
//!                                        i(T1.1)、i(T1.2) = 从信号端流进线里的电流；两端的参考之间没有连接
//! GATE HS1 period=10u on=5.225u off=9.775u   门极：一个周期内 [on, off) 导通（on > off 表示跨周期）
//!                                        period > 0；0 ≤ on, off ≤ period（= period 等同 0）；
//!                                        on == off 是 0 % 占空比（常关），on=0 off=period 是 100 %（常开）
//! GATE S1 ext                            外部门极：初始关断，边沿由控制器排程（Sim::schedule，见 ctl.rs）
//! .probe ip = i(LR) - i(LM)              命名探针（线性组合）
//! .watch i(LR) ip ...                    这些量过零时插精确事件样本
//! .ic v(vo)=24 i(LM)=0                   只接受 v(节点) 和 i(电感)；命名探针、其他支路电流报错
//! .period 10u                            稳态求解用的周期（默认取门极周期）
//! ```
//! 数值后缀：f p n u m k meg g。
//!
//! 解析规则（写错就报错，报行号和元件名，不静默忽略）：
//! - 地：`0` 和 `gnd`（不分大小写：GND、Gnd 都是地）。
//! - 每种元件只认上面列出的键（R、K 没有键；C 只有 ic；L 有 ic sat；V 只有 amp f ph；D 有 vf ron；S、T 有 gate ron vf；
//!   M 有 gate ron vf rd coss cossv single；E、G 有 min max；W 有 z0 td ic；GATE 有 period on off），不认识的键、重复的键、多余的不带 = 的 token 都报错
//!   （`ron = 0.16` 等号两边不能有空格）。
//! - 元件名（含 M 拆出的 `名字.ch` / `名字.d` / `名字.coss`）、门极名、`.probe` 名各自不能重名；
//!   `.probe` 名也不能和自动探针 v(…)、i(…) 重名。
//! - R ≠ 0。电容 `ic=` 只用于一端接地的电容；两端都不接地的写 `.ic v(节点)=…` 给两端节点电压。
//! - 不接地的电压源只有一端写了初值时，另一端按 t = 0 的电源电压推出。
//!
//! 方程：未知量 z = [节点电压（不含地）; 支路电流（L、V、开关、二极管、变压器绕组）]，
//! 写成 E·dz/dt = M·z + b。E 与开关状态无关（电容、电感），开关只改 M、b 的行。
//! 对节点电容矩阵做特征分解，把 z 拆成微分部分（状态 x）和代数部分，代数部分用 M_aa⁻¹ 消掉，
//! 得到每个开关组合的 dx/dt = A·[x; u]。电容环（如两颗 Coss 串在母线上）自然处理：状态是节点电压的组合。
//!
//! 随电压变化的电容（cossv=）：分段常数电容，段号编在开关组合位图的最高几位（每颗 ceil(log2 段数) 位），
//! 缓存、求根、稳态打靶照旧按位图走。坐标变换按名义电容（v = 0 所在段）算一次，各段只给 E 加秩 1 修正：
//! 电容全为正时，哪些方向是状态只由电容的接法决定、和容值无关，所以各段共用一组状态坐标，过段边界时 x 不跳。
//!
//! 外部输入 u = [1; sin ω₁t; cos ω₁t; …]：常数 1 之后每个交流源一对振荡器状态，du/dt = Ω·u（旋转），
//! 和电路状态一起进 e^{Ah}，正弦源也是分段精确的。b 因此是 n×nu 矩阵（第 0 列直流）。
//! 传输线每个端口再加四个：到达的波在一段时间里的三次多项式（见 sim/line.rs）。

use crate::dmat::{left_null, solve, sym_eig, DMat, NOISE};
use crate::nlcap::{parse_table, NlCap};
use std::collections::HashMap;

/// 比这小的电阻（Ω）电流单独当未知量解。按「电压差 ÷ 电阻」算的话，当电流表用的 1 µΩ 电阻两端都是几千伏时，
/// 相减只剩 2 µV 的误差，电流就错 2 A，读这个电流的控制代码跟着错。
const R_BRANCH: f64 = 1.0;

fn add_all(a: &mut DMat, b: &DMat) {
    a.a.iter_mut().zip(&b.a).for_each(|(x, y)| *x += y);
}

/// s·w = 0 的一组稀疏基（全主元 Gauss-Jordan 消去）：每列有一个系数是 1，别的由 s 的比例推出来
fn sparse_null(mut s: DMat) -> DMat {
    let (m, n) = (s.r, s.c);
    let scale = s.a.iter().fold(0.0f64, |x, v| x.max(v.abs()));
    let mut lead: Vec<(usize, usize)> = vec![]; // (行, 列)
    let mut used = vec![false; m];
    loop {
        let mut best = (0, 0, 1e-10 * scale);
        for i in (0..m).filter(|&i| !used[i]) {
            for j in 0..n {
                if s.at(i, j).abs() > best.2 {
                    best = (i, j, s.at(i, j).abs());
                }
            }
        }
        let (pi, pj, v) = best;
        if v <= 1e-10 * scale {
            break;
        }
        used[pi] = true;
        lead.push((pi, pj));
        let piv = s.at(pi, pj);
        for j in 0..n {
            s.set(pi, j, s.at(pi, j) / piv);
        }
        for i in (0..m).filter(|&i| i != pi) {
            let f = s.at(i, pj);
            if f != 0.0 {
                for j in 0..n {
                    let v = s.at(i, j) - f * s.at(pi, j);
                    s.set(i, j, if v.abs() <= 1e-14 * scale { 0.0 } else { v });
                }
            }
        }
    }
    let free: Vec<usize> = (0..n).filter(|j| lead.iter().all(|l| l.1 != *j)).collect();
    let mut w = DMat::zeros(n, free.len());
    for (k, &j) in free.iter().enumerate() {
        w.set(j, k, 1.0);
        for &(pi, pj) in &lead {
            w.set(pj, k, -s.at(pi, j));
        }
    }
    w
}

/// 按列做修正 Gram–Schmidt 正交归一（列数很少）
fn orthonormalize_cols(w: &mut DMat) {
    let (r, c) = (w.r, w.c);
    for j in 0..c {
        for p in 0..j {
            let d: f64 = (0..r).map(|i| w.at(i, j) * w.at(i, p)).sum();
            for i in 0..r {
                let v = w.at(i, p);
                w.add(i, j, -d * v);
            }
        }
        let nrm = (0..r).map(|i| w.at(i, j).powi(2)).sum::<f64>().sqrt();
        if nrm > 0.0 {
            for i in 0..r {
                let v = w.at(i, j) / nrm;
                w.set(i, j, v);
            }
        }
    }
}

/// 提示里显示的电压：去掉舍入尾巴
fn tidy(v: f64) -> f64 {
    (v * 1e6).round() / 1e6 + 0.0
}

/// A·x = r 的最小范数（最小二乘）解。A·Aᵀ 的特征值小于 floor 的方向当成没有
fn min_norm(a: &DMat, r: &[f64], floor: f64) -> Vec<f64> {
    let mut x = vec![0.0; a.c];
    if a.c == 0 {
        return x;
    }
    let (l, u) = sym_eig(&a.matmul(&a.transpose()));
    let mut res = r.to_vec();
    for _ in 0..2 {
        // 第二遍把舍入误差补回来
        let mut y = vec![0.0; a.r];
        for k in (0..a.r).filter(|&k| l[k] > floor) {
            let c = (0..a.r).map(|i| u.at(i, k) * res[i]).sum::<f64>() / l[k];
            for i in 0..a.r {
                y[i] += c * u.at(i, k);
            }
        }
        for (j, v) in x.iter_mut().enumerate() {
            *v += (0..a.r).map(|i| a.at(i, j) * y[i]).sum::<f64>();
        }
        let ax = a.matvec(&x);
        res = r.iter().zip(&ax).map(|(p, q)| p - q).collect();
    }
    x
}

#[derive(Clone, Debug)]
pub enum Ctl {
    Gate(usize),
    Diode,
}

#[derive(Clone, Debug)]
pub struct Switch {
    pub name: String,
    pub a: usize,
    pub b: usize,
    pub br: usize, // 电流未知量下标（在 z 里）
    pub ron: f64,
    pub vf: f64,
    pub ctl: Ctl,
    /// 二极管：这个门极开着时强制关断（MOSFET single=1，体二极管和沟道算同一个开关）
    pub inhibit: Option<usize>,
    /// 晶闸管（ctl 是 Diode）：这个门极开着才能开通；关断和二极管一样
    pub fire: Option<usize>,
}

#[derive(Clone, Debug)]
pub struct Gate {
    pub name: String,
    pub period: f64,
    pub on: f64,
    pub off: f64,
    /// 外部门极（控制器排程），period/on/off 无意义
    pub ext: bool,
}

impl Gate {
    /// 恒定门极（不产生边沿）：Some(false) = 0 % 占空比（on == off），Some(true) = 100 %（on = 0、off = period）。
    /// 解析时已把 on、off 规范到 [0, period)，只有这两种恒定形式例外。
    pub fn constant(&self) -> Option<bool> {
        if self.ext {
            None
        } else if self.on == self.off {
            Some(false)
        } else if self.off - self.on == self.period {
            Some(true)
        } else {
            None
        }
    }
    /// 相位 t 时刻门极状态（浮点版，仅供外部查看；仿真用 sim 里按刻度算的时刻表）
    pub fn state_at(&self, t: f64) -> bool {
        if self.ext {
            return false;
        }
        if let Some(c) = self.constant() {
            return c;
        }
        let ph = t.rem_euclid(self.period);
        if self.on < self.off {
            ph >= self.on && ph < self.off
        } else {
            ph >= self.on || ph < self.off
        }
    }
    /// t 之后（严格）的下一个边沿：(时刻, 边沿后状态)
    pub fn next_edge(&self, t: f64) -> (f64, bool) {
        if let Some(c) = self.constant() {
            return (f64::INFINITY, c);
        }
        let nxt = |p: f64| {
            let mut k = ((t - p) / self.period).floor() + 1.0;
            let mut te = p + k * self.period;
            while te <= t + 1e-15 * self.period {
                k += 1.0;
                te = p + k * self.period;
            }
            te
        };
        let ton = nxt(self.on);
        let toff = nxt(self.off);
        if ton < toff { (ton, true) } else { (toff, false) }
    }
}

/// 二端元件（R / C / L / V）的名字、节点、值：能量对账用（Sim::energy_start）
#[derive(Clone, Debug)]
pub struct Elem {
    pub kind: char,
    pub name: String,
    pub a: usize,
    pub b: usize,
    pub v: f64,
    /// 随电压变化的电容在 Circuit::nlcaps 里的下标（v 是名义电容）
    pub nl: Option<usize>,
}

/// 会饱和的电感：磁链是电流的分段线性函数，正负对称。状态量是 ψ = 磁链 / 初始电感（没饱和时就等于电流），
/// 电流由当前那一段的直线算出来；ψ 越过拐点时换段，和开关动作一样是一次事件。
#[derive(Clone, Debug)]
pub struct Sat {
    pub name: String,
    pub l0: f64,
    /// 电流在 z 里的下标；ψ 在 z 里是下一个
    br: usize,
    /// ψ 在状态向量里的下标
    x: usize,
    /// 各拐点：(电流, ψ, 过了它以后的增量电感 / l0)
    pub knees: Vec<(f64, f64, f64)>,
    /// 第一个拐点的位号；每个拐点占两位，先正后负
    bit0: usize,
}

impl Sat {
    /// 开关组合里它在哪一段：(方向, 过了几个拐点)
    fn seg(&self, bits: Bits) -> (f64, usize) {
        let count = |o: usize| (0..self.knees.len()).filter(|k| bits >> (self.bit0 + 2 * k + o) & 1 == 1).count();
        let (p, m) = (count(0), count(1));
        if p > 0 { (1.0, p) } else { (-1.0, m) }
    }
    /// 电流 → ψ
    fn psi(&self, i: f64) -> f64 {
        let last = self.knees.iter().rev().find(|k| i.abs() > k.0);
        last.map_or(i, |&(i0, p0, s)| i.signum() * (p0 + s * (i.abs() - i0)))
    }
    /// 状态 x 下的电流，直接由 ψ 换算：换到电流被切断的开关组合时，电流那一行已经是 0 了
    pub fn current(&self, x: &[f64]) -> f64 {
        let psi = x[self.x];
        let last = self.knees.iter().rev().find(|k| psi.abs() > k.1);
        last.map_or(psi, |&(i0, p0, s)| psi.signum() * (i0 + (psi.abs() - p0) / s))
    }
    /// 状态 x 下的储能 ∫i·dλ
    pub fn energy(&self, x: &[f64]) -> f64 {
        let i = self.current(x).abs();
        let (mut w, mut s, mut from) = (0.0, 1.0, 0.0);
        for &(ik, _, sk) in &self.knees {
            if i <= ik {
                break;
            }
            w += 0.5 * self.l0 * s * (ik * ik - from * from);
            (s, from) = (sk, ik);
        }
        w + 0.5 * self.l0 * s * (i * i - from * from)
    }
}

/// 受控源
#[derive(Clone, Debug)]
pub struct Dep {
    /// true = 电压源（E），false = 电流源（G）
    volt: bool,
    a: usize,
    b: usize,
    br: usize,
    /// 表达式：z 的线性组合 + 常数
    pub z: Vec<(usize, f64)>,
    pub one: f64,
    /// 限幅：(判据的方向, 限幅值, 位号)，在 Circuit::limits 里连着放
    lim: Vec<(f64, f64, usize)>,
}

/// 无损传输线
#[derive(Clone, Debug)]
pub struct Line {
    pub name: String,
    pub z0: f64,
    pub td: f64,
    /// 开始时线上的电压
    pub ic: f64,
    /// 两个端口：(信号节点, 参考节点, 电流在 z 里的下标)，电流流进线里为正
    pub ports: [(usize, usize, usize); 2],
}

/// 一个限幅的判据：sign·(表达式 − level) > 0 就是到顶（底）了
#[derive(Clone, Copy, Debug)]
pub struct Limit {
    pub dep: usize,
    pub sign: f64,
    pub level: f64,
}

/// 一个拐点的判据：sign·x[x] − level > 0 就是过了
#[derive(Clone, Copy, Debug)]
pub struct Knee {
    pub x: usize,
    pub sign: f64,
    pub level: f64,
}

/// 网表里的一个元件原样（MOSFET 不拆），画电路图用
#[derive(Clone, Debug)]
pub struct Part {
    pub kind: char,         // R L C V D S T M K E G W
    pub name: String,
    pub nodes: Vec<String>, // 按网表顺序；地统一写成 0
    pub text: String,       // 图上的参数标注：数值 / 门极名 / 匝比
}

#[derive(Clone, Debug)]
pub struct Probe {
    pub name: String,
    pub z: Vec<(usize, f64)>,    // 线性组合：z 的分量
    pub zdot: Vec<(usize, f64)>, // dz/dt 的分量（电容电流）
    pub one: f64,                // 常数项
    /// 非线性电容电流：(nlcaps 下标, z 分量, 系数)，值 = 系数 × 当前段电容 × dz/dt
    pub zc: Vec<(usize, usize, f64)>,
}

#[derive(Clone, Debug)]
pub struct Mosfet {
    pub name: String,
    pub ch: usize, // 在 switches 里的下标
    pub d: usize,
    pub gate: String,
}

/// 开关组合（第 i 位 = 第 i 个开关导通），也用来存各门极的电平
pub type Bits = u128;
/// 开关、门极各最多多少个（MOSFET 算两个开关：沟道和体二极管）
pub const MAX_BITS: usize = Bits::BITS as usize;

/// 一个开关组合下的线性系统
pub struct ModeSys {
    pub a: DMat, // (nd+nu)×(nd+nu)，u 块 = 振荡器 Ω（常数行 0）
    pub z: DMat, // N×(nd+nu)：z = Z·[x;u]
    pub p: DMat, // 探针 np×(nd+nu)
    /// 指数 2 的开关组合：(约束 C，C·[x;u] = 0；进入时的投影矩阵 P)
    pub cons: Option<(DMat, DMat)>,
}

pub struct Circuit {
    pub title: String,
    pub nodes: Vec<String>, // 下标 0 = 地
    pub n: usize,           // 未知量个数 N
    pub nd: usize,          // 状态个数（不含外部输入 u）
    pub nu: usize,          // 外部输入个数：1（常数）+ 2 × 交流源个数 + 8 × 传输线条数
    pub omega: Vec<f64>,    // 各交流源角频率
    pub switches: Vec<Switch>,
    pub gates: Vec<Gate>,
    pub mosfets: Vec<Mosfet>,
    pub probes: Vec<Probe>,
    pub elems: Vec<Elem>,
    pub sats: Vec<Sat>,
    /// 各饱和电感的拐点，第 j 个对应开关组合的第 switches.len() + j 位
    pub knees: Vec<Knee>,
    pub deps: Vec<Dep>,
    /// 各受控源的限幅，第 j 个对应第 switches.len() + knees.len() + j 位
    pub limits: Vec<Limit>,
    pub lines: Vec<Line>,
    /// 传输线的输入从 u 的第几个开始；多项式的时间单位（s）
    pub wave0: usize,
    pub wave_h: f64,
    pub parts: Vec<Part>,
    pub watch: Vec<usize>,
    pub period: Option<f64>,
    pub x0: Vec<f64>, // 初始状态（含末尾 u：1, sin=0, cos=1, …）
    /// 随电压变化的电容（段号在开关组合位图的高位，见文件头）
    pub nlcaps: Vec<NlCap>,
    /// 它们的名义电容（e 按它算）和变换坐标下的关联向量 Tᵀ·(e_a − e_b)：换段 = E 加秩 1 修正
    nl_c0: Vec<f64>,
    nl_w: Vec<Vec<(usize, f64)>>,
    /// 初值没写全、但不算错的地方（从初值跑瞬态时提示；求稳态时初值不影响结果，不用提）
    pub notes: Vec<String>,
    e: DMat,
    m0: DMat,         // 不含电阻
    gt: DMat,         // 电阻的电导，已在变换后的坐标里
    b0: DMat, // n×nu
    t: DMat,          // 坐标变换（节点块 = 特征向量，其余单位阵）
    d_idx: Vec<usize>,  // 状态（列 = 行）
    a_idx: Vec<usize>,  // 第一步代数未知量（列）
    a_rows: Vec<usize>, // 第一步代数方程（行）
    rows2: Vec<usize>,  // 第二步：R 方向 KCL + 安匝行
    c_idx: Vec<usize>,  // 第二步未知量：约束电流
    nr: usize,          // 约束坐标个数（变换坐标 0..nr，只随外部输入 u 变）
    crows: Vec<usize>,  // 约束行（V 源、变压器电压比），和 0..nr 一一对应
}

pub fn parse_num(s: &str) -> Result<f64, String> {
    let s = s.trim();
    let low = s.to_ascii_lowercase();
    // 后缀换成十进制指数再整体解析（10u → "10e-6"，正确舍入，不会变成 9.999999999999999e-6）
    let (body, exp) = if let Some(b) = low.strip_suffix("meg") {
        (b.to_string(), 6)
    } else {
        let last = low.chars().last().ok_or_else(|| tr!("空数值", "empty number"))?;
        let e = match last {
            'f' => -15,
            'p' => -12,
            'n' => -9,
            'u' | 'µ' => -6,
            'm' => -3,
            'k' => 3,
            'g' => 9,
            _ => 0,
        };
        if e == 0 { (low.clone(), 0) } else { (low[..low.len() - last.len_utf8()].to_string(), e) }
    };
    let txt = if exp == 0 {
        body.clone()
    } else if let Some((m, e0)) = body.split_once('e') {
        format!("{m}e{}", e0.parse::<i32>().map_err(|_| tr!("数值看不懂：{s}", "cannot parse number: {s}"))? + exp)
    } else {
        format!("{body}e{exp}")
    };
    txt.parse::<f64>().map_err(|_| tr!("数值看不懂：{s}", "cannot parse number: {s}"))
}

/// 地节点名：`0` 和 `gnd`（不分大小写）
fn is_gnd(s: &str) -> bool {
    s == "0" || s.eq_ignore_ascii_case("gnd")
}

/// 各元件类型允许的键
fn allowed_keys(kw: &str) -> &'static [&'static str] {
    match kw {
        "C" => &["ic"],
        "L" => &["ic", "sat"],
        "V" => &["amp", "f", "ph"],
        "D" => &["vf", "ron"],
        "S" | "T" => &["gate", "ron", "vf"],
        "M" => &["gate", "ron", "vf", "rd", "coss", "cossv", "single"],
        "E" | "G" => &["min", "max"],
        "W" => &["z0", "td", "ic"],
        "GATE" => &["period", "on", "off"],
        _ => &[],
    }
}

/// 选项 token → 键值表。每个 token 都得是 键=值，键在允许表里、不重复（不认识的不再静默丢掉）。
fn kv(tok: &[&str], allowed: &[&str]) -> Result<HashMap<String, String>, String> {
    let mut o = HashMap::new();
    for t in tok {
        let (k, v) = t.split_once('=').ok_or_else(|| {
            if allowed.is_empty() {
                tr!("多余的「{t}」（这种元件没有选项）", "unexpected '{t}' (this element takes no options)")
            } else {
                tr!("多余的「{t}」（选项写成 键=值，等号两边不能有空格；可用的键：{}）", "unexpected '{t}' (write options as key=value with no spaces around '='; valid keys: {})", allowed.join(" "))
            }
        })?;
        let k = k.to_ascii_lowercase();
        if !allowed.contains(&k.as_str()) {
            return Err(if allowed.is_empty() {
                tr!("不认识的键 {k}=（这种元件没有选项）", "unknown key {k}= (this element takes no options)")
            } else {
                tr!("不认识的键 {k}=（可用的键：{}）", "unknown key {k}= (valid keys: {})", allowed.join(" "))
            });
        }
        if v.is_empty() {
            return Err(tr!("{k}= 没有值", "{k}= has no value"));
        }
        if o.insert(k.clone(), v.to_string()).is_some() {
            return Err(tr!("{k}= 写了两次", "{k}= is given twice"));
        }
    }
    Ok(o)
}

enum Raw {
    R(String, String, String, f64),
    C(String, String, String, f64, Option<f64>),
    Cn(String, String, String, Vec<(f64, f64)>), // 随电压变化的电容：(V, C) 表
    L(String, String, String, f64, f64, Vec<(f64, f64)>), // 最后：拐点 (电流, 过了以后的电感)
    V(String, String, String, f64, Option<(f64, f64, f64)>), // 交流：(amp, f, ph 弧度)
    Sw(String, String, String, f64, f64, Option<String>), // name a b ron vf gate(None=二极管)
    T(String, String, String, f64, f64, String), // 晶闸管：name a k ron vf gate
    Dep(char, String, String, String, String, Option<f64>, Option<f64>, usize), // 受控源：E/G name a b 表达式 min max 行号
    K(String, Vec<f64>, Vec<(String, String)>),
    W(String, [String; 4], f64, f64, f64), // 传输线：name 节点 z0 td ic
}

impl Circuit {
    pub fn parse(text: &str) -> Result<Circuit, String> {
        let mut raws: Vec<Raw> = vec![];
        let mut parts: Vec<Part> = vec![];
        let mut gates: Vec<Gate> = vec![];
        let mut mos: Vec<(String, String, bool)> = vec![]; // (名字, 门极, single)
        let mut probe_defs: Vec<(String, String, usize)> = vec![]; // (名字, 表达式, 行号)
        let mut watch_names: Vec<String> = vec![];
        let mut ics: Vec<(String, f64, usize)> = vec![]; // (键, 值, 行号)
        let mut period = None;
        let mut title = String::new();
        // 查重：元件名（含 MOSFET 拆出的子元件名）、门极名、.probe 名 → 首次出现的行号
        let mut elem_ln: HashMap<String, usize> = HashMap::new();
        let mut gate_ln: HashMap<String, usize> = HashMap::new();
        let mut probe_ln: HashMap<String, usize> = HashMap::new();
        let claim = |tab: &mut HashMap<String, usize>, what: &str, nm: &str, ln: usize| -> Result<(), String> {
            match tab.get(nm) {
                Some(&l0) => Err(tr!("{what} {nm} 重名（第 {l0} 行已有）", "duplicate {what} name {nm} (already used on line {l0})")),
                None => {
                    tab.insert(nm.to_string(), ln);
                    Ok(())
                }
            }
        };
        for (ln, line) in text.lines().enumerate() {
            let line = line.split(';').next().unwrap().trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with('*') || line.starts_with('#') {
                if title.is_empty() {
                    title = line[1..].trim().to_string();
                }
                continue;
            }
            let tok: Vec<&str> = line.split_whitespace().collect();
            let err = |m: &str| tr!("第 {} 行：{m}\n  {line}", "line {}: {m}\n  {line}", ln + 1);
            let num = |s: &str| parse_num(s).map_err(|e| err(&e));
            let kw = tok[0].to_ascii_uppercase();
            // 带元件名的报错：第 n 行：名字：…
            let errn = |m: &str| err(&tr!("{}：{m}", "{}: {m}", tok.get(1).copied().unwrap_or("?")));
            let opts = |from: usize| kv(tok.get(from..).unwrap_or(&[]), allowed_keys(&kw)).map_err(|e| errn(&e));
            let lno = ln + 1;
            match kw.as_str() {
                "R" | "C" | "L" | "V" | "D" | "S" | "T" | "M" | "K" | "E" | "G" | "W" if tok.len() >= 2 => {
                    claim(&mut elem_ln, crate::lang::pick("元件", "element"), tok[1], lno).map_err(|e| err(&e))?;
                    if kw == "M" {
                        for suf in ["ch", "d", "coss"] {
                            claim(&mut elem_ln, crate::lang::pick("元件", "element"), &format!("{}.{suf}", tok[1]), lno).map_err(|e| err(&e))?;
                        }
                    }
                }
                _ => {}
            }
            match kw.as_str() {
                "R" | "C" | "L" | "V" => {
                    if tok.len() < 5 {
                        return Err(err(&tr!("格式：类型 名字 节点1 节点2 值", "format: TYPE NAME NODE1 NODE2 VALUE")));
                    }
                    let (nm, a, b, v) = (tok[1].to_string(), tok[2].to_string(), tok[3].to_string(), num(tok[4])?);
                    let o = opts(5)?;
                    if kw == "R" && v == 0.0 {
                        return Err(errn(&tr!("电阻不能为 0（理想短路用导线合并节点，或给个小电阻）", "resistance must not be 0 (for an ideal short, merge the nodes or use a small resistance)")));
                    }
                    let ic = o.get("ic").map(|s| parse_num(s)).transpose().map_err(|e| err(&e))?;
                    if kw == "C" && ic.is_some() && !is_gnd(&a) && !is_gnd(&b) {
                        return Err(errn(&tr!("两端都不接地的电容不支持 ic=，改用 .ic v(节点)=… 给两端节点电压", "ic= is not supported on a capacitor with neither end grounded; set both node voltages with .ic v(node)=...")));
                    }
                    let opt = |k: &str| o.get(k).map(|s| parse_num(s)).transpose().map_err(|e| err(&e));
                    let ac = match (opt("amp")?, opt("f")?) {
                        (Some(amp), Some(f)) => Some((amp, f, opt("ph")?.unwrap_or(0.0).to_radians())),
                        (None, None) => None,
                        _ => return Err(err(&tr!("交流源要同时给 amp= 和 f=", "an AC source needs both amp= and f="))),
                    };
                    raws.push(match kw.as_str() {
                        "R" => Raw::R(nm, a, b, v),
                        "C" => Raw::C(nm, a, b, v, ic),
                        "L" => {
                            let mut sat: Vec<(f64, f64)> = vec![];
                            for t in o.get("sat").iter().flat_map(|s| s.split(',')) {
                                let (i, l) = t.split_once(':').ok_or_else(|| errn(&tr!("sat= 要写成 电流:电感,电流:电感…，例如 sat=8:50u,12:5u", "write sat= as CURRENT:INDUCTANCE,CURRENT:INDUCTANCE,... for example sat=8:50u,12:5u")))?;
                                let (i, l) = (num(i)?, num(l)?);
                                if !(v > 0.0 && l > 0.0 && i > sat.last().map_or(0.0, |p| p.0)) {
                                    return Err(errn(&tr!("sat= 的电流要大于 0 并逐个增大，电感都要大于 0", "in sat= the currents must be positive and increasing, and all inductances positive")));
                                }
                                sat.push((i, l));
                            }
                            Raw::L(nm, a, b, v, ic.unwrap_or(0.0), sat)
                        }
                        _ => Raw::V(nm, a, b, v, ac),
                    });
                }
                "D" | "S" => {
                    if tok.len() < 4 {
                        return Err(err(&tr!("格式：D 名字 阳极 阴极 [vf=] [ron=]", "format: D NAME ANODE CATHODE [vf=] [ron=]")));
                    }
                    let o = opts(4)?;
                    let g = |k: &str, d: f64| o.get(k).map(|s| parse_num(s)).transpose().map(|v| v.unwrap_or(d));
                    let ron = g("ron", 0.0).map_err(|e| err(&e))?;
                    let vf = g("vf", 0.0).map_err(|e| err(&e))?;
                    let gate = if kw == "S" { Some(o.get("gate").ok_or_else(|| err(&tr!("开关要 gate=", "a switch needs gate=")))?.clone()) } else { None };
                    raws.push(Raw::Sw(tok[1].into(), tok[2].into(), tok[3].into(), ron, vf, gate));
                }
                "T" => {
                    if tok.len() < 4 {
                        return Err(err(&tr!("格式：T 名字 阳极 阴极 gate= [vf=] [ron=]", "format: T NAME ANODE CATHODE gate= [vf=] [ron=]")));
                    }
                    let o = opts(4)?;
                    let g = |k: &str| o.get(k).map_or(Ok(0.0), |s| parse_num(s)).map_err(|e| err(&e));
                    let gate = o.get("gate").ok_or_else(|| err(&tr!("晶闸管要 gate=", "a thyristor needs gate=")))?.clone();
                    raws.push(Raw::T(tok[1].into(), tok[2].into(), tok[3].into(), g("ron")?, g("vf")?, gate));
                }
                "M" => {
                    if tok.len() < 4 {
                        return Err(err(&tr!("格式：M 名字 漏 源 gate= ron= vf= rd= coss=", "format: M NAME DRAIN SOURCE gate= ron= vf= rd= coss=")));
                    }
                    let (nm, d, s) = (tok[1].to_string(), tok[2].to_string(), tok[3].to_string());
                    let o = opts(4)?;
                    let g = |k: &str, dv: f64| o.get(k).map(|s| parse_num(s)).transpose().map(|v| v.unwrap_or(dv));
                    let gate = o.get("gate").ok_or_else(|| err(&tr!("MOSFET 要 gate=", "a MOSFET needs gate=")))?.clone();
                    let ron = g("ron", 0.0).map_err(|e| err(&e))?;
                    let vf = g("vf", 0.0).map_err(|e| err(&e))?;
                    let rd = g("rd", 0.0).map_err(|e| err(&e))?;
                    let coss = g("coss", 0.0).map_err(|e| err(&e))?;
                    let cossv = o.get("cossv").map(|s| parse_table(s)).transpose().map_err(|e| errn(&e))?;
                    if cossv.is_some() && o.contains_key("coss") {
                        return Err(errn(&tr!("coss= 和 cossv= 只能写一个（常数电容写 coss=，随电压变化的写 cossv=）", "give either coss= (constant) or cossv= (voltage dependent), not both")));
                    }
                    let single = g("single", 0.0).map_err(|e| err(&e))? != 0.0;
                    raws.push(Raw::Sw(format!("{nm}.ch"), d.clone(), s.clone(), ron, 0.0, Some(gate.clone())));
                    raws.push(Raw::Sw(format!("{nm}.d"), s.clone(), d.clone(), rd, vf, None));
                    if let Some(tab) = cossv {
                        raws.push(Raw::Cn(format!("{nm}.coss"), d, s, tab));
                    } else if coss > 0.0 {
                        raws.push(Raw::C(format!("{nm}.coss"), d, s, coss, None));
                    }
                    mos.push((nm, gate, single));
                }
                "K" => {
                    let turns: Vec<f64> = tok.get(2).ok_or_else(|| err(&tr!("K 要匝比 n1:n2:…", "K needs a turns ratio n1:n2:...")))?
                        .split(':').map(num).collect::<Result<_, _>>()?;
                    let nodes: Vec<&str> = tok[3..].to_vec();
                    if let Some(t) = nodes.iter().find(|t| t.contains('=')) {
                        return Err(errn(&tr!("不认识的「{t}」（变压器没有选项）", "unexpected '{t}' (a transformer takes no options)")));
                    }
                    if nodes.len() != 2 * turns.len() {
                        return Err(err(&tr!("K：每个绕组两个节点（同名端在前）", "K: each winding needs two nodes (dotted end first)")));
                    }
                    raws.push(Raw::K(tok[1].into(), turns, nodes.chunks(2).map(|c| (c[0].to_string(), c[1].to_string())).collect()));
                }
                "E" | "G" => {
                    let is_opt = |t: &&str| ["min=", "max="].iter().any(|k| t.to_ascii_lowercase().starts_with(k));
                    let rest = tok.get(4..).unwrap_or(&[]);
                    let ex: Vec<&str> = rest.iter().filter(|t| !is_opt(t)).copied().collect();
                    let os: Vec<&str> = rest.iter().filter(|t| is_opt(t)).copied().collect();
                    if ex.is_empty() {
                        return Err(err(&tr!("格式：E 名字 正端 负端 表达式 [min=] [max=]（受控电压源），G 名字 流入端 流出端 表达式 [min=] [max=]（受控电流源）", "format: E NAME + - EXPRESSION [min=] [max=] (voltage source) or G NAME FROM TO EXPRESSION [min=] [max=] (current source)")));
                    }
                    let o = kv(&os, allowed_keys(&kw)).map_err(|e| errn(&e))?;
                    let g = |k: &str| o.get(k).map(|s| num(s)).transpose();
                    let (lo, hi) = (g("min")?, g("max")?);
                    if let (Some(a), Some(b)) = (lo, hi) {
                        if a >= b {
                            return Err(errn(&tr!("min= 要小于 max=", "min= must be less than max=")));
                        }
                    }
                    raws.push(Raw::Dep(kw.chars().next().unwrap(), tok[1].into(), tok[2].into(), tok[3].into(), ex.join(" "), lo, hi, lno));
                }
                "W" => {
                    if tok.len() < 6 || tok[2..6].iter().any(|t| t.contains('=')) {
                        return Err(err(&tr!("格式：W 名字 端1信号 端1参考 端2信号 端2参考 z0= td= [ic=]（没有单独的参考就写 0）", "format: W NAME A REF_A B REF_B z0= td= [ic=] (write 0 for a grounded reference)")));
                    }
                    let o = opts(6)?;
                    let g = |k: &str| o.get(k).ok_or_else(|| errn(&tr!("传输线要 {k}=", "a transmission line needs {k}="))).and_then(|s| num(s));
                    let (z0, td) = (g("z0")?, g("td")?);
                    if !(z0 > 0.0 && z0.is_finite()) {
                        return Err(errn(&tr!("z0={z0:e} 必须 > 0", "z0={z0:e} must be > 0")));
                    }
                    if !(1e-14..=1.0).contains(&td) {
                        return Err(errn(&tr!("td={td:e} s 要在 10 fs 到 1 s 之间", "td={td:e} s must be between 10 fs and 1 s")));
                    }
                    let ic = o.get("ic").map_or(Ok(0.0), |s| num(s))?;
                    raws.push(Raw::W(tok[1].into(), [2, 3, 4, 5].map(|k| tok[k].to_string()), z0, td, ic));
                }
                "GATE" => {
                    if tok.len() < 3 {
                        return Err(err(&tr!("格式：GATE 名字 period= on= off=，或 GATE 名字 ext", "format: GATE NAME period= on= off=, or GATE NAME ext")));
                    }
                    claim(&mut gate_ln, crate::lang::pick("门极", "gate"), tok[1], lno).map_err(|e| err(&e))?;
                    if tok[2].eq_ignore_ascii_case("ext") {
                        if tok.len() > 3 {
                            return Err(errn(&tr!("外部门极 GATE 名字 ext 后面不能再有别的", "nothing may follow GATE NAME ext")));
                        }
                        gates.push(Gate { name: tok[1].into(), period: 0.0, on: 0.0, off: 0.0, ext: true });
                        continue;
                    }
                    let o = opts(2)?;
                    let g = |k: &str| o.get(k).ok_or_else(|| errn(&tr!("GATE 要 {k}=", "GATE needs {k}="))).and_then(|s| num(s));
                    let (p, on, off) = (g("period")?, g("on")?, g("off")?);
                    if !(p > 0.0 && p.is_finite()) {
                        return Err(errn(&tr!("period={p:e} 必须 > 0", "period={p:e} must be > 0")));
                    }
                    for (k, v) in [("on", on), ("off", off)] {
                        if !(0.0..=p).contains(&v) {
                            return Err(errn(&tr!("{k}={v:e} 超出 [0, period={p:e}]", "{k}={v:e} is outside [0, period={p:e}]")));
                        }
                    }
                    // 规范化：on == off → 常关；on = 0、off = period → 常开；其余把 = period 的折回 0
                    let (on, off) = if on == off {
                        (0.0, 0.0)
                    } else if off - on == p {
                        (0.0, p)
                    } else {
                        (if on == p { 0.0 } else { on }, if off == p { 0.0 } else { off })
                    };
                    gates.push(Gate { name: tok[1].into(), period: p, on, off, ext: false });
                }
                ".PROBE" => {
                    let rest = line[6..].trim();
                    let (nm, ex) = rest.split_once('=').ok_or_else(|| err(&tr!(".probe 名字 = 表达式", "format: .probe NAME = EXPRESSION")))?;
                    let nm = nm.trim();
                    if nm.is_empty() {
                        return Err(err(&tr!(".probe 名字 = 表达式", "format: .probe NAME = EXPRESSION")));
                    }
                    claim(&mut probe_ln, ".probe", nm, lno).map_err(|e| err(&e))?;
                    probe_defs.push((nm.into(), ex.trim().into(), lno));
                }
                ".WATCH" => watch_names.extend(tok[1..].iter().map(|s| s.to_string())),
                ".IC" => {
                    for t in &tok[1..] {
                        let (k, v) = t.split_once('=').ok_or_else(|| err(&tr!(".ic v(节点)=值 i(电感)=值（等号两边不能有空格）", "format: .ic v(node)=VALUE i(inductor)=VALUE (no spaces around '=')")))?;
                        ics.push((k.to_string(), num(v)?, lno));
                    }
                }
                ".PERIOD" => period = Some(num(tok.get(1).ok_or_else(|| err(&tr!(".period 值", "format: .period VALUE")))?)?),
                _ => return Err(err(&tr!("不认识的元件类型", "unknown element type"))),
            }
            // 走到这里这一行已经通过检查
            if ["R", "L", "C", "V", "D", "S", "T", "M", "K", "E", "G", "W"].contains(&kw.as_str()) {
                let key = |k: &str| tok.iter().find_map(|t| t.split_once('=').filter(|(a, _)| a.eq_ignore_ascii_case(k)).map(|(_, v)| v));
                let nodes = match kw.as_str() { "K" => &tok[3..], "W" => &tok[2..6], _ => &tok[2..4] };
                let text = match kw.as_str() {
                    "R" | "L" | "C" => tok[4].to_string(),
                    "V" => match (key("amp"), key("f")) {
                        (Some(a), Some(f)) => {
                            let off = if num(tok[4])? == 0.0 { String::new() } else { format!(" {}{}V", if tok[4].starts_with(['-', '+']) { "" } else { "+" }, tok[4]) };
                            format!("~{a}V {f}Hz{off}")
                        }
                        _ => format!("{}V", tok[4]),
                    },
                    "S" | "T" | "M" => key("gate").unwrap_or("").to_string(),
                    "K" => tok[2].to_string(),
                    "W" => format!("{}Ω {}s", key("z0").unwrap_or(""), key("td").unwrap_or("")),
                    "E" | "G" => tok[4..].iter().filter(|t| !t.contains('=')).copied().collect::<Vec<_>>().join(" "),
                    _ => String::new(),
                };
                parts.push(Part {
                    kind: kw.chars().next().unwrap(),
                    name: tok[1].to_string(),
                    nodes: nodes.iter().map(|s| if is_gnd(s) { "0".to_string() } else { s.to_string() }).collect(),
                    text,
                });
            }
        }
        let mut c = Self::build(title, raws, gates, mos, probe_defs, watch_names, ics, period)?;
        c.parts = parts;
        Ok(c)
    }

    #[allow(clippy::too_many_arguments)]
    fn build(
        title: String,
        raws: Vec<Raw>,
        gates: Vec<Gate>,
        mos: Vec<(String, String, bool)>,
        probe_defs: Vec<(String, String, usize)>,
        watch_names: Vec<String>,
        ics: Vec<(String, f64, usize)>,
        period: Option<f64>,
    ) -> Result<Circuit, String> {
        // 节点编号（地：0 / gnd 不分大小写）
        let mut nodes: Vec<String> = vec!["0".into()];
        let mut nid: HashMap<String, usize> = HashMap::from([("0".to_string(), 0)]);
        let mut node = |s: &str| -> usize {
            if is_gnd(s) {
                return 0;
            }
            if let Some(&i) = nid.get(s) {
                return i;
            }
            nodes.push(s.to_string());
            nid.insert(s.to_string(), nodes.len() - 1);
            nodes.len() - 1
        };
        // 先数支路电流
        struct B {
            kind: char,
            name: String,
            a: usize,
            b: usize,
            v: f64,
            vf: f64,
            gate: Option<String>,
            turns: Vec<f64>,
            wn: Vec<(usize, usize)>,
            ic: Option<f64>,
            ac: Option<(f64, f64, f64)>,
            fire: Option<String>,
            sat: Vec<(f64, f64)>,
            nl: Option<usize>,
            dep: Option<(String, Option<f64>, Option<f64>, usize)>,
        }
        let mut bs: Vec<B> = vec![];
        let mut nlcaps: Vec<NlCap> = vec![];
        for r in &raws {
            let mk = |kind, name: &str, a, b, v, vf, gate: Option<String>, ic| B {
                kind, name: name.to_string(), a, b, v, vf, gate, turns: vec![], wn: vec![], ic, ac: None, fire: None, sat: vec![], nl: None, dep: None,
            };
            match r {
                Raw::R(n, a, b, v) => bs.push(mk('R', n, node(a), node(b), *v, 0.0, None, None)),
                Raw::C(n, a, b, v, ic) => bs.push(mk('C', n, node(a), node(b), *v, 0.0, None, *ic)),
                Raw::Cn(n, a, b, tab) => {
                    let nc = NlCap::from_table(n, node(a), node(b), tab)?;
                    let mut b = mk('C', n, nc.a, nc.b, nc.cs[nc.seg_of(0.0)], 0.0, None, None);
                    b.nl = Some(nlcaps.len());
                    nlcaps.push(nc);
                    bs.push(b);
                }
                Raw::L(n, a, b, v, ic, sat) => {
                    let mut b = mk('L', n, node(a), node(b), *v, 0.0, None, Some(*ic));
                    b.sat = sat.clone();
                    bs.push(b);
                }
                Raw::V(n, a, b, v, ac) => {
                    let mut b = mk('V', n, node(a), node(b), *v, 0.0, None, None);
                    b.ac = *ac;
                    bs.push(b);
                }
                Raw::Sw(n, a, b, ron, vf, g) => bs.push(mk('S', n, node(a), node(b), *ron, *vf, g.clone(), None)),
                Raw::T(n, a, k, ron, vf, g) => {
                    let mut b = mk('S', n, node(a), node(k), *ron, *vf, None, None);
                    b.fire = Some(g.clone());
                    bs.push(b);
                }
                Raw::Dep(k, n, a, b, ex, lo, hi, ln) => {
                    let mut b = mk(*k, n, node(a), node(b), 0.0, 0.0, None, None);
                    b.dep = Some((ex.clone(), *lo, *hi, *ln));
                    bs.push(b);
                }
                Raw::K(n, turns, wn) => {
                    let mut b = mk('K', n, 0, 0, 0.0, 0.0, None, None);
                    b.turns = turns.clone();
                    b.wn = wn.iter().map(|(p, m)| (node(p), node(m))).collect();
                    bs.push(b);
                }
                Raw::W(n, nd, z0, td, ic) => {
                    let mut b = mk('W', n, 0, 0, *z0, *td, None, Some(*ic));
                    b.wn = vec![(node(&nd[0]), node(&nd[1])), (node(&nd[2]), node(&nd[3]))];
                    bs.push(b);
                }
            }
        }
        let elems: Vec<Elem> = bs.iter().filter(|b| matches!(b.kind, 'R' | 'C' | 'L' | 'V' | 'E' | 'G'))
            .map(|b| Elem { kind: b.kind, name: b.name.clone(), a: b.a, b: b.b, v: b.v, nl: b.nl }).collect();
        let nn = nodes.len() - 1; // 不含地
        let vi = |k: usize| if k == 0 { None } else { Some(k - 1) }; // 节点 → z 下标
        let mut nbr = 0;
        let mut br_of: Vec<Vec<usize>> = vec![];
        for b in &bs {
            let cnt = match b.kind {
                'L' if !b.sat.is_empty() => 2, // 电流、ψ
                'L' | 'V' | 'S' | 'E' | 'G' => 1,
                'R' if b.v < R_BRANCH => 1,
                'K' => b.turns.len(),
                'W' => 2,
                _ => 0,
            };
            br_of.push((nn + nbr..nn + nbr + cnt).collect());
            nbr += cnt;
        }
        let n = nn + nbr;
        let omega: Vec<f64> = bs.iter().filter_map(|b| b.ac.map(|(_, f, _)| 2.0 * std::f64::consts::PI * f)).collect();
        let wave0 = 1 + 2 * omega.len();
        let nu = wave0 + 8 * bs.iter().filter(|b| b.kind == 'W').count();
        // 多项式的时间单位取最短的延时：每段不超过它，系数和电压一个量级
        let wave_h = bs.iter().filter(|b| b.kind == 'W').map(|b| b.vf).fold(f64::INFINITY, f64::min);
        let mut lines: Vec<Line> = vec![];
        let mut e = DMat::zeros(n, n);
        let mut m = DMat::zeros(n, n);
        let mut bv = DMat::zeros(n, nu);
        let mut n_ac = 0;
        let mut switches = vec![];
        let mut sats: Vec<Sat> = vec![];
        let mut cons_rows: Vec<usize> = vec![]; // 只含节点电压的约束行（V 源、变压器电压比）
        let mut cons_cols: Vec<usize> = vec![]; // 约束电流（V 源电流、绕组电流）
        let mut at_rows: Vec<usize> = vec![]; // 安匝行
        let gidx: HashMap<String, usize> = gates.iter().enumerate().map(|(i, g)| (g.name.clone(), i)).collect();
        let mut probes: Vec<Probe> = vec![];
        let pz = |name: String, z: Vec<(usize, f64)>| Probe { name, z, zdot: vec![], one: 0.0, zc: vec![] };
        // 节点电压探针
        for k in 1..=nn {
            probes.push(pz(format!("v({})", nodes[k]), vec![(k - 1, 1.0)]));
        }
        // KCL：离开节点 a 的电流 j，移到右边 → M[a][·] -= 系数
        let stamp_leave = |m: &mut DMat, nd: usize, col: usize, s: f64| {
            if let Some(r) = vi(nd) {
                m.add(r, col, -s);
            }
        };
        for (bi, b) in bs.iter().enumerate() {
            let (a, bb) = (b.a, b.b);
            match b.kind {
                'R' => {
                    let g = 1.0 / b.v;
                    let mut z = vec![]; // 电导不进 m：在变换后的坐标里逐只叠加（见 gt）
                    if let Some(c) = vi(a) { z.push((c, g)); }
                    if let Some(c) = vi(bb) { z.push((c, -g)); }
                    if let Some(&r) = br_of[bi].first() {
                        // 0 = (va − vb) − R·i，和导通的开关一样
                        stamp_leave(&mut m, a, r, 1.0);
                        stamp_leave(&mut m, bb, r, -1.0);
                        for &(c, k) in &z {
                            m.add(r, c, k * b.v);
                        }
                        m.set(r, r, -b.v);
                        z = vec![(r, 1.0)];
                    }
                    probes.push(pz(format!("i({})", b.name), z));
                }
                'C' => {
                    for (p, q, s) in [(a, a, 1.0), (a, bb, -1.0), (bb, a, -1.0), (bb, bb, 1.0)] {
                        if let (Some(r), Some(c)) = (vi(p), vi(q)) {
                            e.add(r, c, b.v * s);
                        }
                    }
                    let mut zd = vec![];
                    let mut zc = vec![];
                    if let Some(j) = b.nl {
                        // 非线性：电流 = 当前段电容 × dv/dt，段电容在 mode 里按位图取
                        if let Some(c) = vi(a) { zc.push((j, c, 1.0)); }
                        if let Some(c) = vi(bb) { zc.push((j, c, -1.0)); }
                    } else {
                        if let Some(c) = vi(a) { zd.push((c, b.v)); }
                        if let Some(c) = vi(bb) { zd.push((c, -b.v)); }
                    }
                    probes.push(Probe { name: format!("i({})", b.name), z: vec![], zdot: zd, one: 0.0, zc });
                }
                'L' | 'V' | 'S' => {
                    let r = br_of[bi][0];
                    // 电流 a→b（V 源：从 + 端流出到外电路，源内部 b→a，所以离开 a 的是 −i）
                    let s = if b.kind == 'V' { -1.0 } else { 1.0 };
                    stamp_leave(&mut m, a, r, s);
                    stamp_leave(&mut m, bb, r, -s);
                    let vab = |row: usize, k: f64, m: &mut DMat| {
                        if let Some(c) = vi(a) { m.add(row, c, k); }
                        if let Some(c) = vi(bb) { m.add(row, c, -k); }
                    };
                    match b.kind {
                        'L' if !b.sat.is_empty() => {
                            // l0·dψ/dt = v；电流那一行随所在的段变，由 mode_leak 填
                            e.set(r + 1, r + 1, b.v);
                            vab(r + 1, 1.0, &mut m);
                            let mut knees: Vec<(f64, f64, f64)> = vec![];
                            for &(i, l) in &b.sat {
                                let p = knees.last().map_or(i, |&(i0, p0, s)| p0 + s * (i - i0));
                                knees.push((i, p, l / b.v));
                            }
                            sats.push(Sat { name: b.name.clone(), l0: b.v, br: r, x: 0, knees, bit0: 0 });
                        }
                        'L' => {
                            e.set(r, r, b.v);
                            vab(r, 1.0, &mut m);
                        }
                        'V' => {
                            vab(r, 1.0, &mut m);
                            bv.set(r, 0, -b.v);
                            if let Some((amp, _, ph)) = b.ac {
                                // amp·sin(ωt+ph) = amp·cos(ph)·sin ωt + amp·sin(ph)·cos ωt
                                bv.set(r, 1 + 2 * n_ac, -amp * ph.cos());
                                bv.set(r, 2 + 2 * n_ac, -amp * ph.sin());
                                n_ac += 1;
                            }
                            cons_rows.push(r);
                            cons_cols.push(r);
                        }
                        _ => {
                            let find = |g: &String| gidx.get(g).copied().ok_or_else(|| tr!("{}：没有门极 {g}（要先写 GATE 行）", "{}: no gate {g} (add a GATE line)", b.name));
                            let ctl = match &b.gate {
                                Some(g) => Ctl::Gate(find(g)?),
                                None => Ctl::Diode,
                            };
                            let fire = b.fire.as_ref().map(find).transpose()?;
                            switches.push(Switch { name: b.name.clone(), a, b: bb, br: r, ron: b.v, vf: b.vf, ctl, inhibit: None, fire });
                        }
                    }
                    probes.push(pz(format!("i({})", b.name), vec![(r, 1.0)]));
                    if !b.sat.is_empty() {
                        probes.push(pz(format!("flux({})", b.name), vec![(r + 1, b.v)]));
                    }
                }
                // 方程那一行由 mode_leak 填（限幅时不一样）
                'E' | 'G' => {
                    let r = br_of[bi][0];
                    let s = if b.kind == 'E' { -1.0 } else { 1.0 };
                    stamp_leave(&mut m, a, r, s);
                    stamp_leave(&mut m, bb, r, -s);
                    probes.push(pz(format!("i({})", b.name), vec![(r, 1.0)]));
                }
                'K' => {
                    let brs = &br_of[bi];
                    for (k, &(p, q)) in b.wn.iter().enumerate() {
                        stamp_leave(&mut m, p, brs[k], 1.0);
                        stamp_leave(&mut m, q, brs[k], -1.0);
                        probes.push(pz(format!("i({}.{})", b.name, k + 1), vec![(brs[k], 1.0)]));
                    }
                    // 电压比：(v_pk − v_mk)/n_k − (v_p1 − v_m1)/n_1 = 0，放在第 k 个绕组的行
                    let (p0, q0) = b.wn[0];
                    for k in 1..b.turns.len() {
                        let row = brs[k];
                        let (p, q) = b.wn[k];
                        for (nd, s) in [(p, 1.0 / b.turns[k]), (q, -1.0 / b.turns[k]), (p0, -1.0 / b.turns[0]), (q0, 1.0 / b.turns[0])] {
                            if let Some(c) = vi(nd) { m.add(row, c, s); }
                        }
                        cons_rows.push(row);
                    }
                    // 安匝：Σ n_k i_k = 0，放在第 1 个绕组的行
                    for k in 0..b.turns.len() {
                        m.set(brs[0], brs[k], b.turns[k]);
                    }
                    at_rows.push(brs[0]);
                    cons_cols.extend(brs.iter().copied());
                }
                'W' => {
                    let mut ports = [(0, 0, 0); 2];
                    for (k, &(p, q)) in b.wn.iter().enumerate() {
                        let r = br_of[bi][k];
                        // 0 = (v_p − v_q) − Z0·i − 到达的波
                        stamp_leave(&mut m, p, r, 1.0);
                        stamp_leave(&mut m, q, r, -1.0);
                        if let Some(c) = vi(p) { m.add(r, c, 1.0); }
                        if let Some(c) = vi(q) { m.add(r, c, -1.0); }
                        m.set(r, r, -b.v);
                        bv.set(r, wave0 + 8 * lines.len() + 4 * k, -1.0);
                        ports[k] = (p, q, r);
                        probes.push(pz(format!("i({}.{})", b.name, k + 1), vec![(r, 1.0)]));
                    }
                    lines.push(Line { name: b.name.clone(), z0: b.v, td: b.vf, ic: b.ic.unwrap_or(0.0), ports });
                }
                _ => unreachable!(),
            }
        }
        for (n, zh, en) in [(switches.len(), "开关", "switches"), (gates.len(), "门极", "gates")] {
            if n > MAX_BITS {
                let what = crate::lang::pick(zh, en);
                return Err(tr!("网表里有 {n} 个{what}，最多 {MAX_BITS} 个（M 算两个开关：沟道和体二极管；D、S、T 各算一个）", "the netlist has {n} {what}; the limit is {MAX_BITS} (an M counts as two switches, its channel and its body diode; a D, an S or a T counts as one)"));
            }
        }
        let nk: usize = sats.iter().map(|s| 2 * s.knees.len()).sum();
        if switches.len() + nk > MAX_BITS {
            return Err(tr!("开关 {} 个加上饱和电感的拐点（每个占两位，共 {nk} 位）超过上限 {MAX_BITS}", "{} switches plus the saturation points of the inductors (two each, {nk} in total) exceed the limit of {MAX_BITS}", switches.len()));
        }
        // MOSFET 组
        let sw_idx: HashMap<String, usize> = switches.iter().enumerate().map(|(i, s)| (s.name.clone(), i)).collect();
        for (nm, g, single) in &mos {
            if *single {
                let d = sw_idx[&format!("{nm}.d")];
                switches[d].inhibit = Some(gidx[g]);
            }
        }
        let mosfets = mos
            .into_iter()
            .map(|(nm, g, _)| Mosfet { ch: sw_idx[&format!("{nm}.ch")], d: sw_idx[&format!("{nm}.d")], name: nm, gate: g })
            .collect();
        // 命名探针
        for (nm, ex, ln) in probe_defs {
            if probes.iter().any(|p| p.name == nm) {
                return Err(tr!("第 {ln} 行：.probe {nm} 和自动探针重名，换个名字", "line {ln}: .probe {nm} clashes with an automatic probe; use another name"));
            }
            let p = parse_expr(&ex, &probes).map_err(|e| tr!("第 {ln} 行：.probe {nm}：{e}", "line {ln}: .probe {nm}: {e}"))?;
            probes.push(Probe { name: nm, ..p });
        }
        // 受控源的表达式
        let (mut deps, mut limits) = (vec![], vec![]);
        for (bi, b) in bs.iter().enumerate() {
            let Some((ex, lo, hi, ln)) = &b.dep else { continue };
            let p = parse_expr(ex, &probes).map_err(|e| tr!("第 {ln} 行：{}：{e}", "line {ln}: {}: {e}", b.name))?;
            if !p.zdot.is_empty() || !p.zc.is_empty() {
                return Err(tr!("第 {ln} 行：{}：表达式里不能用电容电流", "line {ln}: {}: a capacitor current cannot be used in the expression", b.name));
            }
            if p.z.iter().any(|(c, _)| cons_cols.contains(c)) {
                return Err(tr!("第 {ln} 行：{}：表达式里不能用电压源和变压器绕组的电流；在那条支路里串一个 E 名字 b a 0，它的 i() 就是从 a 流到 b 的电流", "line {ln}: {}: the current of a voltage source or a transformer winding cannot be used in the expression; put E NAME b a 0 in series with that branch; its i() is the current from a to b", b.name));
            }
            let mut lim = vec![];
            for (sign, level) in [(1.0, *hi), (-1.0, *lo)] {
                if let Some(level) = level {
                    lim.push((sign, level, limits.len()));
                    limits.push(Limit { dep: deps.len(), sign, level });
                }
            }
            deps.push(Dep { volt: b.kind == 'E', a: b.a, b: b.b, br: br_of[bi][0], z: p.z, one: p.one, lim });
        }
        let nbit = switches.len() + nk + limits.len();
        if nbit > MAX_BITS {
            return Err(tr!("开关 {} 个、饱和拐点 {nk} 位、受控源限幅 {} 个，合计超过上限 {MAX_BITS}", "{} switches, {nk} for saturation points and {} source limits exceed the total of {MAX_BITS}", switches.len(), limits.len()));
        }
        let mut shift = nbit as u32;
        for nc in &mut nlcaps {
            nc.shift = shift;
            shift += nc.width;
        }
        if shift as usize > MAX_BITS {
            return Err(tr!("开关 {} 个，加上 cossv= 各表的分段号，一共要 {shift} 位，超过上限 {MAX_BITS}：减少 cossv= 表的点数，或把不要紧的管子改用 coss=", "{} switches plus the segment numbers of the cossv= tables need {shift} bits; the limit is {MAX_BITS}: use fewer points in the cossv= tables, or coss= for the less important transistors", switches.len()));
        }
        for d in &mut deps {
            for l in &mut d.lim {
                l.2 += switches.len() + nk;
            }
        }
        let pidx: HashMap<String, usize> = probes.iter().enumerate().map(|(i, p)| (p.name.clone(), i)).collect();
        let watch = watch_names
            .iter()
            .map(|w| pidx.get(w).copied().ok_or_else(|| tr!(".watch：没有探针 {w}（可用：{}）", ".watch: no probe {w} (available: {})", probes.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(" "))))
            .collect::<Result<Vec<_>, _>>()?;

        // 坐标变换（节点块）：
        //   1) 约束空间 R：V 源、变压器电压比这些「只含节点电压」的约束行张成的空间（直流源 → 这些坐标是常数）；
        //   2) 零空间 N 里再分有电容的方向（状态）和没有电容的方向（代数量）。
        // 约束电流（V 源电流、绕组电流）只出现在 R 方向的 KCL 和安匝行里，第二步单独解（带电容充电电流）。
        let all: Vec<usize> = (0..nn).collect();
        let g = m.sub(&cons_rows, &all);
        let (lg, vg) = sym_eig(&g.transpose().matmul(&g));
        let lgmax = lg.iter().fold(0.0f64, |s, v| s.max(v.abs()));
        let rcols: Vec<usize> = (0..nn).filter(|&j| lg[j] > 1e-10 * lgmax.max(1e-300)).collect();
        let ncols: Vec<usize> = (0..nn).filter(|&j| lg[j] <= 1e-10 * lgmax.max(1e-300)).collect();
        if rcols.len() != cons_rows.len() {
            return Err(tr!("电压源 / 变压器约束线性相关（{} 条约束只有 {} 个独立）：是不是有电压源并联或成环？", "voltage source / transformer constraints are linearly dependent ({} constraints, only {} independent): are voltage sources in parallel or in a loop?", cons_rows.len(), rcols.len()));
        }
        let rb = vg.sub(&all, &rcols);
        let nb = vg.sub(&all, &ncols);
        let cn = e.sub(&all, &all);
        // 哪些方向没有电容只看接法、和容值无关，所以按「每颗电容都是 1」分。直接拿真实电容矩阵做特征分解的话，
        // 470 µF 和 100 pF 在一起时小电容那边的方向只准到 1e-14 ~ 1e-9，没有电容的方向里会混进别的节点，
        // 代数方程该全 0 的行就不是 0 了（见 mode() 的判秩）。
        // 有电容的方向（状态坐标）反过来必须直接取真实电容矩阵的特征向量：先按单位电容转一次，1 F 和 200 pF 的节点
        // 就混在一起，小电容那边的有效位再也分不回来（1 F 计电荷电容的电压差到 1e-2）。最后对没有电容的方向正交化。
        let mut c1 = DMat::zeros(nn, nn);
        for b in bs.iter().filter(|b| b.kind == 'C' && b.v != 0.0) {
            for (p, q, s) in [(b.a, b.a, 1.0), (b.a, b.b, -1.0), (b.b, b.a, -1.0), (b.b, b.b, 1.0)] {
                if let (Some(r), Some(c)) = (vi(p), vi(q)) {
                    c1.add(r, c, s);
                }
            }
        }
        let nc = ncols.len();
        let (l1, u1) = sym_eig(&nb.transpose().matmul(&c1).matmul(&nb));
        // 门槛按 1 取：全部电容都落在约束方向时（浮空副边直接挂电容）l1 只剩舍入，不能拿它自己当参照
        let l1max = l1.iter().fold(1.0f64, |s, v| s.max(v.abs()));
        let alln: Vec<usize> = (0..nc).collect();
        let (capd, free): (Vec<usize>, Vec<usize>) = (0..nc).partition(|&j| l1[j] > 1e-10 * l1max);
        let nbf = nb.matmul(&u1.sub(&alln, &free));
        let (lam, u) = sym_eig(&nb.transpose().matmul(&cn).matmul(&nb));
        let mut big = alln.clone(); // 特征值最大的 capd.len() 个（保持原来的列序）
        big.sort_by(|&i, &j| lam[j].abs().total_cmp(&lam[i].abs()));
        big.truncate(capd.len());
        big.sort_unstable();
        let mut nbc = nb.matmul(&u.sub(&alln, &big));
        let leak = nbf.matmul(&nbf.transpose().matmul(&nbc));
        for j in 0..nbc.c {
            for i in 0..nn {
                nbc.add(i, j, -leak.at(i, j));
            }
            let len = (0..nn).map(|i| nbc.at(i, j).powi(2)).sum::<f64>().sqrt();
            for i in 0..nn {
                nbc.set(i, j, nbc.at(i, j) / len);
            }
        }
        // 没有电容的方向改用稀疏的基：只靠电容连着的一块节点整体浮动时，块里各节点的系数正好都是 1，块内电阻的电导
        // 在这个方向上精确相消。特征向量把几个这样的方向混在一起，100 S 和 5 µS 的电导都在块里时舍入剩下 1e-14 S，
        // 会被 mode() 的判秩当成真的电导，「流出这一块的电感电流之和为 0」就认不出来（EMI 滤波接整流桥，电网侧悬空）。
        // 张成的空间不变；初值投影只用有电容的方向，不要求这里正交。
        let nbs = {
            let caps: Vec<_> = bs.iter().filter(|b| b.kind == 'C' && b.v != 0.0).collect();
            let mut s = DMat::zeros(g.r + caps.len(), nn);
            for i in 0..g.r {
                for j in 0..nn {
                    s.set(i, j, g.at(i, j));
                }
            }
            for (k, b) in caps.iter().enumerate() {
                for (p, v) in [(b.a, 1.0), (b.b, -1.0)] {
                    if let Some(j) = vi(p) {
                        s.add(g.r + k, j, v);
                    }
                }
            }
            let w = sparse_null(s);
            if w.c == free.len() { w } else { nbf.clone() }
        };
        let r = rcols.len();
        let nr0 = r;
        let mut q = DMat::zeros(nn, nn);
        for i in 0..nn {
            for j in 0..r {
                q.set(i, j, rb.at(i, j));
            }
            for j in 0..capd.len() {
                q.set(i, r + j, nbc.at(i, j));
            }
            for j in 0..free.len() {
                q.set(i, r + capd.len() + j, nbs.at(i, j));
            }
        }
        let mut t = DMat::eye(n);
        for i in 0..nn {
            for j in 0..nn {
                t.set(i, j, q.at(i, j));
            }
        }
        let mut d_idx = vec![];
        let mut a_idx: Vec<usize> = (0..r).collect();
        let mut a_rows = vec![];
        for j in 0..ncols.len() {
            if j < capd.len() {
                d_idx.push(r + j);
            } else {
                a_idx.push(r + j);
                a_rows.push(r + j);
            }
        }
        for j in nn..n {
            if e.at(j, j) != 0.0 {
                d_idx.push(j);
            } else {
                if !cons_cols.contains(&j) {
                    a_idx.push(j);
                }
                if !at_rows.contains(&j) {
                    a_rows.push(j);
                }
            }
        }
        let rows2: Vec<usize> = (0..r).chain(at_rows.iter().copied()).collect();
        if a_idx.len() != a_rows.len() || rows2.len() != cons_cols.len() {
            return Err(tr!("内部错误：方程数和未知量数对不上（{}/{}，{}/{}）", "internal error: equation and unknown counts do not match ({}/{}, {}/{})", a_rows.len(), a_idx.len(), rows2.len(), cons_cols.len()));
        }
        let nd = d_idx.len();
        let mut knees = vec![];
        for s in &mut sats {
            s.x = d_idx.iter().position(|&d| d == s.br + 1).expect("the flux of a saturable inductor is a state");
            s.bit0 = switches.len() + knees.len();
            for &(_, level, _) in &s.knees {
                knees.extend([1.0, -1.0].map(|sign| Knee { x: s.x, sign, level }));
            }
        }
        let sat_at = |br: usize| sats.iter().find(|s| s.br == br);
        // 初始状态
        let mut x0 = vec![0.0; nd + nu];
        x0[nd] = 1.0;
        for k in 0..omega.len() {
            x0[nd + 2 + 2 * k] = 1.0; // cos(0) = 1
        }
        for (k, l) in lines.iter().enumerate() {
            for j in 0..2 {
                x0[nd + wave0 + 8 * k + 4 * j] = l.ic;
            }
        }
        let mut vnode = vec![0.0; nn];
        let mut given = vec![false; nn];                     // 网表写明了初值的节点
        // .ic 只接受 v(节点) 和 i(电感)：命名探针、其他支路电流以前只取线性组合第一项、丢系数（还可能把节点下标
        // 当状态下标用），现在一律报错
        for (k, v, ln) in &ics {
            if let Some(nm) = k.strip_prefix("v(").and_then(|s| s.strip_suffix(')')) {
                let i = if is_gnd(nm) { 0 } else { *nid.get(nm).ok_or_else(|| tr!("第 {ln} 行：.ic {k}：没有节点 {nm}", "line {ln}: .ic {k}: no node {nm}"))? };
                if i > 0 {
                    vnode[i - 1] = *v;
                    given[i - 1] = true;
                }
            } else if let Some(nm) = k.strip_prefix("i(").and_then(|s| s.strip_suffix(')')) {
                let bi = bs.iter().position(|b| b.kind == 'L' && b.name == nm)
                    .ok_or_else(|| tr!("第 {ln} 行：.ic {k}：{nm} 不是电感（.ic 的 i() 只接受电感电流）", "line {ln}: .ic {k}: {nm} is not an inductor (i() in .ic only accepts inductor currents)"))?;
                let r = br_of[bi][0];
                if let Some(s) = sat_at(r) {
                    x0[s.x] = s.psi(*v);
                    continue;
                }
                let kk = d_idx.iter().position(|&d| d == r).ok_or_else(|| tr!("第 {ln} 行：.ic {k}：内部错误，电感电流不是状态", "line {ln}: .ic {k}: internal error, the inductor current is not a state"))?;
                x0[kk] = *v;
            } else {
                return Err(tr!("第 {ln} 行：.ic {k}：只接受 v(节点)=值 和 i(电感)=值（命名探针不能写在 .ic 里）", "line {ln}: .ic {k}: only v(node)=VALUE and i(inductor)=VALUE are accepted (named probes cannot be used in .ic)"));
            }
        }
        for b in &bs {
            if b.kind == 'C' {
                if let Some(v) = b.ic {
                    // 只给单端接地的电容用：另一端是地
                    let (i, v) = if b.b == 0 { (b.a, v) } else { (b.b, -v) };
                    if i > 0 {
                        vnode[i - 1] = v;
                        given[i - 1] = true;
                    }
                }
            }
            if b.kind == 'L' {
                let r = br_of[bs.iter().position(|x| std::ptr::eq(x, b)).unwrap()][0];
                if let (Some(s), Some(v)) = (sat_at(r), b.ic) {
                    if v != 0.0 { x0[s.x] = s.psi(v); }
                }
                if let (Some(kk), Some(v)) = (d_idx.iter().position(|&d| d == r), b.ic) {
                    if v != 0.0 { x0[kk] = v; }
                }
            }
        }
        // 浮地电压源只有一端写了初值：另一端按 t = 0 的电源电压推出来（源串源就一路推下去）。
        // 不推的话没写的那端当 0，下面投影时差额被两端平分，写明的初值也跟着变。
        loop {
            let mut more = false;
            for b in bs.iter().filter(|b| b.kind == 'V' && b.a > 0 && b.b > 0) {
                let v = b.v + b.ac.map_or(0.0, |(amp, _, ph)| amp * ph.sin());
                let (i, j) = (b.a - 1, b.b - 1);
                if given[i] != given[j] {
                    if given[j] { vnode[i] = vnode[j] + v } else { vnode[j] = vnode[i] - v }
                    given[i] = true;
                    given[j] = true;
                    more = true;
                }
            }
            if !more {
                break;
            }
        }
        // 电压源、变压器要求的节点电压关系：写明的初值不动，让没写的节点去满足。没接电容的节点先让（它们本来就没有
        // 初值可言），接了电容的只在非动不可时离开 0 V。写明的值自己就互相矛盾时才折中，并且说出来。
        let mut notes = vec![];
        if nr0 > 0 {
            let scale = vnode.iter().fold(1.0f64, |s, v| s.max(v.abs()));
            let want: Vec<f64> = cons_rows.iter().map(|&r| -bv.at(r, 0) - (0..omega.len()).map(|k| bv.at(r, 2 + 2 * k)).sum::<f64>()).collect();
            let resid = |v: &[f64]| -> Vec<f64> { want.iter().zip(&g.matvec(v)).map(|(w, x)| w - x).collect() };
            let mut cap = vec![false; nn];
            for b in bs.iter().filter(|b| b.kind == 'C' && b.v != 0.0) {
                for i in [b.a, b.b] {
                    if i > 0 { cap[i - 1] = true; }
                }
            }
            let rows: Vec<usize> = (0..nr0).collect();
            let pick = |c: bool| -> Vec<usize> { (0..nn).filter(|&i| !given[i] && cap[i] == c).collect() };
            let (fi, ci) = (pick(false), pick(true));
            let (gf, gc) = (g.sub(&rows, &fi), g.sub(&rows, &ci));
            let floor = 1e-10 * lgmax;
            // 没接电容的节点够不着的那部分关系（左零空间方向），才由接了电容的节点来补
            let mut p = DMat::eye(nr0);
            if !fi.is_empty() {
                let (l, u) = sym_eig(&gf.matmul(&gf.transpose()));
                for k in (0..nr0).filter(|&k| l[k] > floor) {
                    for i in 0..nr0 {
                        for j in 0..nr0 {
                            p.add(i, j, -u.at(i, k) * u.at(j, k));
                        }
                    }
                }
            }
            let mut v = vnode.clone();
            for (&i, d) in ci.iter().zip(min_norm(&p.matmul(&gc), &p.matvec(&resid(&v)), floor)) {
                v[i] += d;
            }
            for (&i, d) in fi.iter().zip(min_norm(&gf, &resid(&v), floor)) {
                v[i] += d;
            }
            let left = resid(&v);
            if left.iter().any(|r| r.abs() > 1e-6 * scale) {
                let fin = min_norm(&g, &left, floor);
                for i in (0..nn).filter(|&i| given[i] && fin[i].abs() > 1e-6 * scale) {
                    let (n, a, b) = (&nodes[i + 1], tidy(vnode[i]), tidy(v[i] + fin[i]));
                    notes.push(tr!("初值互相矛盾：v({n}) 写的是 {a} V，和电压源、变压器匝比以及别的初值合不上，实际从 {b} V 开始", "initial values contradict each other: v({n}) is given as {a} V, which does not fit the voltage sources, transformer ratios and other initial values; it starts at {b} V"));
                }
            }
            // 只差舍入就用原来的，不动没有这个问题的网表
            let moves = |j: usize| (0..nn).map(|i| q.at(i, j) * (v[i] - vnode[i])).sum::<f64>().abs() > 1e-9 * scale;
            if d_idx.iter().any(|&d| d < nn && moves(d)) {
                vnode = v;
            }
        }
        // 两端都不接地的电容：没写初值的节点按 0 V 算，电容可能一开始就带着电压，而网表里看不出来。提一句，不改结果。
        // 接在电源上的节点电压由电源定，算写明了。MOSFET 的 Coss 不提（几乎每个半桥都这样，第一次开关就过去了）
        let mut known: Vec<Option<f64>> = std::iter::once(Some(0.0)).chain((0..nn).map(|_| None)).collect();
        loop {
            let mut more = false;
            for b in bs.iter().filter(|b| b.kind == 'V') {
                let v = b.v + b.ac.map_or(0.0, |(amp, _, ph)| amp * ph.sin());
                match (known[b.a], known[b.b]) {
                    (Some(x), None) => { known[b.b] = Some(x - v); more = true; }
                    (None, Some(y)) => { known[b.a] = Some(y + v); more = true; }
                    _ => {}
                }
            }
            if !more {
                break;
            }
        }
        for i in 0..nn {
            if given[i] && known[i + 1].is_none() {
                known[i + 1] = Some(vnode[i]);
            }
        }
        for b in bs.iter().filter(|b| b.kind == 'C' && b.a > 0 && b.b > 0 && !b.name.ends_with(".coss")) {
            let at = |k: usize| known[k].unwrap_or_else(|| vnode[k - 1]);
            let v = tidy(at(b.a) - at(b.b));
            let free = if known[b.a].is_none() { b.a } else { b.b };
            if v != 0.0 && known[free].is_none() {
                let (c, x, y, f, z) = (&b.name, &nodes[b.a], &nodes[b.b], &nodes[free], tidy(at(free)));
                notes.push(tr!("电容 {c} 两端都不接地，t = 0 时带 {v} V：v({f}) 没写初值，按 {z} V 算。用 .ic v({x})=… v({y})=… 写明它的初始电压；本来就要这样，写上 v({f})={z}", "neither end of capacitor {c} is grounded and it starts with {v} V: v({f}) has no initial value, so it is taken as {z} V. State the initial voltage with .ic v({x})=... v({y})=...; if this is what you want, write v({f})={z}"));
            }
        }
        for (kk, &d) in d_idx.iter().enumerate() {
            if d < nn {
                x0[kk] = (0..nn).map(|i| q.at(i, d) * vnode[i]).sum();
            }
        }
        // 逐只电阻算 g·d·dᵀ（d = 它两端在各坐标方向上的差）。先装配成节点电导矩阵再变换的话，100 S 和 5 µS 加在同一格里
        // 就丢掉低位，整块浮动的方向上剩下 1e-14 S 的假电导，判秩把它当真。两端系数相等时 d 恒为 0，不留舍入。
        let mut gt = DMat::zeros(n, n);
        for b in bs.iter().filter(|b| b.kind == 'R' && b.v >= R_BRANCH) {
            let d: Vec<(usize, f64)> = (0..nn)
                .filter_map(|j| {
                    let (x, y) = (vi(b.a).map_or(0.0, |i| q.at(i, j)), vi(b.b).map_or(0.0, |i| q.at(i, j)));
                    let v = x - y;
                    (v.abs() > NOISE * (x.abs() + y.abs())).then_some((j, v))
                })
                .collect();
            for &(i, x) in &d {
                for &(j, y) in &d {
                    gt.add(i, j, -(x * y) / b.v);
                }
            }
        }
        // 变换坐标下的关联向量 w = Tᵀ(e_a − e_b)（只有节点块非零）：换段时 E += ΔC·w·wᵀ
        let (mut nl_c0, mut nl_w) = (vec![], vec![]);
        for b in bs.iter().filter(|b| b.nl.is_some()) {
            nl_c0.push(b.v);
            let at = |k: usize, j: usize| vi(k).map_or(0.0, |i| t.at(i, j));
            nl_w.push((0..nn).map(|j| (j, at(b.a, j) - at(b.b, j))).filter(|w| w.1 != 0.0).collect());
        }
        Ok(Circuit {
            nlcaps, nl_c0, nl_w,
            title, nodes, n, nd, nu, omega, switches, gates, mosfets, probes, elems, sats, knees, deps, limits, lines, wave0, wave_h, parts: vec![], watch, period, x0, notes,
            e: t.transpose().matmul(&e).matmul(&t), m0: m, gt, b0: bv, t, d_idx, a_idx, a_rows, rows2, c_idx: cons_cols, nr: r, crows: cons_rows,
        })
    }

    /// 开关组合（bit i = 第 i 个开关导通）下的线性系统
    pub fn mode(&self, bits: Bits) -> Result<ModeSys, String> {
        self.mode_leak(bits, 0.0)
    }

    /// 同上，断开的开关另并一个漏电导 g（S）；g = 0 就是理想断开
    pub fn mode_leak(&self, bits: Bits, g: f64) -> Result<ModeSys, String> {
        let n = self.n;
        let nu = self.nu;
        // 各颗随电压变化的电容现在的段电容；和名义值不同就给 E 加秩 1 修正
        let segc: Vec<f64> = self.nlcaps.iter().map(|nc| nc.cs[nc.seg_in(bits)]).collect();
        let mut e_seg = None;
        for (j, w) in self.nl_w.iter().enumerate() {
            let dc = segc[j] - self.nl_c0[j];
            if dc != 0.0 {
                let em: &mut DMat = e_seg.get_or_insert_with(|| self.e.clone());
                for &(p, wp) in w {
                    for &(q, wq) in w {
                        em.add(p, q, dc * wp * wq);
                    }
                }
            }
        }
        let e = e_seg.as_ref().unwrap_or(&self.e);
        let mut m = self.m0.clone();
        let mut b = self.b0.clone();
        for (i, s) in self.switches.iter().enumerate() {
            let r = s.br;
            let on = bits >> i & 1 == 1;
            let vi = |k: usize| if k == 0 { None } else { Some(k - 1) };
            if on {
                // 0 = (va − vb) − Ron·i − Vf
                if let Some(c) = vi(s.a) { m.add(r, c, 1.0); }
                if let Some(c) = vi(s.b) { m.add(r, c, -1.0); }
                m.set(r, r, -s.ron);
                b.set(r, 0, -s.vf);
            } else {
                // 0 = g·(va − vb) − i（g = 0：开路）
                if g > 0.0 {
                    if let Some(c) = vi(s.a) { m.add(r, c, g); }
                    if let Some(c) = vi(s.b) { m.add(r, c, -g); }
                }
                m.set(r, r, -1.0);
            }
        }
        for s in &self.sats {
            // 0 = ψ − s·i − c：当前这一段的直线
            let (sign, k) = s.seg(bits);
            let (i0, p0, slope) = if k == 0 { (0.0, 0.0, 1.0) } else { s.knees[k - 1] };
            m.set(s.br, s.br + 1, 1.0);
            m.set(s.br, s.br, -slope);
            b.set(s.br, 0, -sign * (p0 - slope * i0));
        }
        for d in &self.deps {
            // 0 = X − 表达式；限幅时 0 = X − 限幅值。X = 电压差（E）或自己的电流（G）
            if d.volt {
                if d.a > 0 { m.add(d.br, d.a - 1, 1.0); }
                if d.b > 0 { m.add(d.br, d.b - 1, -1.0); }
            } else {
                m.add(d.br, d.br, 1.0);
            }
            if let Some(l) = d.lim.iter().find(|l| bits >> l.2 & 1 == 1) {
                b.set(d.br, 0, -l.1);
            } else {
                for &(c, k) in &d.z {
                    m.add(d.br, c, -k);
                }
                b.set(d.br, 0, -d.one);
            }
        }
        let tt = self.t.transpose();
        let mut mt = tt.matmul(&m).matmul(&self.t);
        add_all(&mut mt, &self.gt);
        let bt = tt.matmul(&b);
        let (d, a, ar) = (&self.d_idx, &self.a_idx, &self.a_rows);
        let nd = d.len();
        let na = a.len();
        let nx = nd + nu;
        // 振荡器块 Ω（nu×nu）：d(sin)/dt = ω cos，d(cos)/dt = −ω sin
        let mut om = DMat::zeros(nu, nu);
        for (k, &w) in self.omega.iter().enumerate() {
            om.set(1 + 2 * k, 2 + 2 * k, w);
            om.set(2 + 2 * k, 1 + 2 * k, -w);
        }
        // 到达的波 Σ y_k·(t/wave_h)^k：dy_k/dt = (k+1)·y_{k+1}/wave_h
        for j in 0..2 * self.lines.len() {
            for k in 0..3 {
                let i = self.wave0 + 4 * j + k;
                om.set(i, i + 1, (k + 1) as f64 / self.wave_h);
            }
        }
        // K = M_aa⁻¹ [M_ad | b_a]
        let mut rhs = DMat::zeros(na, nx);
        for (i, &ai) in ar.iter().enumerate() {
            for (j, &dj) in d.iter().enumerate() {
                rhs.set(i, j, mt.at(ai, dj));
            }
            for u in 0..nu {
                rhs.set(i, nd + u, bt.at(ai, u));
            }
        }
        let maa = mt.sub(ar, a);
        // [M_dd | b_d]
        let mut fd = DMat::zeros(nd, nx);
        for (i, &di) in d.iter().enumerate() {
            for (j, &dj) in d.iter().enumerate() {
                fd.set(i, j, mt.at(di, dj));
            }
            for u in 0..nu {
                fd.set(i, nd + u, bt.at(di, u));
            }
        }
        // 约束坐标 y_R 只由外部输入决定：M[约束行, R]·y_R = −b[约束行]（开关不改这些行）。
        // 交流源时 y_R 随时间变，节点电容耦合项 E_dR·dy_R/dt 要从状态方程右边减掉
        // （例：交流源两端各有电容接地——源的一端电位跟着另一端的电容一起动）。
        let nr = self.nr;
        if nu > 1 && nr > 0 {
            let rr: Vec<usize> = (0..nr).collect();
            let gr = mt.sub(&self.crows, &rr);
            let bu = bt.sub(&self.crows, &(0..nu).collect::<Vec<_>>());
            let yr = solve(&gr, &bu.scale(-1.0)).ok_or_else(|| tr!("约束坐标方程奇异", "constraint coordinate equations are singular"))?; // nr × nu
            let ydr = yr.matmul(&om); // dy_R/dt 的 u 系数
            let edr = e.sub(d, &rr);
            let corr = edr.matmul(&ydr); // nd × nu
            for i in 0..nd {
                for u in 0..nu {
                    fd.add(i, nd + u, -corr.at(i, u));
                }
            }
        }
        let mda = mt.sub(d, a);
        let edd = e.sub(d, d);
        let mut cons = None;
        // 指数 2 判定：清掉舍入噪声后 M_aa 缺秩就是指数 2，缺的行组合（左零空间）就是状态约束。
        // 噪声要连变换矩阵一起清：T 来自特征分解，该是 0 的地方有 1e-17。例：串联谐振腔 L—C—变压器，中间两个节点只接
        // 电感电流（状态），代数块里那一行本该全 0，留着噪声会被平衡放大、当成非奇异，A 里冒出 1e29。
        // 非奇异时仍用没清过的矩阵求解。
        let tc = DMat { r: self.t.r, c: self.t.c, a: self.t.a.iter().map(|&v| if v.abs() <= NOISE { 0.0 } else { v }).collect() };
        let ttc = tc.transpose();
        let mut mc = ttc.matmul_clean(&m).matmul_clean(&tc);
        add_all(&mut mc, &self.gt);
        let maa_c = mc.sub(ar, a);
        let (piv_rows, nul) = left_null(&maa_c);
        let k = if na == 0 {
            rhs
        } else if nul.r == 0 {
            solve(&maa, &rhs).ok_or_else(|| tr!("开关组合 [{}] 下代数方程奇异（元件取值跨度过大？）", "algebraic equations are singular for switch state [{}] (element values too far apart?)", self.describe_bits(bits)))?
        } else {
            // 指数 2：电感割集（如两只整流管都关断时 Lr、Lm 串联）或电容环。
            // M_aa 的左零空间 W 给出状态约束 C·[x;1] = W^T [M_ad | b_a] = 0；把这几行换成它的导数 C_x·dx/dt = 0。
            let mut w = nul.transpose();
            orthonormalize_cols(&mut w);
            let (maa, mda) = (maa_c, mc.sub(d, a));
            let mut rhs = DMat::zeros(na, nx);
            let btc = ttc.matmul_clean(&b);
            for (i, &ai) in ar.iter().enumerate() {
                for (j, &dj) in d.iter().enumerate() {
                    rhs.set(i, j, mc.at(ai, dj));
                }
                for u in 0..nu {
                    rhs.set(i, nd + u, btc.at(ai, u));
                }
            }
            let c = w.transpose().matmul_clean(&rhs); // k × (nd+nu)
            let krows: Vec<usize> = (0..nul.r).collect();
            let cx = c.sub(&krows, &(0..nd).collect::<Vec<_>>());
            let g = solve(&edd.transpose(), &cx.transpose()).ok_or_else(|| tr!("E_dd 奇异", "E_dd is singular"))?.transpose(); // C_x E⁻¹
            let top = maa.sub(&piv_rows, &(0..na).collect::<Vec<_>>());
            let bot = g.matmul_clean(&mda);
            let rtop = rhs.sub(&piv_rows, &(0..nx).collect::<Vec<_>>());
            // 求导后的约束：C_x·dx/dt + C_u·Ω·u = 0（交流源进约束时 C_u ≠ 0）
            let mut rbot = g.matmul(&fd);
            let cuo = c.sub(&krows, &(nd..nx).collect::<Vec<_>>()).matmul(&om);
            for i in 0..rbot.r {
                for u in 0..nu {
                    rbot.add(i, nd + u, cuo.at(i, u));
                }
            }
            let mut s = DMat::zeros(na, na);
            let mut rr = DMat::zeros(na, nx);
            for i in 0..top.r {
                s.a[i * na..(i + 1) * na].copy_from_slice(&top.a[i * na..(i + 1) * na]);
                rr.a[i * nx..(i + 1) * nx].copy_from_slice(&rtop.a[i * nx..(i + 1) * nx]);
            }
            for i in 0..bot.r {
                let ii = top.r + i;
                s.a[ii * na..(ii + 1) * na].copy_from_slice(&bot.a[i * na..(i + 1) * na]);
                rr.a[ii * nx..(ii + 1) * nx].copy_from_slice(&rbot.a[i * nx..(i + 1) * nx]);
            }
            let k = solve(&s, &rr).ok_or_else(|| tr!("开关组合 [{}] 下方程奇异（高阶指数或节点悬空）", "equations are singular for switch state [{}] (high-index problem or floating node)", self.describe_bits(bits)))?;
            // 进入这个开关组合时把状态投影到约束面上（按 E 加权最小改动 = 磁链 / 电荷守恒）：
            // x ← x − E⁻¹C_xᵀ (C_x E⁻¹ C_xᵀ)⁻¹ C [x;1]
            let mut ginv_ct = g.transpose(); // E⁻ᵀ C_xᵀ = E⁻¹ C_xᵀ（E 对称）
            // 饱和电感的约束系数是 1/s（i = ψ/s），电压冲量仍按 1 进磁链：乘回 s
            for s in &self.sats {
                let (_, k) = s.seg(bits);
                if k > 0 {
                    for j in 0..ginv_ct.c {
                        ginv_ct.set(s.x, j, ginv_ct.at(s.x, j) * s.knees[k - 1].2);
                    }
                }
            }
            // 受控源让方程不对称：约束里出现的控制量不会跟着跳。冲量只从代数量的零空间方向进来
            if !self.deps.is_empty() {
                let (_, nr) = left_null(&maa.transpose());
                ginv_ct = solve(&edd, &mda.matmul_clean(&nr.transpose())).ok_or_else(|| tr!("E_dd 奇异", "E_dd is singular"))?;
            }
            let mmat = cx.matmul(&ginv_ct);
            let lam = solve(&mmat, &c).ok_or_else(|| tr!("约束投影奇异", "constraint projection is singular"))?; // k × (nd+1)
            let corr = ginv_ct.matmul(&lam); // nd × (nd+nu)
            let mut p = DMat::eye(nx);
            for i in 0..nd {
                for j in 0..nx {
                    p.add(i, j, -corr.at(i, j));
                }
            }
            cons = Some((c, p));
            k
        };
        // F = [M_dd | b_d] − M_da K
        let mut f = fd;
        let corr = mda.matmul(&k);
        for i in 0..f.a.len() {
            f.a[i] -= corr.a[i];
        }
        let ad = solve(&edd, &f).ok_or_else(|| tr!("E_dd 奇异", "E_dd is singular"))?;
        let mut aa = DMat::zeros(nx, nx);
        for i in 0..nd {
            for j in 0..nx {
                aa.set(i, j, ad.at(i, j));
            }
        }
        for i in 0..nu {
            for j in 0..nu {
                aa.set(nd + i, nd + j, om.at(i, j));
            }
        }
        // y（变换坐标）= Y [x;u]，z = T y
        let mut y = DMat::zeros(n, nx);
        for (kk, &dk) in d.iter().enumerate() {
            y.set(dk, kk, 1.0);
        }
        for (kk, &ak) in a.iter().enumerate() {
            for j in 0..nx {
                y.set(ak, j, -k.at(kk, j));
            }
        }
        // 第二步：约束电流。M_rc·y_c = E_r·(dy/dt) − M_r·y（y 里约束电流那几行此时还是 0）− b_r。
        // dy/dt = Y·A 含代数坐标的导数：交流源两端的电容（电压跟着源走）充电电流就在这里。
        if !self.c_idx.is_empty() {
            let r2 = &self.rows2;
            let alln: Vec<usize> = (0..n).collect();
            let mut rhs2 = e.sub(r2, &alln).matmul(&y.matmul(&aa));
            let my = mt.sub(r2, &alln).matmul(&y);
            for i in 0..r2.len() {
                for j in 0..nx {
                    rhs2.add(i, j, -my.at(i, j));
                }
                for u in 0..nu {
                    rhs2.add(i, nd + u, -bt.at(r2[i], u));
                }
            }
            let yc = solve(&mt.sub(r2, &self.c_idx), &rhs2).ok_or_else(|| tr!("约束电流方程奇异（电压源短路？）", "constraint current equations are singular (shorted voltage source?)"))?;
            for (kk, &ck) in self.c_idx.iter().enumerate() {
                for j in 0..nx {
                    y.set(ck, j, yc.at(kk, j));
                }
            }
        }
        let z = self.t.matmul(&y);
        let zdot = z.matmul(&aa);
        let mut p = DMat::zeros(self.probes.len(), nx);
        for (pi, pr) in self.probes.iter().enumerate() {
            for &(c, s) in &pr.z {
                for j in 0..nx {
                    p.add(pi, j, s * z.at(c, j));
                }
            }
            for &(c, s) in &pr.zdot {
                for j in 0..nx {
                    p.add(pi, j, s * zdot.at(c, j));
                }
            }
            for &(k, c, s) in &pr.zc {
                for j in 0..nx {
                    p.add(pi, j, s * segc[k] * zdot.at(c, j));
                }
            }
            p.add(pi, nd, pr.one);
        }
        Ok(ModeSys { a: aa, z, p, cons })
    }

    /// 状态向量里哪几个是电感电流（其余是节点电压的组合和电源）
    pub fn inductor_states(&self) -> impl Iterator<Item = usize> + '_ {
        let nn = self.nodes.len() - 1; // 不含地
        self.d_idx.iter().enumerate().filter(move |(_, &d)| d >= nn).map(|(k, _)| k)
    }

    pub fn describe_bits(&self, bits: Bits) -> String {
        let mut on: Vec<String> = self.switches.iter().enumerate().filter(|(i, _)| bits >> i & 1 == 1).map(|(_, s)| s.name.clone()).collect();
        for s in &self.sats {
            let (sign, k) = s.seg(bits);
            if k > 0 {
                on.push(format!("{}:sat{}{k}", s.name, if sign > 0.0 { '+' } else { '-' }));
            }
        }
        for d in &self.deps {
            if let Some(l) = d.lim.iter().find(|l| bits >> l.2 & 1 == 1) {
                let nm = self.probes.iter().find(|p| p.z == [(d.br, 1.0)]).map_or("?", |p| p.name.as_str());
                on.push(format!("{}:{}", nm.trim_start_matches("i(").trim_end_matches(')'), if l.0 > 0.0 { "max" } else { "min" }));
            }
        }
        // 段号（只有一段的不写）
        on.extend(self.nlcaps.iter().filter(|nc| nc.nseg() > 1).map(|nc| format!("{}#{}", nc.name, nc.seg_in(bits))));
        on.join(",")
    }

    /// 状态 x 下电感 el 的储能；不饱和的按它的电流 i 算
    pub fn inductor_energy(&self, el: &Elem, i: f64, x: &[f64]) -> f64 {
        self.sats.iter().find(|s| s.name == el.name).map_or(0.5 * el.v * i * i, |s| s.energy(x))
    }

    pub fn probe_index(&self, name: &str) -> Option<usize> {
        self.probes.iter().position(|p| p.name == name)
    }
}

/// 线性组合表达式：项之间 + / −，每项 [系数*]探针名，探针名可以是 v(a,b)。
fn parse_expr(ex: &str, probes: &[Probe]) -> Result<Probe, String> {
    let mut out = Probe { name: String::new(), z: vec![], zdot: vec![], one: 0.0, zc: vec![] };
    let mut terms: Vec<(f64, String)> = vec![];
    let mut depth = 0;
    let mut cur = String::new();
    let mut sign = 1.0;
    for ch in ex.chars() {
        match ch {
            '(' => { depth += 1; cur.push(ch); }
            ')' => { depth -= 1; cur.push(ch); }
            '+' | '-' if depth == 0 && !cur.trim().is_empty() && !cur.trim_end().ends_with(['e', 'E', '*']) => {
                terms.push((sign, cur.trim().to_string()));
                cur.clear();
                sign = if ch == '-' { -1.0 } else { 1.0 };
            }
            '-' if depth == 0 && cur.trim().is_empty() => sign = -sign,
            '+' if depth == 0 && cur.trim().is_empty() => {}
            _ => cur.push(ch),
        }
    }
    if !cur.trim().is_empty() {
        terms.push((sign, cur.trim().to_string()));
    }
    for (s, t) in terms {
        let (coef, name) = match t.split_once('*') {
            Some((c, n)) => (parse_num(c)?, n.trim().to_string()),
            None => (1.0, t),
        };
        let c = s * coef;
        let mut add = |p: &Probe, k: f64| {
            out.z.extend(p.z.iter().map(|&(i, v)| (i, v * k)));
            out.zdot.extend(p.zdot.iter().map(|&(i, v)| (i, v * k)));
            out.zc.extend(p.zc.iter().map(|&(j, i, v)| (j, i, v * k)));
            out.one += p.one * k;
        };
        if let Some(inner) = name.strip_prefix("v(").and_then(|s| s.strip_suffix(')')).filter(|s| s.contains(',')) {
            let (a, b) = inner.split_once(',').unwrap();
            for (nm, k) in [(a.trim(), c), (b.trim(), -c)] {
                if is_gnd(nm) { continue; }
                let p = probes.iter().find(|p| p.name == format!("v({nm})")).ok_or_else(|| tr!("没有节点 {nm}", "no node {nm}"))?;
                add(p, k);
            }
        } else if let Ok(v) = parse_num(&name) {
            out.one += c * v;
        } else {
            let p = probes.iter().find(|p| p.name == name).ok_or_else(|| tr!("没有探针 {name}", "no probe {name}"))?;
            add(p, c);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_lookup() {
        let c = Circuit::parse("V V1 a 0 10\nR R1 a 0 1k\n").unwrap();
        assert!(c.probe_index("v(a)").is_some() && c.probe_index("nope").is_none());
    }

    /// 图上的正弦源标注：有直流偏置才写偏置
    #[test]
    fn sine_source_label() {
        let t = |v: &str| Circuit::parse(&format!("V V1 a 0 {v} amp=5 f=50
R R1 a 0 1k
")).unwrap().parts[0].text.clone();
        assert_eq!([t("0"), t("12"), t("-2.5")], ["~5V 50Hz", "~5V 50Hz +12V", "~5V 50Hz -2.5V"]);
    }

    #[test]
    fn rc_decay() {
        // V 10 V → R 1k → C 1u：电容电压 10(1−e^{−t/1ms})
        let c = Circuit::parse("V V1 a 0 10\nR R1 a b 1k\nC C1 b 0 1u\n").unwrap();
        assert_eq!(c.nd, 1);
        let ms = c.mode(0).unwrap();
        let e = crate::dmat::expm(&ms.a, 1e-3);
        let x = e.matvec(&c.x0);
        let vb = ms.p.row_dot(c.probes.iter().position(|p| p.name == "v(b)").unwrap(), &x);
        assert!((vb - 10.0 * (1.0 - (-1f64).exp())).abs() < 1e-10, "vb={vb}");
    }

    #[test]
    fn cap_loop_two_coss() {
        // 两颗电容串在电压源上（电容环）：节点 sw 的状态 = 两电容并联对 sw 充电
        let c = Circuit::parse("V V1 vin 0 400\nC C1 vin sw 200p\nC C2 sw 0 200p\nR R1 sw 0 1k\n").unwrap();
        assert_eq!(c.nd, 1);
        let ms = c.mode(0).unwrap();
        // dv/dt = (−v/R)/(2C) → τ = R·2C = 400 ns
        assert!((ms.a.at(0, 0) + 1.0 / 400e-9).abs() < 1e-6 / 400e-9, "a={}", ms.a.at(0, 0));
    }

    #[test]
    fn inductor_cutset_series() {
        // 两电感串联、中间节点无电容（电感割集，指数 2）：等效 L1+L2，τ = 4 mH / 1 Ω
        let c = Circuit::parse("V V1 a 0 10\nR R1 a b 1\nL L1 b m 1m\nL L2 m 0 3m\n").unwrap();
        let ms = c.mode(0).unwrap();
        assert!(ms.cons.is_some());
        let x = crate::dmat::expm(&ms.a, 4e-3).matvec(&c.x0);
        let p = |n: &str| ms.p.row_dot(c.probes.iter().position(|p| p.name == n).unwrap(), &x);
        let ex = 10.0 * (1.0 - (-1f64).exp());
        assert!((p("i(L1)") - ex).abs() < 1e-9 && (p("i(L2)") - ex).abs() < 1e-9, "{} {}", p("i(L1)"), p("i(L2)"));
        // 中间节点电压 = 10·e^{-1}·3/4
        assert!((p("v(m)") - 7.5 * (-1f64).exp()).abs() < 1e-9, "vm={}", p("v(m)"));
    }

    #[test]
    fn transformer_ratio() {
        // 10 V → 变压器 2:1 → 负载 1 Ω：副边 5 V，原边电流 2.5 A
        let c = Circuit::parse("V V1 a 0 10\nK T 2:1 a 0 s 0\nR RL s 0 1\n").unwrap();
        let ms = c.mode(0).unwrap();
        let x = c.x0.clone();
        let p = |n: &str| ms.p.row_dot(c.probes.iter().position(|p| p.name == n).unwrap(), &x);
        assert!((p("v(s)") - 5.0).abs() < 1e-12);
        assert!((p("i(V1)") - 2.5).abs() < 1e-12);
    }

    // ---- GATE 时刻表 ----

    /// 跑到各时刻，读门极 G 的状态
    fn gate_states(net: &str, ts: &[f64]) -> Vec<bool> {
        let c = Circuit::parse(net).unwrap();
        let mut s = crate::sim::Sim::new(&c, 1e-6).unwrap();
        let mut out = vec![s.s.gate_on[0]];
        for &t in ts {
            s.run_until(t).unwrap();
            out.push(s.s.gate_on[0]);
        }
        out
    }
    const GNET: &str = "V V1 a 0 1\nS S1 a b gate=G ron=1\nR R1 b 0 1\n";

    #[test]
    fn gate_full_duty_stays_on() {
        // off = period（on = 0）：100 % 占空比，常开（修前第一个周期后永远关断）
        let st = gate_states(&format!("{GNET}GATE G period=10u on=0 off=10u\n"), &[5e-6, 25e-6, 50e-6]);
        assert_eq!(st, vec![true; 4]);
    }

    #[test]
    fn gate_on_eq_off_stays_off() {
        // on == off：0 % 占空比，常关（修前 t=0 判成开、第一个 off 边沿后才关）
        let st = gate_states(&format!("{GNET}GATE G period=10u on=3u off=3u\n"), &[1e-6, 4e-6, 25e-6]);
        assert_eq!(st, vec![false; 4]);
    }

    #[test]
    fn gate_wrap_initial_state_matches_schedule() {
        // on > off：跨周期导通；t=0 在导通段里，初始状态和刻度时刻表一致
        let st = gate_states(&format!("{GNET}GATE G period=10u on=6u off=2u\n"), &[1e-6, 3e-6, 7e-6, 13e-6]);
        assert_eq!(st, vec![true, true, false, true, false]);
        // on = period 等同 on = 0
        let st = gate_states(&format!("{GNET}GATE G period=10u on=10u off=4u\n"), &[1e-6, 5e-6, 11e-6]);
        assert_eq!(st, vec![true, true, false, true]);
    }

    #[test]
    fn gate_bad_params_rejected() {
        for (g, want) in [
            ("period=0 on=0 off=5u", "period"),
            ("period=-10u on=0 off=5u", "period"),
            ("period=10u on=12u off=5u", "on"),
            ("period=10u on=0 off=-1u", "off"),
        ] {
            let e = Circuit::parse(&format!("{GNET}GATE G {g}\n")).err().unwrap_or_else(|| panic!("{g} 应报错"));
            assert!(e.contains("line 4") && e.contains("G") && e.contains(want), "{g}: {e}");
        }
    }

    // ---- 拒绝错误输入 ----

    fn perr(net: &str) -> String {
        Circuit::parse(net).err().unwrap_or_else(|| panic!("应报错：{net}"))
    }

    #[test]
    fn unknown_key_rejected() {
        let e = perr(&format!("{GNET}S S2 a b gate=G rds=5\nGATE G period=10u on=0 off=5u\n"));
        assert!(e.contains("line 4") && e.contains("S2") && e.contains("rds") && e.contains("ron"), "{e}");
        // 等号两边有空格：拆成三个 token，不能静默丢掉
        let e = perr(&format!("{GNET}M Q1 a b gate=G ron = 0.16\nGATE G period=10u on=0 off=5u\n"));
        assert!(e.contains("line 4") && e.contains("Q1"), "{e}");
        // 多余的值
        let e = perr("V V1 a 0 1\nR R1 a 0 1k 2k\n");
        assert!(e.contains("line 2") && e.contains("R1"), "{e}");
        // 不适用的键：电阻没有 ic，电压源没有 ic
        assert!(perr("V V1 a 0 1\nR R1 a 0 1k ic=1\n").contains("ic"));
        assert!(perr("V V1 a 0 1 ic=3\nR R1 a 0 1k\n").contains("line 1"));
        // GATE 拼错键名
        let e = perr(&format!("{GNET}GATE G period=10u on=0 of=5u\n"));
        assert!(e.contains("line 4") && e.contains("of"), "{e}");
    }

    #[test]
    fn duplicate_names_rejected() {
        let e = perr("V V1 a 0 1\nR R1 a 0 1\nR R1 a 0 100\n");
        assert!(e.contains("R1") && e.contains("line 3") && e.contains("line 2"), "{e}");
        let e = perr(&format!("{GNET}GATE G period=10u on=0 off=5u\nGATE G period=10u on=1u off=5u\n"));
        assert!(e.contains("line 5") && e.contains("G"), "{e}");
        let e = perr("V V1 a 0 1\nR R1 a 0 1\n.probe v(a) = i(R1)\n");
        assert!(e.contains("line 3") && e.contains("v(a)"), "{e}");
        let e = perr("V V1 a 0 1\nR R1 a 0 1\n.probe x = i(R1)\n.probe x = i(V1)\n");
        assert!(e.contains("line 4") && e.contains("x"), "{e}");
    }

    #[test]
    fn cossv_parse() {
        let g = "V V1 a 0 400
GATE G period=10u on=0 off=5u
";
        let c = Circuit::parse(&format!("{g}M Q1 a b gate=G ron=1 cossv=0:1n,10:100p,400:20p
R R1 b 0 1
")).unwrap();
        let nc = &c.nlcaps[0];
        assert!(nc.nseg() > 10 && nc.shift == c.switches.len() as u32 && nc.width > 0);
        assert!(c.probe_index("i(Q1.coss)").is_some());
        for k in [0, nc.nseg() / 2, nc.nseg() - 1] {
            c.mode(nc.with_seg(0, k)).unwrap();
        }
        for (bad, want) in [("coss=1n cossv=0:1n", "not both"), ("cossv=0:1n,0:2n", "increase"), ("cossv=0:1n,5:-2n", "positive")] {
            let e = perr(&format!("{g}M Q1 a b gate=G {bad}
"));
            assert!(e.contains("line 3") && e.contains("Q1") && e.contains(want), "{e}");
        }
    }

    #[test]
    fn zero_resistance_rejected() {
        let e = perr("V V1 a 0 1\nR R1 a b 0\nR R2 b 0 1\n");
        assert!(e.contains("line 2") && e.contains("R1"), "{e}");
    }

    #[test]
    fn ground_name_case_insensitive() {
        // GND / Gnd / gnd / 0 都是地
        let c = Circuit::parse("V V1 a GND 10\nR R1 a b 1k\nC C1 b Gnd 1u\nR R2 b gnd 1k\n").unwrap();
        assert_eq!(c.nodes, vec!["0", "a", "b"]);
        assert!(c.probe_index("v(GND)").is_none());
        let p = parse_expr("v(b,GND)", &c.probes).unwrap();
        assert_eq!(p.z.len(), 1);
    }

    #[test]
    fn floating_cap_ic_rejected() {
        let e = perr("V V1 a 0 1\nR R1 a b 1k\nC C1 b c 1u ic=5\nR R2 c 0 1k\n");
        assert!(e.contains("line 3") && e.contains("C1"), "{e}");
        // 单端接地照常
        let c = Circuit::parse("V V1 a 0 1\nR R1 a b 1k\nC C1 0 b 1u ic=5\n").unwrap();
        assert!((c.x0[0] + 5.0).abs() < 1e-12 || (c.x0[0] - 5.0).abs() < 1e-12);
    }

    /// 开关数正好到上限能用、每一位都分得开；多一个就报错（以前超过 64 个会悄悄算错）
    #[test]
    fn switch_count_limit() {
        let net = |n: usize| {
            let s: String = (0..n).map(|k| format!("S S{k} a b{k} gate=G ron=1\nR R{k} b{k} 0 {}\n", k + 1)).collect();
            format!("V V1 a 0 1\nGATE G period=1u on=0 off=0.5u\n{s}")
        };
        let c = Circuit::parse(&net(MAX_BITS)).unwrap();
        for k in [0, 63, 64, 65, MAX_BITS - 1] {
            assert_eq!(c.describe_bits(1 << k), format!("S{k}"));
            let ms = c.mode(1 << k).unwrap();
            for j in [0, 63, 64, 65, MAX_BITS - 1] {
                let i = ms.p.row_dot(c.probe_index(&format!("i(R{j})")).unwrap(), &c.x0);
                let want = if j == k { 1.0 / (k as f64 + 2.0) } else { 0.0 };
                assert!((i - want).abs() < 1e-12, "{k} {j} {i} {want}");
            }
        }
        let e = perr(&net(MAX_BITS + 1));
        assert!(e.contains("129 switches"), "{e}");
    }

    #[test]
    fn note_on_floating_cap_without_ic() {
        let notes = |n: &str| Circuit::parse(n).unwrap().notes;
        let src = "V V1 x 0 10\nC C1 x y 1u\nR R1 y 0 1k\n";
        let n = notes(src);
        assert!(n.len() == 1 && n[0].contains("C1") && n[0].contains("10 V") && n[0].contains("v(y)=0"), "{n:?}");
        // 写明了就不提：接电源的那端由电源定
        assert!(notes(&format!("{src}.ic v(y)=5\n")).is_empty());
        assert!(notes(&format!("{src}.ic v(y)=0\n")).is_empty());
        // 只写了一端
        let two = "R R0 a 0 1k\nR R1 b 0 1k\nC C1 a b 1u\n";
        let n = notes(&format!("{two}.ic v(b)=100\n"));
        assert!(n.len() == 1 && n[0].contains("-100 V") && n[0].contains("v(a)=0"), "{n:?}");
        // 从 0 V 开始的、一端接地的、MOSFET 的 Coss：不提
        assert!(notes(two).is_empty());
        assert!(notes("V V1 x 0 10\nR R1 x y 1k\nC C1 y 0 1u\n").is_empty());
        assert!(notes("V V1 x 0 10\nM Q1 x y gate=G ron=1m coss=100p\nR R1 y 0 1k\nGATE G period=1u on=0 off=0.5u\n").is_empty());
    }

    /// 变压器把写明初值的节点和没写的连在一起：写明的不动，接电容的没写节点留在 0 V，没接电容的去满足匝比
    #[test]
    fn written_initial_values_win_over_unwritten_nodes() {
        let start = |net: &str| {
            let c = Circuit::parse(net).unwrap();
            let mut s = crate::sim::Sim::new(&c, 1e-6).unwrap();
            let v: Vec<f64> = ["a", "b", "x"].iter().map(|n| s.probe_val(c.probe_index(&format!("v({n})")).unwrap())).collect();
            (v, c.notes)
        };
        // x 没有电容：a = 28 V 时 x − b = 14 V，b 有电容、没写，留在 0
        let (v, n) = start("C Ca a 0 5u ic=28\nR Ra a 0 1k\nK T 2:1 a 0 x b\nC Cb b 0 20u\nR Rb x 0 1meg\n");
        assert!((v[0] - 28.0).abs() < 1e-9 && v[1].abs() < 1e-9 && (v[2] - 14.0).abs() < 1e-9, "{v:?}");
        assert!(n.is_empty(), "{n:?}");
        // x 也有电容：两个没写的节点最少地离开 0，a 照写的来
        let (v, _) = start("C Ca a 0 5u ic=28\nR Ra a 0 1k\nK T 2:1 a 0 x b\nC Cb b 0 20u\nC Cx x 0 1u\n");
        assert!((v[0] - 28.0).abs() < 1e-9 && (v[2] - v[1] - 14.0).abs() < 1e-9, "{v:?}");
        // 三个都写了、互相矛盾：折中并提示
        let (v, n) = start("C Ca a 0 5u ic=28\nR Ra a 0 1k\nK T 2:1 a 0 x b\nC Cb b 0 20u ic=0\nC Cx x 0 1u ic=0\n");
        assert!((v[2] - v[1] - 0.5 * v[0]).abs() < 1e-9, "{v:?}");
        assert!(n.iter().any(|s| s.contains("v(a)") && s.contains("28")), "{n:?}");
    }

    #[test]
    fn ic_carries_across_floating_source() {
        // 电源串电容，只写电容 ic=：电容保持写明的值，相线 = 电容电压 + 电源在 t = 0 的电压；两只源串联也一路推过去
        let net = "V VB b m 1 amp=100 f=50 ph=-120\nV V2 m x 5\nC Cs x 0 1u ic=3\nC Cb b 0 1n\nR R1 b 0 1k\n";
        let c = Circuit::parse(net).unwrap();
        let ms = c.mode(0).unwrap();
        let v = |n: &str| ms.p.row_dot(c.probe_index(n).unwrap(), &c.x0);
        let vb = 3.0 + 5.0 + 1.0 + 100.0 * (-120f64).to_radians().sin();
        assert!((v("v(x)") - 3.0).abs() < 1e-9, "{}", v("v(x)"));
        assert!((v("v(m)") - 8.0).abs() < 1e-9 && (v("v(b)") - vb).abs() < 1e-9);
    }

    #[test]
    fn ic_only_node_voltage_and_inductor_current() {
        let base = "V V1 a 0 10\nR R1 a b 1\nL L1 b m 1m\nL L2 m 0 3m\nR R2 m 0 5\n.probe ip = i(L1) - i(L2)\n.probe x = 2*i(L1)\n";
        // i(电感) 照常
        let c = Circuit::parse(&format!("{base}.ic i(L1)=3\n")).unwrap();
        let ms = c.mode(0).unwrap();
        let v = |n: &str| ms.p.row_dot(c.probe_index(n).unwrap(), &c.x0);
        assert!((v("i(L1)") - 3.0).abs() < 1e-12 && v("i(L2)").abs() < 1e-12);
        // 命名探针、非电感电流：报错，不再静默只取第一项
        for k in ["ip", "x", "i(R1)", "i(V1)"] {
            let e = perr(&format!("{base}.ic {k}=3\n"));
            assert!(e.contains("line 8") && e.contains(k), "{k}: {e}");
        }
    }
}
