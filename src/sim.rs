// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 事件驱动的分段精确仿真（网表电路）。
//!
//! 每段线性：x(t+h) = e^{A h} x(t)。子步长不超过 hmax（只为了不漏掉二极管 / 过零事件，不影响精度）。
//!
//! 时间是整数刻度（TICK = 2⁻⁵⁰ s ≈ 0.89 fs，i64 能表示 8000 s）：
//! - 每个开关组合按需缓存 T[k] = e^{A·TICK·2^k}（每个都直接算 expm，不靠平方，慢模态不丢精度）；
//!   走 n 个刻度 = 按 n 的二进制位连乘 T[k]，每位一次矩阵乘向量，不再为每个新步长算一次矩阵指数。
//!   最常用的步长（hmax 子步）另缓存整块 e^{A h}，一次乘法。
//! - 求根：在 [0, n] 上按位二分（从高位到低位试走 2^k 个刻度），分辨率 1 个刻度；
//!   关断事件的状态再在最后 1 个刻度里线性插值到电流 = 0（开通事件停在越界一侧，见 root()）。
//! - watch 过零阈值按舍入量级取（结构上为 0 的量不会每步都算过零）。
//! - 门极边沿也换成刻度，周期严格整数，长仿真没有浮点漂移。
//!
//! 事件：
//! - 门极边沿：时刻已知，直接走到；
//! - 二极管导通 / 关断、`.watch` 量过零：子步末端变号就在精确解上求根；
//! - 随电压变化的电容（cossv=）越过段边界：同二极管，在精确解上求根，过界后换段（见 sim/nlc.rs）。
//! 每次开关状态变化后跑一致性检查（settle），直到所有二极管的状态和电压电流自洽。

use crate::circuit::{Bits, Circuit, Ctl, ModeSys};
use crate::dmat::{eigvals, expm, expm_low, solve, DMat, Op};
use std::collections::HashMap;

mod checks;
mod energy;
mod line;
mod nlc;
pub use checks::{t_max, ticks_checked, PssResult, MAX_TICKS};
use checks::{pss_floor, PssMonitor, PssStep};
pub use energy::EnergyReport;

/// 开关组合（位图）/ 刻度做键的哈希：乘一个奇常数就够散，比默认 SipHash 快一个量级
/// （热路径上每个判据都要按开关组合查一次模式表）
#[derive(Default, Clone, Copy)]
pub struct BitsHasher(u64);

impl std::hash::Hasher for BitsHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(8) ^ b as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        }
    }
    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0 ^ x).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
    fn write_u128(&mut self, x: u128) {
        self.write_u64(x as u64 ^ ((x >> 64) as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F));
    }
    fn write_i64(&mut self, x: i64) {
        self.write_u64(x as u64)
    }
}

type FastMap<K, V> = HashMap<K, V, std::hash::BuildHasherDefault<BitsHasher>>;

/// 时间刻度（s）。2 的幂：刻度 × 整数在 f64 里是精确的（t < 8 s 时）。
pub const TICK: f64 = 8.881784197001252e-16; // 2^-50
pub const LEVELS: usize = 62;

pub fn to_ticks(t: f64) -> i64 {
    (t / TICK).round() as i64
}

pub fn from_ticks(k: i64) -> f64 {
    k as f64 * TICK
}


pub struct ModeEntry {
    pub sys: ModeSys,
    /// 有节点悬空，断开的开关带着漏电 G_FLOAT 算的
    floating: bool,
    /// 这个开关组合的子步上限（刻度）：min(hmax, osc_step)，hot 缓存的就是这一步
    step: i64,
    hot: FastMap<i64, Op>,
    /// 最近一次用到时的子步序号（缓存满了先丢最久没用的）
    last: u64,
    pow: Vec<Option<Op>>,
    /// 传输线各端口送出的波和它的变化率，对 [x;u] 的行
    wave: Option<(Op, Op)>,
    /// 有传输线时 sys.a 的压缩形式
    rate: Option<Op>,
}

impl ModeEntry {
    /// 没有传输线的电路一律稠密，求和顺序不变
    fn op(&self, m: DMat) -> Op {
        if self.wave.is_some() { Op::sparse(&m) } else { Op::Dense(m) }
    }
}

#[derive(Clone, Debug)]
pub struct State {
    pub tk: i64,
    pub t: f64,
    pub x: Vec<f64>,
    pub bits: Bits,
    pub gate_on: Vec<bool>,
    pub next_edge: Vec<(i64, bool)>,
    /// 外部门极待执行的边沿（按刻度升序）
    pub ext_q: Vec<Vec<(i64, bool)>>,
    /// 每个门极上次真正翻转的刻度（比较器的消隐和斜坡从这里起算）
    pub edge_tk: Vec<i64>,
    pub last_sign: Vec<f64>,
}

/// 比较器：盯着一个探针，越过门槛就让 run_until_tk 停在那个刻度（下标放进 Sim::tripped），动作由控制器做。
/// 只在门极 `gate` 处于 `on` 这个状态时盯着，时间从它上次翻转起算；每次翻转后最多触发一次。
#[derive(Clone, Debug)]
pub struct Cmp {
    pub probe: usize,
    /// false = 高于门槛触发，true = 低于门槛触发
    pub below: bool,
    /// 门槛 = level + slope·(离门极上次翻转的秒数)
    pub level: f64,
    pub slope: f64,
    /// 门极翻转后这么多刻度内不看（消隐）
    pub blank: i64,
    pub gate: usize,
    pub on: bool,
    /// 门极上次翻转不晚于这个刻度就不看
    pub since: i64,
    /// 已经触发过（门极下次翻转时清掉）
    pub fired: bool,
}

/// 记录的一行。kind：0 子步，1 事件前，2 事件后，3 过零（ev = watch 下标）
#[derive(Clone, Debug)]
pub struct Row {
    pub t: f64,
    pub kind: u8,
    pub ev: i32,
    pub bits: Bits,
    pub gates: Bits,
    pub vals: Vec<f64>,
}

#[derive(Default, Debug, Clone)]
pub struct Stats {
    pub substeps: u64,
    pub gate_events: u64,
    pub diode_events: u64,
    pub zero_crossings: u64,
    /// 传输线上的台阶到达端口
    pub line_events: u64,
    pub root_iters: u64,
    pub expm_calls: u64,
    pub matvecs: u64,
    /// 子步内「两端在界内、中间越界」被三次 Hermite 预测到、缩步重走的次数
    pub excursions: u64,
    /// 强制换流投影次数（指数 2 组合、约束残差是物理量级、开不出二极管让路）：电容硬并联 + 电感被切断
    pub forced_commutations: u64,
    /// 其中电感储能下降的（电感电流没有续流通路、被投影强制改变 / 清零）次数、累计丢弃的电感储能（J）、首次时刻
    pub inductor_cuts: u64,
    pub inductor_cut_j: f64,
    pub inductor_cut_first: Option<f64>,
    /// 随电压变化的电容换段次数
    pub cap_events: u64,
}

#[derive(Clone, Copy, Debug)]
enum Guard {
    Sw(usize, bool),
    /// 饱和电感的拐点、受控源的限幅（在 knees、limits 里连着数的下标, 现在是不是过了它）
    K(usize, bool),
    W(usize),
    /// 比较器（门槛随时间变，判据值用 cmp_val 算）
    C(usize),
    /// 随电压变化的电容 j 越过当前段的上界（true）/ 下界（false）
    Cap(usize, bool),
}

/// 门极的刻度化时刻表（外部门极：边沿在 State::ext_q 里）
#[derive(Clone, Debug)]
struct GateTk {
    period: i64,
    on: i64,
    off: i64,
    ext: bool,
    /// 恒定门极（0 % / 100 % 占空比）：不产生边沿
    konst: Option<bool>,
}

const NO_EDGE: (i64, bool) = (i64::MAX, false);

impl GateTk {
    fn new(g: &crate::circuit::Gate) -> Result<Self, String> {
        if g.ext {
            return Ok(GateTk { period: 0, on: 0, off: 0, ext: true, konst: None });
        }
        let period = to_ticks(g.period);
        if period <= 0 {
            return Err(tr!("门极 {}：period={:e} s 不到一个时间刻度（{TICK:e} s）", "gate {}: period={:e} s is shorter than one time tick ({TICK:e} s)", g.name, g.period));
        }
        let konst = g.constant();
        let (on, off) = (to_ticks(g.on).rem_euclid(period), to_ticks(g.off).rem_euclid(period));
        if konst.is_none() && on == off {
            return Err(tr!("门极 {}：on 和 off 相差不到一个时间刻度（{TICK:e} s）；0 % 占空比请写 on == off", "gate {}: on and off differ by less than one time tick ({TICK:e} s); for 0 % duty write on == off", g.name));
        }
        Ok(GateTk { period, on, off, ext: false, konst })
    }
    /// 刻度 tk 时的门极状态（初始状态也用它，和 next_edge 的时刻表一致）
    fn state_at(&self, tk: i64) -> bool {
        if self.ext {
            return false;
        }
        if let Some(c) = self.konst {
            return c;
        }
        let ph = tk.rem_euclid(self.period);
        if self.on < self.off { ph >= self.on && ph < self.off } else { ph >= self.on || ph < self.off }
    }
    fn next_edge(&self, tk: i64) -> (i64, bool) {
        if self.ext || self.konst.is_some() {
            return NO_EDGE;
        }
        let nxt = |p: i64| {
            let k = (tk - p).div_euclid(self.period) + 1;
            // 时刻都在 MAX_TICKS 以内时不会溢出；万一溢出就当「没有下一个边沿」（i64::MAX 永远到不了），不回绕成负数
            k.checked_mul(self.period).and_then(|v| v.checked_add(p)).unwrap_or(i64::MAX)
        };
        let ton = nxt(self.on);
        let toff = nxt(self.off);
        if ton < toff { (ton, true) } else { (toff, false) }
    }
}

pub struct Sim<'c> {
    pub c: &'c Circuit,
    modes: FastMap<Bits, ModeEntry>,
    /// modes 里的矩阵大约多少字节；建过多少个（清空过的重建也算）
    cached: usize,
    built: usize,
    cache_max: usize,
    /// 走到这个子步数再查一次内存
    mem_at: u64,
    /// 各开关组合走过几次整步（多了才值得单算整步矩阵）。不跟着缓存一起丢，否则清缓存会改变舍入
    full: FastMap<Bits, u32>,
    gtk: Vec<GateTk>,
    pub s: State,
    pub hmax: f64,
    hmax_t: i64,
    pub rec: Option<Vec<Row>>,
    /// 边算边写盘（见 record_to）；None = 行都留在 rec 里
    sink: Option<crate::trace::Sink>,
    /// 写盘出的错，主循环里报
    sink_err: Option<String>,
    /// 边算边统计（`--stat`）；和 record_to 一样，要记录的那段开始前才放进来
    pub stat: Option<crate::stat::Stat>,
    /// 只记这些列（`--keep`）；None = 全部。给了它，Row::vals 就只有 keep.probes 那几个，按它的顺序
    pub keep: Option<crate::trace::Keep>,
    pub stats: Stats,
    /// 比较器，控制器随时可以换；空的时候对仿真没有任何影响
    pub cmps: Vec<Cmp>,
    /// run_until_tk 因为哪个比较器触发而提前返回；控制器处理时取走
    pub tripped: Option<usize>,
    pub trace: bool,
    post_h: i64,
    /// 上一子步终点的 (开关组合, x, 二极管判据值, 判据变化率)，下一子步起点直接用
    dcache: Option<(Bits, Vec<f64>, Vec<f64>, Vec<f64>)>,
    /// 刚在电流过零处关断、又被 settle 翻回导通的二极管和时刻。插值到电流 = 0 的状态带着舍入误差 δi，
    /// 关断后节点只剩泄放电阻 R 时，δi·R（2e-12 A × 50 kΩ = 1e-7 V）能超过关断侧容差、看成正偏。
    /// 下一次再插值又回到同一个状态，原地打转；所以紧接着的那次关断不插值，让电流真的走到负值。
    reopened: Option<(usize, i64)>,
    /// 排查用：OHMSEEK_NOEXC=1 关掉子步中间越界检查
    no_exc: bool,
    /// 「开通让路」的约束残差门槛（默认 YIELD_RESID）。复现修正前行为（LLC 稳态 vCo 偏 +616 ppm）
    /// 要同时设 OHMSEEK_YIELD_RESID=1e-9 和 OHMSEEK_EXPM_RAW=1：expm 平衡以后积分漂移已不到 1e-9，
    /// 只设前者复现不出。门槛本身由测试 yield_ignores_drift_residual 卡住。
    /// 设了环境变量就按旧语义只用这个绝对门槛（不加 YIELD_REL 相对部分）。
    yield_resid: f64,
    yield_rel: f64,
    /// 能量对账（energy_start 打开，energy_stop 取结果）
    energy: Option<energy::Energy>,
    lines: Option<line::Lines>,
}

/// 各开关组合的矩阵缓存超过这么多字节就清空重来。门极多、状态多的电路走过的组合可以有几万个，不清会把内存吃光；
/// 重算出来的矩阵一样，不影响结果
const CACHE_MAX: usize = 512 << 20;

/// 一个开关组合走过这么多次整步以后才单算整步矩阵
const HOT_AFTER: u32 = 32;

/// 边算边写时攒这么多行写一次盘
const SINK_ROWS: usize = 4096;

const POST_H0: f64 = 20e-12; // 事件后第一个记录子步

// 二极管换流判据：settle、diode_cands、excursion、root 共用 diode_tol / diode_viol 一套门槛，
// settle 接受的状态在下一子步终点不会被当成事件（以前三处门槛各不相同：候选 1e-12 A / 1e-9 V，
// settle 1e-9 A / 1e-7 V + 绝对 1e-6 A 保留带，excursion 1e-9 A / 1e-6 V——不一致时 root 起点就在界外，
// 事件落在 +1 刻度再翻回来，可能原地打转；保留带是绝对值，电流放大 ~50 倍就来回翻转报错）。
/// 导通侧电流容差下限（A）
const I_ABS: f64 = 1e-9;
/// 关断侧电压容差下限（V）
const V_ABS: f64 = 1e-7;
/// 容差的相对部分：× Σ|判据行系数 · 状态|（判据舍入量级）
const REL_TOL: f64 = 1e-11;
/// 保留带：导通二极管电流为负、但关掉会正偏时留着导通（电流正要从 0 往上长，负值是积分漂移，
/// 和电流量级成正比：LLC k=50 缩放时 D2 刚开通 −2.5e-6 A，相对 Σ|系数·状态| ≈ 96 A 是 2.6e-8）。
/// 保留只在「关掉会正偏」时生效，真关断（关掉后反偏）不受影响，所以带宽取宽些无害。
const KEEP_ABS: f64 = 1e-6;
const KEEP_REL: f64 = 1e-6;
/// excursion 关断侧（找正偏的峰）另有下限：只为不漏脉冲，比 settle 的容差宽不会造成不一致
const EXC_V_ABS: f64 = 1e-6;
const ZTOL: f64 = 1e-12; // 过零：|值| 小于它算 0
/// 指数 2 组合的约束残差超过它才「开通二极管让路」，否则直接投影。
/// LLC 两只整流管都关时（Lr、Lm 串联）积分会让 iLr−iLm 漂到几 nA（子步越大越多），
/// 旧门槛 1e-9 在死区门极事件里把这点数值残差当「电流无处可去」，提前 ~1.3 ns 开通还在反偏的 D1，
/// 稳态被 Co 慢模态放大成 iLr 0.3 %、vCo 0.06 %（scipy 独立实现、测试 llc_steady_state_independent_of_hmax）。
/// 真正需要让路的残差是物理量级（关断瞬间整安培），1e-6 A 足够分开。
/// 每条约束行再按自己的量级 Σ|c_ij·x_j| 取相对门槛 YIELD_REL（大电流电路里漂移跟着放大），取两者大的。
const YIELD_RESID: f64 = 1e-6;
const YIELD_REL: f64 = 1e-7;
/// 找换流去向时，断开的开关当成这么大的漏电导（S）：没有去处的电感电流在上面压出极高的电压，
/// 该导通的二极管就显出来了，一次要开几只也能找到
const G_SEARCH: f64 = 1e-9;
/// 有节点完全悬空（方程奇异）的开关组合，断开的开关都带这么大的漏电导（S，1 MΩ），悬空节点的电压由漏电决定
const G_FLOAT: f64 = 1e-6;

/// 子步里最快的欠阻尼模态最多转过这么多弧度。事件检测只看子步两端（值 + 导数做三次 Hermite），
/// 子步跨过好几个振荡周期时判据可以出界又回来：终点在界外时按位二分找到的不一定是第一个根，
/// 终点在界内时整段导通脉冲看不见。限到 1 rad 以内，两端 Hermite 足以描述子步内的走势
/// （见测试 root_finds_earliest_of_multiple_crossings）。
const OSC_PHASE: f64 = 1.0;
/// |Im λ| > OSC_DAMP·|Re λ| 才算欠阻尼（ζ < 0.89；更重的阻尼半个周期就衰减到 e^{−2π} 以下，不会再穿越）
const OSC_DAMP: f64 = 0.5;

/// 子步上限小于这么多刻度（约 3.6 fs）就报错
const MIN_OSC: i64 = 4;

/// 打靶来回跳时一次最多补跑这么多个周期
const MAX_REWARM: usize = 1280;

/// 开关组合的子步上限（刻度）：OSC_PHASE / 最快欠阻尼模态的 |Im λ|；没有振荡模态（或特征值不收敛）不限
fn osc_step(a: &DMat) -> i64 {
    let w = eigvals(a).map_or(0.0, |ev| {
        ev.iter().filter(|(re, im)| im.abs() > OSC_DAMP * re.abs()).map(|(_, im)| im.abs()).fold(0.0, f64::max)
    });
    if w > 0.0 && w.is_finite() { to_ticks(OSC_PHASE / w).max(1) } else { i64::MAX }
}

/// 两端值 g0、g1 和导数（×步长）m0、m1 的三次 Hermite，中间有没有高过 thr 的极值；有就返回最早那个的位置 s∈(0,1)
fn hermite_peak(g0: f64, m0: f64, g1: f64, m1: f64, thr: f64) -> Option<f64> {
    // 快速排除：Hermite 的 h00+h01 = 1（两端值的凸组合），h10、h11 绝对值 ≤ 4/27
    if g0.max(g1) + 4.0 / 27.0 * (m0.abs() + m1.abs()) <= thr {
        return None;
    }
    // p'(s) = a s² + b s + c
    let a = 6.0 * g0 + 3.0 * m0 - 6.0 * g1 + 3.0 * m1;
    let b = -6.0 * g0 - 4.0 * m0 + 6.0 * g1 - 2.0 * m1;
    let c = m0;
    let mut roots = [f64::NAN; 2];
    if a.abs() < 1e-300 {
        if b != 0.0 {
            roots[0] = -c / b;
        }
    } else {
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let q = -0.5 * (b + b.signum() * disc.sqrt());
            roots = [q / a, if q != 0.0 { c / q } else { f64::NAN }];
        }
    }
    let mut best = None;
    for s in roots {
        if !(s > 0.0 && s < 1.0) {
            continue;
        }
        let (s2, s3) = (s * s, s * s * s);
        let p = (2.0 * s3 - 3.0 * s2 + 1.0) * g0 + (s3 - 2.0 * s2 + s) * m0 + (-2.0 * s3 + 3.0 * s2) * g1 + (s3 - s2) * m1;
        if p > thr {
            best = earlier(best, Some(s));
        }
    }
    best
}

/// 一个矩阵占多少字节
fn bytes(m: &DMat) -> usize {
    m.r * m.c * std::mem::size_of::<f64>()
}

fn earlier(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (x, y) => x.or(y),
    }
}

impl<'c> Sim<'c> {
    pub fn new(c: &'c Circuit, hmax: f64) -> Result<Self, String> {
        let hmax_t = checks::hmax_ticks(hmax)?;
        checks::check_gate_times(c)?;
        let gtk: Vec<GateTk> = c.gates.iter().map(GateTk::new).collect::<Result<_, _>>()?;
        let gate_on: Vec<bool> = gtk.iter().map(|g| g.state_at(0)).collect();
        let next_edge = gtk.iter().map(|g| g.next_edge(0)).collect();
        let ext_q = vec![vec![]; gtk.len()];
        let edge_tk = vec![0; gtk.len()];
        let yield_env: Option<f64> = std::env::var("OHMSEEK_YIELD_RESID").ok().and_then(|v| v.parse().ok());
        let mut sim = Sim {
            c,
            modes: FastMap::default(),
            cached: 0,
            built: 0,
            cache_max: CACHE_MAX,
            mem_at: 0,
            full: FastMap::default(),
            gtk,
            s: State { tk: 0, t: 0.0, x: c.x0.clone(), bits: 0, gate_on, next_edge, ext_q, edge_tk, last_sign: vec![1.0; c.watch.len()] },
            hmax,
            hmax_t,
            rec: None,
            sink: None,
            sink_err: None,
            stat: None,
            keep: None,
            stats: Stats::default(),
            cmps: vec![],
            tripped: None,
            trace: std::env::var("OHMSEEK_TRACE").is_ok(),
            post_h: 0,
            dcache: None,
            reopened: None,
            no_exc: std::env::var("OHMSEEK_NOEXC").is_ok(),
            yield_resid: yield_env.unwrap_or(YIELD_RESID),
            yield_rel: if yield_env.is_some() { 0.0 } else { YIELD_REL },
            energy: None,
            lines: None,
        };
        sim.s.bits = sim.gate_bits(0);
        sim.settle()?;
        sim.reset_signs()?;
        sim.lines_init()?;
        Ok(sim)
    }

    pub fn n_modes(&self) -> usize {
        self.built
    }

    // ---- 外部控制接口（ctl.rs 的驱动循环用） ----

    pub fn gate_index(&self, name: &str) -> Option<usize> {
        self.c.gates.iter().position(|g| g.name == name)
    }

    /// 给外部门极排一个边沿（刻度 tk，不早于当前时刻；同一刻度按排程先后执行）
    pub fn schedule(&mut self, gi: usize, tk: i64, on: bool) {
        assert!(self.gtk[gi].ext, "gate {} is not external (use GATE NAME ext in the netlist)", self.c.gates[gi].name);
        let tk = tk.max(self.s.tk);
        let q = &mut self.s.ext_q[gi];
        let pos = q.partition_point(|e| e.0 <= tk);
        q.insert(pos, (tk, on));
        self.s.next_edge[gi] = q[0];
    }

    /// 撤掉外部门极在刻度 ≥ tk 的待执行边沿
    pub fn cancel_from(&mut self, gi: usize, tk: i64) {
        let q = &mut self.s.ext_q[gi];
        q.retain(|e| e.0 < tk);
        self.s.next_edge[gi] = q.first().copied().unwrap_or(NO_EDGE);
    }

    /// 外部门极下一个待执行的边沿是开通（on = true）/ 关断（false）就撤掉它，返回它的刻度
    pub fn cancel_next(&mut self, gi: usize, on: bool) -> Option<i64> {
        let q = &mut self.s.ext_q[gi];
        let tk = q.first().filter(|e| e.1 == on)?.0;
        q.remove(0);
        self.s.next_edge[gi] = q.first().copied().unwrap_or(NO_EDGE);
        Some(tk)
    }

    /// 比较器 k 从哪个刻度起看信号；None = 现在不看
    fn cmp_from(&self, k: usize) -> Option<i64> {
        let c = &self.cmps[k];
        let edge = self.s.edge_tk[c.gate];
        (!c.fired && self.s.gate_on[c.gate] == c.on && edge > c.since).then(|| edge.saturating_add(c.blank))
    }

    /// 比较器判据：> 0 = 触发
    fn cmp_val(&self, bits: Bits, k: usize, x: &[f64], tk: i64) -> f64 {
        let c = &self.cmps[k];
        let v = self.sys(bits).p.row_dot(c.probe, x) - c.level - c.slope * from_ticks(tk - self.s.edge_tk[c.gate]);
        if c.below { -v } else { v }
    }

    /// 比较器判据的变化率（d = A·x）
    fn cmp_rate(&self, bits: Bits, k: usize, d: &[f64]) -> f64 {
        let c = &self.cmps[k];
        let v = self.sys(bits).p.row_dot(c.probe, d) - c.slope;
        if c.below { -v } else { v }
    }

    /// 外部直接改了 `s`（打靶扰动状态、移植快照）之后调用：重定二极管状态和 watch 符号
    pub fn resettle(&mut self) -> Result<(), String> {
        self.dcache = None;
        self.settle()?;
        self.lines_mark();
        self.reset_signs()
    }

    /// 当前时刻探针值（下标见 Circuit::probe_index）
    pub fn probe_val(&mut self, k: usize) -> f64 {
        let bits = self.s.bits;
        self.ensure(bits).expect("the current switch state is already built");
        self.sys(bits).p.row_dot(k, &self.s.x)
    }

    fn set_tk(&mut self, tk: i64) {
        self.s.tk = tk;
        self.s.t = from_ticks(tk);
    }

    fn gate_bits(&self, bits: Bits) -> Bits {
        let mut b = bits;
        for (i, sw) in self.c.switches.iter().enumerate() {
            if let Ctl::Gate(g) = sw.ctl {
                if self.s.gate_on[g] { b |= 1 << i } else { b &= !(1 << i) }
            }
            if self.inhibited(i) {
                b &= !(1 << i);
            }
        }
        b
    }

    /// 单开关 MOSFET 的体二极管：门极开着时不参与（强制关断）
    #[inline]
    fn inhibited(&self, i: usize) -> bool {
        self.c.switches[i].inhibit.is_some_and(|g| self.s.gate_on[g])
    }

    /// 现在处于 on 状态的二极管 / 晶闸管不看自己的判据：inhibited 的；关断着、门极又没开的晶闸管（正偏也不开通）。
    /// 导通着的晶闸管和二极管完全一样，电流过零关断，不看门极。
    #[inline]
    fn blocked(&self, i: usize, on: bool) -> bool {
        self.inhibited(i) || !on && self.c.switches[i].fire.is_some_and(|g| !self.s.gate_on[g])
    }

    /// 门极关掉时还没建立起电流的晶闸管（回路里别的管子没开，电流是 0 或只有 G_FLOAT 的漏电）不算导通，跟着门极关断
    fn unlatch(&mut self) -> Result<(), String> {
        let bits = self.s.bits;
        let c = self.c;
        if !c.switches.iter().enumerate().any(|(i, sw)| bits >> i & 1 == 1 && sw.fire.is_some_and(|g| !self.s.gate_on[g])) {
            return Ok(());
        }
        self.ensure(bits)?;
        let leak = if self.modes[&bits].floating {
            c.switches.len() as f64 * G_FLOAT * self.quiet_volts(&self.sys(bits).z, &self.s.x)
        } else {
            0.0
        };
        for (i, sw) in c.switches.iter().enumerate() {
            if bits >> i & 1 == 1 && sw.fire.is_some_and(|g| !self.s.gate_on[g]) && self.sys(bits).z.row_dot(sw.br, &self.s.x) <= leak.max(self.diode_tol(bits, i, true, &self.s.x)) {
                self.s.bits &= !(1 << i);
            }
        }
        Ok(())
    }

    fn ensure(&mut self, bits: Bits) -> Result<(), String> {
        if !self.modes.contains_key(&bits) {
            // 节点悬空（例：四开关 Buck-Boost 四只管子全关，电感两头都没有接到任何地方）：带上漏电再算
            let (sys, floating) = match self.c.mode(bits) {
                Ok(s) => (s, false),
                Err(e) => (self.c.mode_leak(bits, G_FLOAT).map_err(|_| e)?, true),
            };
            // 传输线的输入是多项式，没有振荡；四重零特征值算出来带舍入，会被当成振荡，去掉再算
            let osc = if self.c.lines.is_empty() {
                osc_step(&sys.a)
            } else {
                let keep: Vec<usize> = (0..self.c.nd + self.c.wave0).collect();
                osc_step(&sys.a.sub(&keep, &keep))
            };
            if osc < MIN_OSC {
                // 不停下的话每步只走一两个刻度，看起来像挂住
                return Err(tr!("开关组合 [{}] 下的振荡快到时间刻度分不开（{:.1e} s 转过 1 rad）：检查有没有特别小的电感或电容", "switch state [{}] oscillates faster than the time resolution (1 rad in {:.1e} s): check for an extremely small inductor or capacitor", self.c.describe_bits(bits), from_ticks(osc)));
            }
            let step = self.hmax_t.min(osc);
            if self.trace && step < self.hmax_t {
                eprintln!("{}", tr!("[mode] [{}] 欠阻尼振荡限步 {:.3e} s（hmax {:.3e} s）", "[mode] [{}] step limited to {:.3e} s by an underdamped oscillation (hmax {:.3e} s)", self.c.describe_bits(bits), from_ticks(step), self.hmax));
            }
            let cons = sys.cons.as_ref().map_or(0, |(c, p)| bytes(c) + bytes(p));
            self.cached += bytes(&sys.a) + bytes(&sys.z) + bytes(&sys.p) + cons;
            self.built += 1;
            let wave = self.wave_rows(&sys.z, &sys.a);
            let rate = wave.is_some().then(|| Op::sparse(&sys.a));
            self.modes.insert(bits, ModeEntry { sys, floating, step, hot: FastMap::default(), last: self.stats.substeps, pow: vec![None; LEVELS], wave, rate });
        }
        Ok(())
    }

    /// 缓存满了：先丢最久没用的组合的指数矩阵（占绝大部分），方程本身留着；方程自己就占到一半时才全清
    fn evict(&mut self) {
        let size = |m: &ModeEntry| m.pow.iter().flatten().chain(m.hot.values()).map(|e| e.bytes()).sum::<usize>();
        let mut old: Vec<(u64, Bits, usize)> = self.modes.iter().map(|(&b, m)| (m.last, b, size(m))).filter(|v| v.2 > 0).collect();
        let base = self.cached.saturating_sub(old.iter().map(|v| v.2).sum());
        if base > self.cache_max / 2 {
            self.modes.clear();
            self.cached = 0;
            return;
        }
        old.sort_unstable();
        for (_, b, n) in old {
            if self.cached <= self.cache_max / 4 * 3 {
                break;
            }
            let m = self.modes.get_mut(&b).unwrap();
            m.pow.fill(None);
            m.hot.clear();
            self.cached -= n;
        }
    }

    pub fn sys(&self, bits: Bits) -> &ModeSys {
        &self.modes[&bits].sys
    }

    /// e^{A·TICK·2^k}（按需算、缓存）
    fn pow_mat(&mut self, bits: Bits, k: usize) -> &Op {
        let me = self.modes.get_mut(&bits).unwrap();
        if me.pow[k].is_none() {
            if me.wave.is_some() {
                self.stats.expm_calls += 1;
                let e = me.op(expm(&me.sys.a, TICK * (1u64 << k) as f64));
                self.cached += e.bytes();
                me.pow[k] = Some(e);
            } else {
                if me.pow[0].is_none() {
                    self.stats.expm_calls += 1;
                    let mut low = expm_low(&me.sys.a, TICK, k.max(63 - me.step.leading_zeros() as usize));
                    if low.is_empty() {
                        low.push(expm(&me.sys.a, TICK));
                    }
                    for (q, e) in low.into_iter().enumerate() {
                        self.cached += bytes(&e);
                        me.pow[q] = Some(Op::Dense(e));
                    }
                }
                let have = (0..=k).rev().find(|&q| me.pow[q].is_some()).unwrap();
                for q in have..k {
                    let Some(Op::Dense(e)) = &me.pow[q] else { unreachable!() };
                    let e = e.matmul(e);
                    self.cached += bytes(&e);
                    me.pow[q + 1] = Some(Op::Dense(e));
                }
            }
        }
        me.pow[k].as_ref().unwrap()
    }

    /// d[x;u]/dt
    fn rate(&self, bits: Bits, x: &[f64]) -> Vec<f64> {
        let me = &self.modes[&bits];
        me.rate.as_ref().map_or_else(|| me.sys.a.matvec(x), |a| a.matvec(x))
    }

    /// 走 n 个刻度：hmax 子步用整块缓存，其余按二进制位连乘
    fn advance(&mut self, bits: Bits, n: i64, x: &[f64]) -> Vec<f64> {
        let me = self.modes.get_mut(&bits).unwrap();
        // 开关组合多的电路，大多数组合只走几个整步：先用二进制位连乘，走多了才算整步矩阵（一次抵上百次矩阵乘向量）
        let whole = n == me.step && (me.wave.is_some() || {
            let c = self.full.entry(bits).or_insert(0);
            *c = c.saturating_add(1);
            *c > HOT_AFTER
        });
        if whole {
            if !me.hot.contains_key(&n) {
                self.stats.expm_calls += 1;
                let e = me.op(expm(&me.sys.a, from_ticks(n)));
                self.cached += e.bytes();
                me.hot.insert(n, e);
            }
            self.stats.matvecs += 1;
            return self.modes[&bits].hot[&n].matvec(x);
        }
        let mut y = x.to_vec();
        let mut m = n as u64;
        let mut k = 0;
        while m != 0 {
            if m & 1 == 1 {
                y = self.pow_mat(bits, k).matvec(&y);
                self.stats.matvecs += 1;
            }
            m >>= 1;
            k += 1;
        }
        y
    }

    /// 各二极管判据值 g 和变化率 dg/dt（非二极管位置填 0）：判据是 x 的仿射函数，变化率 = 判据行 · (A·x)。
    /// 最后每颗随电压变化的电容两格（见 nlc.rs cap_rates）
    fn guard_rates(&self, bits: Bits, x: &[f64], d: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let sys = self.sys(bits);
        let ns = self.c.switches.len();
        let nk = self.c.knees.len();
        let nl = self.c.limits.len();
        let (mut g, mut m) = (vec![0.0; ns + nk + nl], vec![0.0; ns + nk + nl]);
        self.cap_rates(bits, x, d, &mut g, &mut m);
        for j in 0..nl {
            (g[ns + nk + j], m[ns + nk + j], _) = self.limit_val(bits, j, x, d);
        }
        for (j, k) in self.c.knees.iter().enumerate() {
            g[ns + j] = self.knee_val(j, x);
            m[ns + j] = k.sign * d[k.x];
        }
        for (i, sw) in self.c.switches.iter().enumerate() {
            if !matches!(sw.ctl, Ctl::Diode) {
                continue;
            }
            if bits >> i & 1 == 1 {
                g[i] = sys.z.row_dot(sw.br, x);
                m[i] = sys.z.row_dot(sw.br, d);
            } else {
                let (mut v, mut r) = (-sw.vf, 0.0);
                if sw.a != 0 {
                    v += sys.z.row_dot(sw.a - 1, x);
                    r += sys.z.row_dot(sw.a - 1, d);
                }
                if sw.b != 0 {
                    v -= sys.z.row_dot(sw.b - 1, x);
                    r -= sys.z.row_dot(sw.b - 1, d);
                }
                g[i] = v;
                m[i] = r;
            }
        }
        (g, m)
    }

    /// 拐点 j 的判据值：> 0 = 过了
    #[inline]
    fn knee_val(&self, j: usize, x: &[f64]) -> f64 {
        let k = &self.c.knees[j];
        k.sign * x[k.x] - k.level
    }

    /// 拐点 j 现在的状态 on 和 ψ 不符
    fn knee_viol(&self, j: usize, on: bool, x: &[f64]) -> bool {
        let v = self.knee_val(j, x);
        (if on { -v } else { v }) > REL_TOL * self.c.knees[j].level
    }

    /// 限幅 j 的判据值（> 0 = 到限幅了）、变化率、容差
    fn limit_val(&self, bits: Bits, j: usize, x: &[f64], d: &[f64]) -> (f64, f64, f64) {
        let l = &self.c.limits[j];
        let dep = &self.c.deps[l.dep];
        let z = &self.sys(bits).z;
        let (mut v, mut r, mut s) = (dep.one - l.level, 0.0, l.level.abs() + dep.one.abs());
        for &(c, k) in &dep.z {
            v += k * z.row_dot(c, x);
            if !d.is_empty() {
                r += k * z.row_dot(c, d);
            }
            s += k.abs() * z.row_abs_dot(c, x);
        }
        (l.sign * v, l.sign * r, REL_TOL * s.max(1.0))
    }

    /// 越界的限幅里最严重的（按容差的倍数）
    fn worst_limit(&self, bits: Bits, x: &[f64]) -> Option<usize> {
        let n0 = self.c.switches.len() + self.c.knees.len();
        let mut worst: Option<(usize, f64)> = None;
        for j in 0..self.c.limits.len() {
            let (v, _, tol) = self.limit_val(bits, j, x, &[]);
            let q = if bits >> (n0 + j) & 1 == 1 { -v } else { v } / tol;
            if q > 1.0 && worst.map_or(true, |w| q > w.1) {
                worst = Some((j, q));
            }
        }
        worst.map(|w| w.0)
    }

    /// 按 ψ 定各饱和电感在哪一段
    fn knee_bits(&self, bits: Bits, x: &[f64]) -> Bits {
        let ns = self.c.switches.len();
        (0..self.c.knees.len()).filter(|&j| self.knee_viol(j, bits >> (ns + j) & 1 == 1, x)).fold(bits, |b, j| b ^ 1 << (ns + j))
    }

    /// 二极管判据在终点越界的（要求根的事件）：和 settle 同一个判据 diode_viol
    fn diode_cands(&mut self, bits: Bits, x1: &[f64]) -> Vec<Guard> {
        let mut cands = vec![];
        let c = self.c;
        for (i, sw) in c.switches.iter().enumerate() {
            let on = bits >> i & 1 == 1;
            if !matches!(sw.ctl, Ctl::Diode) || self.blocked(i, on) {
                continue;
            }
            if self.diode_viol(bits, i, on, x1) > 0.0 {
                cands.push(Guard::Sw(i, on));
            }
        }
        for j in 0..c.knees.len() {
            let on = bits >> (c.switches.len() + j) & 1 == 1;
            if self.knee_viol(j, on, x1) {
                cands.push(Guard::K(j, on));
            }
        }
        let n0 = c.switches.len() + c.knees.len();
        for j in 0..c.limits.len() {
            let on = bits >> (n0 + j) & 1 == 1;
            let (v, _, tol) = self.limit_val(bits, j, x1, &[]);
            if (if on { -v } else { v }) > tol {
                cands.push(Guard::K(c.knees.len() + j, on));
            }
        }
        cands
    }

    /// 二极管判据容差：导通侧电流 ≥ −tol、关断侧电压 ≤ tol 算在界内。
    /// tol = max(绝对下限, REL_TOL · Σ|判据行系数 · 状态|)：舍入跟着电流 / 电压量级走。
    fn diode_tol(&self, bits: Bits, i: usize, on: bool, x: &[f64]) -> f64 {
        let z = &self.sys(bits).z;
        let sw = &self.c.switches[i];
        if on {
            I_ABS.max(REL_TOL * z.row_abs_dot(sw.br, x))
        } else {
            let mut s = sw.vf.abs();
            if sw.a != 0 {
                s += z.row_abs_dot(sw.a - 1, x);
            }
            if sw.b != 0 {
                s += z.row_abs_dot(sw.b - 1, x);
            }
            V_ABS.max(REL_TOL * s)
        }
    }

    /// 二极管 i 在开关组合 bits、状态 x 下的越界量（0 = 自洽）。settle 翻转、diode_cands 报事件、
    /// root 起点已在界外时判界都用它，三处口径一致。
    /// 导通侧电流为负但在保留带内、且关掉后会正偏时不算越界（电流正要从 0 往上长，负值是积分漂移）。
    fn diode_viol(&mut self, bits: Bits, i: usize, on: bool, x: &[f64]) -> f64 {
        let g = self.guard_val(bits, Guard::Sw(i, on), x);
        let tol = self.diode_tol(bits, i, on, x);
        if !on {
            return if g > tol { g } else { 0.0 };
        }
        if g >= -tol {
            return 0.0;
        }
        let keep = KEEP_ABS.max(KEEP_REL * self.sys(bits).z.row_abs_dot(self.c.switches[i].br, x));
        if -g <= keep && !self.blocked(i, false) {
            let nb = bits ^ 1 << i;
            if self.ensure(nb).is_ok() && self.guard_val(nb, Guard::Sw(i, false), x) > self.diode_tol(nb, i, false, x) {
                return 0.0;
            }
        }
        -g
    }

    /// 子步 [0, h] 两端判据都在界内时，中间会不会越界（短导通脉冲：整流管 / 体二极管一开一关都落在一个子步里）。
    /// 每个二极管判据用两端值 + 导数（×h）做三次 Hermite，极值越界就返回极值位置 s∈(0,1)（取最早的）。
    /// 门槛：终点的 diode_tol（关断侧另有下限 EXC_V_ABS），且不低于两端自己的越界量
    /// （两端都被 settle / 保留带接受了，中间只有比两端更越界才算脉冲）。
    fn excursion(&self, bits: Bits, g0v: &[f64], m0v: &[f64], g1v: &[f64], m1v: &[f64], t1v: &[f64], h: f64) -> Option<f64> {
        let mut best: Option<f64> = None;
        for (i, sw) in self.c.switches.iter().enumerate() {
            let on = bits >> i & 1 == 1;
            if !matches!(sw.ctl, Ctl::Diode) || self.blocked(i, on) {
                continue;
            }
            // 只看朝越界方向走的：导通侧找谷（< −thr），关断侧找峰（> thr）
            let sgn = if on { -1.0 } else { 1.0 };
            let (g0, g1) = (sgn * g0v[i], sgn * g1v[i]);
            let thr = if on { t1v[i] } else { t1v[i].max(EXC_V_ABS) }.max(g0).max(g1);
            best = earlier(best, hermite_peak(g0, sgn * m0v[i] * h, g1, sgn * m1v[i] * h, thr));
        }
        let ns = self.c.switches.len();
        for (j, k) in self.c.knees.iter().enumerate() {
            let i = ns + j;
            let sgn = if bits >> i & 1 == 1 { -1.0 } else { 1.0 };
            let (g0, g1) = (sgn * g0v[i], sgn * g1v[i]);
            best = earlier(best, hermite_peak(g0, sgn * m0v[i] * h, g1, sgn * m1v[i] * h, (1e-9 * k.level).max(g0).max(g1)));
        }
        for (j, l) in self.c.limits.iter().enumerate() {
            let i = ns + self.c.knees.len() + j;
            let sgn = if bits >> i & 1 == 1 { -1.0 } else { 1.0 };
            let (g0, g1) = (sgn * g0v[i], sgn * g1v[i]);
            best = earlier(best, hermite_peak(g0, sgn * m0v[i] * h, g1, sgn * m1v[i] * h, (1e-6 * l.level.abs().max(1.0)).max(g0).max(g1)));
        }
        earlier(best, self.cap_excursion(bits, g0v, m0v, g1v, m1v, h))
    }

    fn guard_val(&self, bits: Bits, g: Guard, x: &[f64]) -> f64 {
        let sys = self.sys(bits);
        match g {
            Guard::Sw(i, on) => {
                let sw = &self.c.switches[i];
                if on {
                    sys.z.row_dot(sw.br, x)
                } else {
                    let va = if sw.a == 0 { 0.0 } else { sys.z.row_dot(sw.a - 1, x) };
                    let vb = if sw.b == 0 { 0.0 } else { sys.z.row_dot(sw.b - 1, x) };
                    va - vb - sw.vf
                }
            }
            Guard::K(j, _) if j >= self.c.knees.len() => self.limit_val(bits, j - self.c.knees.len(), x, &[]).0,
            Guard::K(j, _) => self.knee_val(j, x),
            Guard::W(k) => sys.p.row_dot(self.c.watch[k], x),
            Guard::Cap(j, up) => self.cap_margin(bits, j, up, x),
            Guard::C(_) => unreachable!("comparator thresholds depend on time: use cmp_val"),
        }
    }

    /// 开关 sw 两端的电压
    fn across(z: &DMat, sw: &crate::circuit::Switch, x: &[f64]) -> f64 {
        let v = |n: usize| if n == 0 { 0.0 } else { z.row_dot(n - 1, x) };
        v(sw.a) - v(sw.b)
    }

    /// 电感电流都当 0 时，各开关两端电压的最大值（V，不小于 1）：电路里本来的电压量级
    fn quiet_volts(&self, z: &DMat, x: &[f64]) -> f64 {
        let mut xv = x.to_vec();
        for k in self.c.inductor_states() {
            xv[k] = 0.0;
        }
        self.c.switches.iter().map(|sw| Self::across(z, sw, &xv).abs()).fold(1.0, f64::max)
    }

    /// 悬空节点的开关组合定下来以后，如果电感电流只能从断开的开关漏电走（电压远高于电路里本来的），
    /// 就是没有续流通路：几个 L/R 以后电流就没了，按那时的状态记一次
    fn note_leaked(&mut self, bits: Bits) {
        let z = &self.sys(bits).z;
        let v = self.c.switches.iter().enumerate().filter(|(i, _)| bits >> i & 1 == 0).map(|(_, sw)| Self::across(z, sw, &self.s.x).abs()).fold(0.0, f64::max);
        if v <= 100.0 * self.quiet_volts(z, &self.s.x) {
            return;
        }
        let l: f64 = self.c.elems.iter().filter(|e| e.kind == 'L').map(|e| e.v).sum();
        let x = self.s.x.clone();
        let xp = self.advance(bits, to_ticks(20.0 * l * G_FLOAT).max(1), &x);
        self.note_forced(bits, &xp);
    }

    /// 电感电流没有去处时，找该导通的一组二极管。断开的开关都带一点漏电，漏电上压出的电压远高于电路里本来的电压、
    /// 而且正偏的二极管就是要导通的：从最高的开始一只一只开，开错的（电流倒流）再关掉，直到自洽。
    /// 找不到就返回 None（真的没有通路，由调用的地方按强制换流处理）。
    fn find_commutation(&mut self, bits: Bits, x: &[f64]) -> Option<Bits> {
        let c = self.c;
        let vmax = self.quiet_volts(&c.mode_leak(bits, G_SEARCH).ok()?.z, x);
        let mut nb = bits;
        let mut seen = vec![nb];
        for _ in 0..4 * c.switches.len() + 8 {
            let sys = c.mode_leak(nb, G_SEARCH).ok()?;
            // 电容硬并联的约束和换流无关：先投影掉再看电压
            let xp = match &sys.cons {
                Some((_, p)) => p.matvec(x),
                None => x.to_vec(),
            };
            let diodes = || c.switches.iter().enumerate().filter(|(i, sw)| matches!(sw.ctl, Ctl::Diode) && !self.blocked(*i, nb >> i & 1 == 1));
            let most = |it: &mut dyn Iterator<Item = (usize, f64)>| it.fold(None, |m: Option<(usize, f64)>, v| if m.map_or(true, |m| v.1 > m.1) { Some(v) } else { m });
            let open = most(&mut diodes().filter(|(i, _)| nb >> i & 1 == 0).map(|(i, sw)| (i, Self::across(&sys.z, sw, &xp) - sw.vf)).filter(|v| v.1 > 100.0 * vmax));
            let shut = || most(&mut diodes().filter(|(i, _)| nb >> i & 1 == 1).map(|(i, sw)| (i, -sys.z.row_dot(sw.br, &xp))).filter(|v| v.1 > self.yield_resid));
            match open.or_else(shut) {
                Some((i, _)) => nb ^= 1 << i,
                None => break,
            }
            if seen.contains(&nb) {
                return None;
            }
            seen.push(nb);
        }
        (nb != bits && self.ensure(nb).is_ok()).then_some(nb)
    }

    /// 开通 i 之后的开关组合。电源没有电感、管子又没有电阻时，i 一开就和正在导通的管子把电源短路，方程无解：
    /// 实际上那只管子立刻被反压关断，换流瞬间完成。找出反压最高的那只一起关掉；找不到就照常开，由调用的地方报错。
    fn turn_on(&mut self, bits: Bits, i: usize) -> Bits {
        let nb = bits | 1 << i;
        if self.ensure(nb).is_ok() {
            return nb;
        }
        let c = self.c;
        let x = self.s.x.clone();
        let mut best: Option<(Bits, f64)> = None;
        for (j, sw) in c.switches.iter().enumerate() {
            let b = nb & !(1 << j);
            if j == i || b == nb || !matches!(sw.ctl, Ctl::Diode) || self.ensure(b).is_err() {
                continue;
            }
            let v = self.guard_val(b, Guard::Sw(j, false), &x);
            if v <= self.diode_tol(b, j, false, &x) && self.guard_val(b, Guard::Sw(i, true), &x) >= -self.diode_tol(b, i, true, &x) && best.map_or(true, |m| v < m.1) {
                best = Some((b, v));
            }
        }
        best.map_or(nb, |m| m.0)
    }

    /// 二极管状态与当前 x 自洽：一次翻一个违反最严重的，直到没有违反
    fn settle(&mut self) -> Result<(), String> {
        self.check_finite()?;
        let c = self.c;
        let nsw = c.switches.len();
        let mut yielded: Vec<Bits> = vec![]; // 已经让过路的开关组合
        for _ in 0..(4 * (nsw + c.knees.len() + c.limits.len() + 2 * c.nlcaps.len()) + 8) {
            self.s.bits = self.knee_bits(self.s.bits, &self.s.x);
            let bits = self.s.bits;
            self.ensure(bits).map_err(|e| tr!("t={:.9e}：{e}", "t={:.9e}: {e}", self.s.t))?;
            // 段号和电压对不上（初始状态、打靶扰动之后）：按电压重新定段
            if self.reseg(bits) {
                continue;
            }
            // 指数 2 的开关组合：当前状态不满足约束（电感电流无处可去 / 电容电压被强行并联），
            // 先试着开通一只二极管给它让路；都不行才按磁链 / 电荷守恒投影（理想开关的强制换流）。
            if let Some((cm, p)) = self.sys(bits).cons.clone() {
                let cxv = cm.matvec(&self.s.x);
                let resid = cxv.iter().fold(0.0f64, |a, v| a.max(v.abs()));
                // 每条约束按自己的量级取门槛：漂移和电流 / 电压量级成正比
                let over = cxv.iter().enumerate()
                    .any(|(r, v)| v.abs() > self.yield_resid.max(self.yield_rel * cm.row_abs_dot(r, &self.s.x)));
                // 让过路又回到同一组合：让路解决不了，直接投影。比如整流桥全关悬空时电感里留着反向漏电流，
                // Boost 管开通后桥臂二极管一导通就没有漏电通路了，为这点电流让路又会把它关掉，来回翻转。
                if over && !yielded.contains(&bits) {
                    yielded.push(bits);
                    let x = self.s.x.clone();
                    // 让路后的约束残差只要求比原来小几个量级：别处（比如刚插值关断的整流管）留下的
                    // ~1e-8 舍入残差会在下一轮投影掉，不能因此否掉正确的让路（PFC+LLC 级联：
                    // PFC 快桥臂封波时 iL 0.15 A 本该转体二极管，被绝对阈值 1e-9 卡住 → 强制换流清零 → 体二极管抖 18 万次）
                    let tol = 1e-9f64.max(resid * 1e-4);
                    let mut fixed = None;
                    for (i, sw) in c.switches.iter().enumerate() {
                        if matches!(sw.ctl, Ctl::Diode) && bits >> i & 1 == 0 && !self.blocked(i, false) {
                            let nb = bits | 1 << i;
                            if self.ensure(nb).is_err() {
                                continue;
                            }
                            let ok_cons = match &self.sys(nb).cons {
                                None => true,
                                Some((c2, _)) => c2.matvec(&x).iter().all(|v| v.abs() <= tol),
                            };
                            if ok_cons && self.guard_val(nb, Guard::Sw(i, true), &x) > 0.0 {
                                fixed = Some(nb);
                                break;
                            }
                        }
                    }
                    // 一只不够：几只要同时开（四开关 Buck-Boost、三相桥），或互不相连的电路同时换流
                    let fixed = fixed.or_else(|| self.find_commutation(bits, &x));
                    if let Some(nb) = fixed {
                        if self.trace {
                            eprintln!("{}", tr!("[settle] t={:.6e} 约束残差 {resid:.3e}，开通让路 → [{}]", "[settle] t={:.6e} constraint residual {resid:.3e}, turned on to give way -> [{}]", self.s.t, c.describe_bits(nb)));
                        }
                        self.s.bits = nb;
                        continue;
                    }
                    if self.trace {
                        eprintln!("{}", tr!("[settle] t={:.6e} 约束残差 {resid:.3e}，投影（强制换流）[{}]", "[settle] t={:.6e} constraint residual {resid:.3e}, projected (forced commutation) [{}]", self.s.t, c.describe_bits(bits)));
                    }
                }
                let mut xp = p.matvec(&self.s.x);
                // 投影把饱和电感带出了这一段：按新的一段接着投影，合起来算一次
                let mut kb = self.knee_bits(bits, &xp);
                for _ in 0..c.knees.len() {
                    if kb == self.s.bits {
                        break;
                    }
                    self.s.bits = kb;
                    self.ensure(kb).map_err(|e| tr!("t={:.9e}：{e}", "t={:.9e}: {e}", self.s.t))?;
                    if let Some((_, p)) = &self.sys(kb).cons {
                        xp = p.matvec(&xp);
                    }
                    kb = self.knee_bits(kb, &xp);
                }
                if over {
                    self.note_forced(bits, &xp); // 让路失败的强制换流：计数
                }
                if self.energy.is_some() {
                    self.energy_jump(bits, &xp);
                }
                self.s.x = xp;
                if self.s.bits != bits {
                    continue;
                }
            }
            let x = self.s.x.clone();
            // 受控源先定：到限幅的钳住，回来的放开
            if let Some(j) = self.worst_limit(bits, &x) {
                self.s.bits ^= 1 << (nsw + c.knees.len() + j);
                continue;
            }
            let mut worst: Option<(usize, f64)> = None;
            for (i, sw) in c.switches.iter().enumerate() {
                let on = bits >> i & 1 == 1;
                if !matches!(sw.ctl, Ctl::Diode) || self.blocked(i, on) {
                    continue;
                }
                // 导通侧电流贴着 0（漂移级的负值）：关掉后若立刻正偏，说明电流正要从 0 往上长，留着导通（见 diode_viol）。
                // （PFC+LLC 级联：整流管 D2 刚换流时 −1.05e-9 A 被关，关了又正偏 41 V，settle 来回翻转报错）
                let viol = self.diode_viol(bits, i, on, &x);
                if viol > 0.0 && worst.map_or(true, |(_, w)| viol > w) {
                    worst = Some((i, viol));
                }
            }
            match worst {
                Some((i, v)) => {
                    if self.trace {
                        let sys = self.sys(bits);
                        let vals: Vec<String> = c.probes.iter().enumerate()
                            .map(|(k, p)| format!("{}={:.6}", p.name, sys.p.row_dot(k, &self.s.x))).collect();
                        eprintln!("[settle] t={:.6e} flip {} (viol {v:.3e}) in [{}]: {}", self.s.t, c.switches[i].name,
                            c.describe_bits(bits), vals.join(" "));
                    }
                    self.s.bits = if bits >> i & 1 == 1 { bits & !(1 << i) } else { self.turn_on(bits, i) };
                }
                // 投影动过 ψ，可能换了段
                None if self.knee_bits(bits, &self.s.x) != bits || self.reseg(bits) => {}
                None => {
                    if self.modes[&bits].floating {
                        self.note_leaked(bits);
                    }
                    return Ok(());
                }
            }
        }
        Err(crate::cli::report::suspect(tr!("t={:.9e}：二极管（或受控源的限幅）状态来回翻转，找不到自洽的开关组合", "t={:.9e}: diode states (or source limits) keep toggling; no consistent switch state was found", self.s.t)))
    }

    /// watch 量的「算 0」阈值：绝对 ZTOL，或各项乘积绝对值之和的 1e-9（结构上为 0 的量
    /// ——比如整流管全关时的副边电流——只剩舍入噪声，不能每个子步都算一次过零）
    fn wtol(&self, bits: Bits, k: usize, x: &[f64]) -> f64 {
        ZTOL.max(1e-9 * self.sys(bits).p.row_abs_dot(self.c.watch[k], x))
    }

    fn reset_signs(&mut self) -> Result<(), String> {
        self.ensure(self.s.bits)?;
        for k in 0..self.c.watch.len() {
            let v = self.guard_val(self.s.bits, Guard::W(k), &self.s.x);
            if v.abs() > self.wtol(self.s.bits, k, &self.s.x) {
                self.s.last_sign[k] = v.signum();
            }
        }
        Ok(())
    }

    /// 在记波形或统计：取样要加密
    fn recording(&self) -> bool {
        self.rec.is_some() || self.stat.as_ref().is_some_and(|s| s.on(self.s.tk))
    }

    fn sample_stat(&mut self) {
        if let Some(mut s) = self.stat.take() {
            let p = &self.sys(self.s.bits).p;
            s.put(self.s.tk, self.s.t, |i| p.row_dot(i, &self.s.x));
            self.stat = Some(s);
        }
    }

    fn record(&mut self, kind: u8, ev: i32) {
        if self.stat.as_ref().is_some_and(|s| s.on(self.s.tk)) {
            self.sample_stat();
        }
        if self.rec.is_none() {
            return;
        }
        let keep = self.keep.take();
        let x = std::mem::take(&mut self.s.x);
        let p = &self.sys(self.s.bits).p;
        let vals = match &keep {
            Some(k) => k.probes.iter().map(|&i| p.row_dot(i, &x)).collect(),
            None => p.matvec(&x),
        };
        self.s.x = x;
        self.keep = keep;
        let gates = self.s.gate_on.iter().enumerate().fold(0, |a, (i, &g)| a | (g as Bits) << i);
        let row = Row { t: self.s.t, kind, ev, bits: self.s.bits, gates, vals };
        let rec = self.rec.as_mut().unwrap();
        rec.push(row);
        if let (Some(s), true) = (&mut self.sink, rec.len() >= SINK_ROWS) {
            // 留最后一行：rec 空着表示还没开始记，会补记一行起点
            let n = rec.len() - 1;
            if let Err(e) = s.put(&rec[..n]) {
                self.sink_err.get_or_insert(e);
            }
            rec.drain(..n);
        }
    }

    /// 从现在起记波形，边算边写进 `sink`
    pub fn record_to(&mut self, sink: crate::trace::Sink) {
        self.rec = Some(vec![]);
        self.sink = Some(sink);
    }

    /// 结束记录、写完剩下的行，返回总行数；没用 record_to 时返回 None。仿真中途出错也可以调，把已经算好的存下来
    pub fn record_end(&mut self) -> Result<Option<crate::table::Saved>, String> {
        let Some(mut s) = self.sink.take() else { return Ok(None) };
        let rows = self.rec.take().unwrap_or_default();
        if let Some(e) = self.sink_err.take() {
            return Err(e);
        }
        s.put(&rows)?;
        s.finish().map(Some)
    }

    /// 在 (0, n] 个刻度里找 guard 越界的第一个刻度：按位二分（从高位起试走 2^k），每层一次矩阵乘向量。
    /// 返回 (越界后一侧的刻度数, 该时刻的状态)。前提：x 在界内、走 n 个刻度后在界外。
    fn root(&mut self, bits: Bits, x: &[f64], n: i64, g: Guard) -> (i64, Vec<f64>) {
        let inside = match g {
            Guard::Sw(_, on) | Guard::K(_, on) => if on { 1.0 } else { -1.0 },
            Guard::W(k) => self.s.last_sign[k],
            Guard::Cap(..) => 1.0,
            Guard::C(_) => 0.0, // 不用：下面直接看 cmp_val
        };
        // 起点按符号已在界外（settle / 保留带接受的贴零状态）：改按 diode_viol 判界，找越过容差的第一个刻度。
        // 按符号找的话二分全落在界外、返回 +1 刻度，翻转后 settle 又翻回来，每圈只走 1 刻度（芝诺）。
        let by_viol = match g {
            Guard::Sw(_, _) => self.guard_val(bits, g, x) * inside < 0.0,
            Guard::K(..) | Guard::W(_) | Guard::C(_) | Guard::Cap(..) => false,
        };
        let top = 63 - (n as u64).leading_zeros() as usize;
        let mut lo: i64 = 0;
        let mut xlo = x.to_vec();
        for k in (0..=top).rev() {
            let step = 1i64 << k;
            if lo + step >= n {
                continue; // 终点本身已知在界外
            }
            self.stats.root_iters += 1;
            self.stats.matvecs += 1;
            let xm = self.pow_mat(bits, k).matvec(&xlo);
            let ok = match g {
                Guard::Sw(i, on) if by_viol => self.diode_viol(bits, i, on, &xm) == 0.0,
                Guard::C(k) => self.cmp_val(bits, k, &xm, self.s.tk + lo + step) <= 0.0,
                _ => self.guard_val(bits, g, &xm) * inside >= 0.0,
            };
            if ok {
                xlo = xm;
                lo += step;
            }
        }
        // 越界后一侧：再走 1 个刻度
        let xhi = self.pow_mat(bits, 0).matvec(&xlo);
        // 关断事件（电流过零）：状态在 [lo, lo+1] 里线性插值到电流 = 0（误差 ~ 曲率 × 刻度²）。
        // 直接用 xhi 会留下 斜率 × 1 刻度 的残余（几 nA），关断后被当成「电感电流无处可去」，
        // 引发整流管来回让路。时间仍取整数刻度 lo+1，只差不到 1 个刻度。
        // 开通事件（电压过零）不插值：要停在越界一侧，否则和小 rd 并联沟道时开通电流算出来是负的舍入量，
        // 又被关掉，下一步再插值回同一点，原地打转。
        // 这只管子刚刚这样关断、又被 settle 翻回导通的（见 reopened）也不插值，否则时间走、状态不走。
        let again = |i: usize| self.reopened.is_some_and(|(j, tk)| i == j && (0..=4).contains(&(self.s.tk + lo + 1 - tk)));
        if matches!(g, Guard::Sw(i, true) if !again(i)) {
            let glo = self.guard_val(bits, g, &xlo);
            let ghi = self.guard_val(bits, g, &xhi);
            let d = glo - ghi;
            if d != 0.0 {
                let th = (glo / d).clamp(0.0, 1.0);
                let xs: Vec<f64> = xlo.iter().zip(&xhi).map(|(a, b)| a + th * (b - a)).collect();
                return (lo + 1, xs);
            }
        }
        (lo + 1, xhi)
    }

    /// 一组越界判据里最早的根 (刻度, 判据, 状态)；同一刻度取排在前面的。空集返回刻度 i64::MAX。
    fn first_root(&mut self, bits: Bits, x: &[f64], n: i64, gs: &[Guard]) -> (i64, Guard, Vec<f64>) {
        let mut best = (i64::MAX, Guard::W(0), vec![]);
        for &g in gs {
            let (tau, xe) = self.root(bits, x, n, g);
            if tau < best.0 {
                best = (tau, g, xe);
            }
        }
        best
    }

    fn gate_event(&mut self, tg: i64) -> Result<(), String> {
        self.record(1, -1);
        for gi in 0..self.gtk.len() {
            let (te, val) = self.s.next_edge[gi];
            if te == tg {
                if self.s.gate_on[gi] != val {
                    self.s.edge_tk[gi] = tg;
                    for c in self.cmps.iter_mut().filter(|c| c.gate == gi) {
                        c.fired = false;
                    }
                }
                self.s.gate_on[gi] = val;
                if self.gtk[gi].ext {
                    self.s.ext_q[gi].remove(0);
                    self.s.next_edge[gi] = self.s.ext_q[gi].first().copied().unwrap_or(NO_EDGE);
                } else {
                    self.s.next_edge[gi] = self.gtk[gi].next_edge(te);
                }
            }
        }
        self.set_tk(tg);
        self.unlatch()?;
        self.s.bits = self.gate_bits(self.s.bits);
        self.settle()?;
        self.lines_mark();
        self.reset_signs()?;
        self.stats.gate_events += 1;
        if self.trace {
            eprintln!("[trace] t={:.15e} gate → {}", self.s.t, self.c.describe_bits(self.s.bits));
        }
        self.record(2, -1);
        self.post_h = to_ticks(POST_H0);
        Ok(())
    }

    pub fn run_until(&mut self, t_end: f64) -> Result<(), String> {
        self.run_until_tk(ticks_checked(crate::lang::pick("仿真结束时刻", "simulation end time"), t_end)?)
    }

    /// 走到刻度 end。有比较器触发时停在触发的那个刻度提前返回，`tripped` 里是哪一个
    pub fn run_until_tk(&mut self, end: i64) -> Result<(), String> {
        if end > MAX_TICKS {
            return Err(tr!("仿真结束刻度 {end} 超出上限 2^{LEVELS}（{:.0} s）", "simulation end tick {end} is beyond the limit 2^{LEVELS} ({:.0} s)", t_max()));
        }
        if self.rec.as_ref().is_some_and(|r| r.is_empty()) {
            self.record(0, -1);
        } else if self.stat.as_ref().is_some_and(|s| s.due(self.s.tk)) {
            self.ensure(self.s.bits)?;
            self.sample_stat();
        }
        let mut same_t_events = 0;
        let mut last_ev = i64::MIN;
        while self.s.tk < end {
            self.check_finite()?; // 上一子步发散到 NaN / Inf 就停
            if self.stats.substeps >= self.mem_at {
                self.mem_at = self.stats.substeps + 4096;
                crate::guard::memory()?;
            }
            if let Some(e) = self.sink_err.take() {
                return Err(e);
            }
            if self.lines.as_ref().is_some_and(|l| self.s.tk >= l.until) {
                self.lines_load()?;
                continue;
            }
            let tg = self.s.next_edge.iter().map(|e| e.0).min().unwrap_or(i64::MAX);
            if self.s.tk >= tg {
                self.gate_event(tg)?;
                continue;
            }
            let mut tstop = tg.min(end);
            if let Some(s) = &self.stat {
                tstop = tstop.min(s.next_edge(self.s.tk));
            }
            // 记录时：开关状态变化后按 20 ps ×4 递增加密采样，快过程（Ron·Coss 几十 ps）在波形上也是陡的
            let bits = self.s.bits;
            if self.cached > self.cache_max {
                self.evict();
            }
            self.ensure(bits)?;
            self.modes.get_mut(&bits).unwrap().last = self.stats.substeps;
            // 正在盯着的比较器；消隐还没完的，走到消隐结束那一刻再看。
            // 此刻已经越过门槛的（消隐刚完，或信号随开关动作跳变）立刻触发
            let mut cmps = vec![];
            for k in 0..self.cmps.len() {
                match self.cmp_from(k) {
                    Some(f) if f > self.s.tk => tstop = tstop.min(f),
                    Some(_) if self.cmp_val(bits, k, &self.s.x, self.s.tk) > 0.0 => {
                        self.cmps[k].fired = true;
                        self.tripped = Some(k);
                        return Ok(());
                    }
                    Some(_) => cmps.push(k),
                    None => {}
                }
            }
            let step = self.modes[&bits].step;
            let hcap = if self.post_h > 0 && self.recording() { self.post_h.min(step) } else { step };
            let mut n = (tstop - self.s.tk).min(hcap);
            if let Some(l) = &self.lines {
                n = n.min(l.until - self.s.tk).min(l.step);
            }
            let x = std::mem::take(&mut self.s.x);
            // 起点的判据值 / 变化率：上一子步终点算过就直接用
            let (g0v, m0v) = match self.dcache.take() {
                Some((b, xc, g, m)) if b == bits && xc == x => (g, m),
                _ => {
                    self.stats.matvecs += 1;
                    let d0 = self.rate(bits, &x);
                    self.guard_rates(bits, &x, &d0)
                }
            };
            let c0: Vec<(f64, f64)> = if cmps.is_empty() {
                vec![]
            } else {
                self.stats.matvecs += 1;
                let d0 = self.rate(bits, &x);
                cmps.iter().map(|&k| (self.cmp_val(bits, k, &x, self.s.tk), self.cmp_rate(bits, k, &d0))).collect()
            };
            let mut x1;
            let mut cands: Vec<Guard>;
            // 二极管候选里最早的根 (刻度, 判据, 状态)
            let mut droot: Option<(i64, Guard, Vec<f64>)>;
            loop {
                x1 = self.advance(bits, n, &x);
                self.stats.substeps += 1;
                if !self.lines_ok(bits, n, &x, &x1) {
                    n = self.lines.as_ref().unwrap().step;
                    continue;
                }
                // 找越界
                cands = self.diode_cands(bits, &x1);
                self.cap_cands(bits, &x1, &mut cands);
                cands.extend(cmps.iter().filter(|&&k| self.cmp_val(bits, k, &x1, self.s.tk + n) > 0.0).map(|&k| Guard::C(k)));
                droot = None;
                if n <= 1 || self.no_exc {
                    self.dcache = None;
                    break;
                }
                // 查 [0, he] 中间有没有越界后又回来的（漏掉就少一个导通脉冲，波形和步长有关）：
                // 终点都在界内时 he = n；有候选时 he = 最早候选根 τ——候选自己在 τ 之前更早的越界、
                // 别的二极管落在 [0, τ] 里的短脉冲都要在这里看（见测试 short_pulse_inside_step_ending_in_other_event）
                if !cands.is_empty() {
                    droot = Some(self.first_root(bits, &x, n, &cands));
                }
                let (he, xe) = match &droot {
                    Some((tau, _, xe)) => (*tau, xe),
                    None => (n, &x1),
                };
                if he <= 1 {
                    self.dcache = None;
                    break;
                }
                self.stats.matvecs += 1;
                let d1 = self.rate(bits, xe);
                let (g1v, m1v) = self.guard_rates(bits, xe, &d1);
                let t1v: Vec<f64> = self.c.switches.iter().enumerate()
                    .map(|(i, sw)| if matches!(sw.ctl, Ctl::Diode) { self.diode_tol(bits, i, bits >> i & 1 == 1, xe) } else { 0.0 })
                    .collect();
                let h = from_ticks(he);
                let mut peak = self.excursion(bits, &g0v, &m0v, &g1v, &m1v, &t1v, h);
                for (&k, &(g0, m0)) in cmps.iter().zip(&c0) {
                    let (g1, m1) = (self.cmp_val(bits, k, xe, self.s.tk + he), self.cmp_rate(bits, k, &d1));
                    let tol = REL_TOL * (self.cmps[k].level.abs() + self.sys(bits).p.row_abs_dot(self.cmps[k].probe, xe));
                    let (m0, m1) = (m0 * h, m1 * h);
                    peak = earlier(peak, hermite_peak(g0, m0, g1, m1, tol.max(g1)));
                    // 离门槛只差一点的峰也走过去看：振荡的子步可以有 1 rad，三次插值的峰高会差千分之几。
                    // 贴着两头的不用（子步已经落在峰上了，再缩没有意义）
                    let near = hermite_peak(g0, m0, g1, m1, (tol - 0.01 * (m0.abs() + m1.abs())).max(g0).max(g1));
                    peak = earlier(peak, near.filter(|s| (0.02..0.95).contains(s)));
                }
                match peak {
                    Some(s) => {
                        // 缩到预测的极值处重走：那里越界的话下面照常求根；没越界就继续往前
                        self.stats.excursions += 1;
                        n = ((s * he as f64) as i64).clamp(1, he - 1);
                    }
                    None => {
                        self.dcache = if droot.is_none() { Some((bits, x1.clone(), g1v, m1v)) } else { None };
                        break;
                    }
                }
            }
            let n_dc = cands.len();
            // 过零只为记录服务：不记录时（预热、稳态迭代）不求根
            let watching = self.recording();
            for k in 0..self.c.watch.len() {
                let v = self.guard_val(bits, Guard::W(k), &x1);
                if v.abs() > self.wtol(bits, k, &x1) && v.signum() != self.s.last_sign[k] {
                    if watching {
                        cands.push(Guard::W(k));
                    } else {
                        self.s.last_sign[k] = v.signum();
                    }
                }
            }
            if cands.is_empty() {
                if self.energy.is_some() {
                    self.energy_step(bits, &x, n);
                }
                self.s.x = x1;
                self.set_tk(self.s.tk + n);
                self.lines_mark();
                self.record(0, -1);
                if self.post_h > 0 {
                    self.post_h *= 4;
                    if self.post_h >= self.hmax_t {
                        self.post_h = 0;
                    }
                }
                continue;
            }
            // 最早的事件（二极管候选的根上面算过就不再算）
            let (tau, g, xe) = match droot {
                Some(b) => {
                    let w = self.first_root(bits, &x, n, &cands[n_dc..]);
                    if w.0 < b.0 { w } else { b }
                }
                None => self.first_root(bits, &x, n, &cands),
            };
            if self.energy.is_some() {
                self.energy_step(bits, &x, tau);
            }
            self.s.x = xe;
            self.set_tk(self.s.tk + tau);
            self.lines_mark();
            if self.trace {
                eprintln!("[trace] t={:.15e} tau={} ticks n={} guard={:?} bits={} cands={:?}",
                    self.s.t, tau, n, g, self.c.describe_bits(bits), cands);
            }
            if self.s.tk - last_ev <= 4 {
                same_t_events += 1;
                if same_t_events > 64 {
                    return Err(crate::cli::report::suspect(tr!("t={:.12e}：同一时刻事件过多（芝诺），模型可能缺电容或二极管反复翻转；最后一个：{g:?}，开关 {}", "t={:.12e}: too many events at the same instant (Zeno behaviour); the model may lack a capacitor or a diode keeps toggling; last event: {g:?}, switches {}",
                        self.s.t, self.c.describe_bits(self.s.bits))));
                }
            } else {
                same_t_events = 0;
            }
            last_ev = self.s.tk;
            match g {
                Guard::W(k) => {
                    self.s.last_sign[k] = -self.s.last_sign[k];
                    self.stats.zero_crossings += 1;
                    self.record(3, k as i32);
                }
                Guard::C(k) => {
                    self.cmps[k].fired = true;
                    self.tripped = Some(k);
                    return self.check_finite();
                }
                Guard::K(j, _) => {
                    self.record(1, -1);
                    self.s.bits = bits ^ 1 << (self.c.switches.len() + j);
                    self.settle()?;
                    self.lines_mark();
                    self.reset_signs()?;
                    self.stats.diode_events += 1;
                    self.record(2, -1);
                }
                Guard::Sw(i, on) => {
                    self.record(1, -1);
                    self.s.bits = if on { bits & !(1 << i) } else { self.turn_on(bits, i) };
                    self.settle()?;
                    self.lines_mark();
                    self.reopened = (on && self.s.bits >> i & 1 == 1).then_some((i, self.s.tk));
                    self.reset_signs()?;
                    self.stats.diode_events += 1;
                    self.record(2, -1);
                    self.post_h = to_ticks(POST_H0);
                }
                Guard::Cap(j, up) => {
                    // 换段：电压、电荷连续，状态不跳，只换 E（不加密记录：换段不是开关动作）
                    self.record(1, -1);
                    self.cap_step(bits, j, up);
                    self.settle()?;
                    self.reset_signs()?;
                    self.stats.cap_events += 1;
                    self.record(2, -1);
                }
            }
        }
        self.check_finite()
    }

    /// 周期稳态（打靶法）：先瞬态跑 warm 个周期，再对 x(T) − x(0) = 0 做牛顿（有限差分雅可比）。
    /// 最多 30 次牛顿迭代，见 pss_with。
    pub fn pss(&mut self, period: f64, warm: usize, tol: f64) -> Result<PssResult, String> {
        self.pss_with(period, warm, tol, 30)
    }

    /// 周期稳态打靶，最多 maxit 次牛顿迭代。结束时状态停在稳态周期的起点（收敛那次；否则残差最小那次）。
    ///
    /// 残差 = maxⱼ |x(T)ⱼ − x(0)ⱼ| / scⱼ，scⱼ = max(|xⱼ|, 1e-3·max|x|)（相对量）。收敛判据（PssMonitor）：
    /// - 残差 < tol：收敛；
    /// - 否则残差停滞（连续 PSS_STALL 次没降到此前最好值的一半以下）时，如果残差最小那次每个分量都在
    ///   「残差底」以内（事件时刻只能求到 1 个刻度，x(T) 沿轨迹方向有几个 |ẋⱼ|·TICK 的量化噪声，再加舍入），
    ///   也算收敛（floor_limited = true）——tol 比仿真器能分辨的还小，再迭代也不会更好；
    /// - 停滞在残差底以上：两只管子几乎同时过零时，周期映射在两种先后次序之间有折点，牛顿会在两边来回跳。
    ///   这时回到残差最小那次，补跑一段瞬态（warm 个周期起，每次乘 4）再继续牛顿；
    /// - maxit 次用完仍停滞在残差底以上、或还在下降：没收敛（converged = false，命令行非 0 退出）。
    ///
    /// 没收敛也返回 Ok（调用方看 converged）；打靶周期不是各门极周期、交流源周期的整数倍
    /// （check_pss_period）、雅可比奇异、仿真出错时返回 Err。
    pub fn pss_with(&mut self, period: f64, warm: usize, tol: f64, maxit: usize) -> Result<PssResult, String> {
        if let Some(l) = self.c.lines.first() {
            return Err(tr!("--pss 还不支持传输线（{}）：用 --tend 从初值跑到稳定，再用 --from 取后面一段", "--pss does not support transmission lines ({}) yet: run a transient with --tend until it settles and record the last part with --from", l.name));
        }
        self.check_pss_period(period)?;
        let pt = to_ticks(period);
        let rec = self.rec.take();
        for _ in 0..warm {
            let t1 = self.s.tk + pt;
            self.run_until_tk(t1)?;
        }
        let nd = self.c.nd;
        let mut mon = PssMonitor::new(tol, maxit);
        // 残差最小的那次迭代起点、它离残差底几倍
        let mut best: Option<(State, f64)> = None;
        let dbg = self.trace || std::env::var("OHMSEEK_PSS_TRACE").is_ok();
        // 来回跳的判断：(上次有进展时的残差, 之后又迭代了几次)；下次补跑几个周期
        let mut prog = (f64::INFINITY, 0);
        let mut rewarm = warm.max(20);
        let verdict = loop {
            let base = self.s.clone();
            self.run_until_tk(base.tk + pt)?;
            let x1 = self.s.x.clone();
            let xmax = base.x[..nd].iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-9);
            let sc: Vec<f64> = (0..nd).map(|j| base.x[j].abs().max(1e-3 * xmax)).collect();
            let r: Vec<f64> = (0..nd).map(|j| x1[j] - base.x[j]).collect();
            let res = (0..nd).map(|j| r[j].abs() / sc[j]).fold(0.0, f64::max);
            // 残差底：周期起点的 ẋ（起点所在开关组合的连续系统）× 刻度
            self.ensure(base.bits)?;
            let xd = self.sys(base.bits).a.matvec(&base.x);
            let fl: Vec<f64> = (0..nd).map(|j| pss_floor(xd[j], xmax)).collect();
            // 离残差底几倍：maxⱼ |rⱼ| / floorⱼ（≤ 1 = 每个分量都在残差底以内）
            let ratio = (0..nd).map(|j| r[j].abs() / fl[j]).fold(0.0, f64::max);
            if dbg {
                eprintln!("[pss] it={} res={res:e} floor_ratio={ratio:e} r={r:?} floor={fl:?}", mon.iters() + 1);
            }
            let improved = best.is_none() || res < mon.best();
            let step = mon.step(res, ratio <= 1.0);
            if improved || step == PssStep::Converged {
                best = Some((base.clone(), ratio));
            }
            if step != PssStep::Continue {
                break step;
            }
            prog = if res < 0.5 * prog.0 { (res, 0) } else { (prog.0, prog.1 + 1) };
            if prog.1 >= checks::PSS_STALL && ratio > 1.0 {
                self.s = best.as_ref().map(|(s, _)| s.clone()).unwrap_or(base);
                for _ in 0..rewarm {
                    let t1 = self.s.tk + pt;
                    self.run_until_tk(t1)?;
                }
                if dbg {
                    eprintln!("[pss] no progress in {} iterations, ran {rewarm} more periods", prog.1);
                }
                rewarm = (4 * rewarm).min(MAX_REWARM.max(warm));
                prog = (f64::INFINITY, 0);
                continue;
            }
            // 雅可比 Φ（有限差分）
            let mut jm = DMat::zeros(nd, nd);
            // 扰动轨迹不是真实波形：强制换流 / 电感清零计数跑完雅可比后还原
            let cut0 = (self.stats.forced_commutations, self.stats.inductor_cuts, self.stats.inductor_cut_j, self.stats.inductor_cut_first);
            for j in 0..nd {
                let dx = 1e-6 * sc[j];
                self.s = base.clone();
                self.s.x[j] += dx;
                self.settle()?;
                self.reset_signs()?;
                self.run_until_tk(base.tk + pt)?;
                for i in 0..nd {
                    jm.set(i, j, (self.s.x[i] - x1[i]) / dx);
                }
            }
            (self.stats.forced_commutations, self.stats.inductor_cuts, self.stats.inductor_cut_j, self.stats.inductor_cut_first) = cut0;
            // (Φ − I) Δ = −r
            for i in 0..nd {
                jm.add(i, i, -1.0);
            }
            let rhs = DMat { r: nd, c: 1, a: r.iter().map(|v| -v).collect() };
            let dlt = solve(&jm, &rhs).ok_or_else(|| crate::cli::report::suspect(tr!("稳态牛顿：雅可比奇异", "steady-state Newton: the Jacobian is singular")))?;
            self.s = base;
            for j in 0..nd {
                self.s.x[j] += dlt.a[j];
            }
            self.settle()?;
            self.reset_signs()?;
        };
        let (st, floor_ratio) = best.expect("at least one iteration");
        self.s = st;
        self.rec = rec;
        Ok(PssResult {
            iters: mon.iters(),
            residual: mon.best(),
            floor_ratio,
            converged: matches!(verdict, PssStep::Converged | PssStep::AtFloor),
            floor_limited: verdict == PssStep::AtFloor,
            stalled: verdict == PssStep::Stalled,
            history: mon.history().to_vec(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::circuit::Circuit;

    #[test]
    fn ticks_exact() {
        assert_eq!(TICK, 2f64.powi(-50));
        assert_eq!(to_ticks(10e-6) % 1, 0);
        // 0.4 s 内刻度 × TICK 精确往返
        let k = to_ticks(0.4);
        assert_eq!(to_ticks(from_ticks(k)), k);
    }

    /// 矩阵缓存满了清空重来，波形一位不差
    #[test]
    fn cache_limit_does_not_change_results() {
        let net = "V V1 vin 0 12\nGATE HS period=5u on=0.05u off=2.05u\nGATE LS period=5u on=2.15u off=4.95u\nM Q1 vin sw gate=HS ron=10m vf=0.7 rd=5m coss=500p\nM Q2 sw 0 gate=LS ron=10m vf=0.7 rd=5m coss=500p\nL L1 sw vo 10u\nC Co vo 0 100u\nR RL vo 0 2.5\n";
        let c = Circuit::parse(net).unwrap();
        let run = |max: usize| {
            let mut s = Sim::new(&c, 2e-8).unwrap();
            s.cache_max = max;
            s.rec = Some(vec![]);
            s.run_until(50e-6).unwrap();
            let r: Vec<_> = s.rec.take().unwrap().into_iter().map(|r| (r.t.to_bits(), r.bits, r.vals.iter().map(|v| v.to_bits()).collect::<Vec<_>>())).collect();
            (r, s.n_modes())
        };
        let ((a, na), (b, nb)) = (run(CACHE_MAX), run(5000));
        assert!(nb > 3 * na, "{na} {nb}");
        assert!(a == b);
    }

    /// 几只二极管要同时开通才能续流、节点上又没有电容：以前把电感电流切断，或者报方程奇异。
    /// 两份互不相连的电路要和单独一份逐点一样；四开关 Buck-Boost 和同参数反极性的那份只差极性和压降
    #[test]
    fn several_diodes_commutate_together() {
        let one = |n: usize| format!("V Vdc{n} vin{n} 0 10\nS T{n} vin{n} sw{n} gate=G ron=1m\nD D{n} vo{n} sw{n} vf=0 ron=1m\nL L{n} sw{n} 0 200u\nR R{n} vo{n} 0 3\nC C{n} vo{n} 0 400u\n");
        let g = "GATE G period=200u on=0 off=60u\n.period 200u\n";
        let run = |net: &str, probe: &str| {
            let c = Circuit::parse(net).unwrap();
            let mut s = Sim::new(&c, 5e-7).unwrap();
            let k = c.probe_index(probe).unwrap();
            let v: Vec<f64> = (1..=100).map(|i| { s.run_until(1e-4 * i as f64).unwrap(); s.probe_val(k) }).collect();
            assert_eq!(s.stats.inductor_cuts, 0, "{:?}", s.stats);
            v
        };
        let single = run(&format!("{}{g}", one(1)), "v(vo1)");
        assert!((single[99] + 4.305).abs() < 0.01, "{}", single[99]);
        for n in [2, 4] {
            let net = (1..=n).map(one).collect::<String>() + g;
            for p in 1..=n {
                for (a, b) in run(&net, &format!("v(vo{p})")).iter().zip(&single) {
                    assert!((a - b).abs() < 1e-7, "{a} {b}");
                }
            }
        }
        // 四开关：两只管子、两只二极管都在电感回路里，电阻翻倍，别的一样
        let four = |ron: &str, vf: &str| format!("V V1 in 0 10\nS T2 in a gate=G ron={ron}\nD D2 0 a vf={vf} ron={ron}\nL L2 a b 200u\nD D3 b vo vf={vf} ron={ron}\nS T3 b 0 gate=G ron={ron}\nR R2 vo 0 3\nC C2 vo 0 400u\n{g}");
        for (a, b) in run(&four("0.5m", "0"), "v(vo)").iter().zip(&single) {
            assert!((a + b).abs() < 2e-3, "{a} {b}");
        }
        let v = run(&four("1m", "0.5"), "v(vo)");
        assert!(v[99] > 3.0 && v[99] < 4.3, "{}", v[99]);
        // 负载轻到电流断续：四只全关时电感两头悬空，也要算得下去。能量守恒定输出：½·L·Ipk² / T = Vo² / R
        let net = four("0.1m", "0").replace("vo 0 3", "vo 0 100");
        let c = Circuit::parse(&net).unwrap();
        let mut s = Sim::new(&c, 5e-7).unwrap();
        s.pss(200e-6, 20, 1e-9).unwrap();
        let vo = s.probe_val(c.probe_index("v(vo)").unwrap());
        let want = (0.5 * 200e-6 * 3.0f64.powi(2) / 200e-6 * 100.0).sqrt();
        assert!((vo / want - 1.0).abs() < 5e-3, "{vo} {want}");
        assert_eq!(s.stats.inductor_cuts, 0, "{:?}", s.stats);
        // 真的没有通路（去掉一只二极管）：电感两头悬空，要报出来，丢的储能是 ½·L·i²
        let net = "V V1 in 0 10\nS T2 in a gate=G ron=1m\nL L2 a b 200u\nS T3 b 0 gate=G ron=1m\nR Rv in 0 1k\nGATE G period=200u on=0 off=60u\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 5e-7).unwrap();
        s.run_until(150e-6).unwrap();
        assert_eq!(s.stats.inductor_cuts, 1, "{:?}", s.stats);
        let e = 0.5 * 200e-6 * 3.0f64.powi(2);
        assert!((s.stats.inductor_cut_j / e - 1.0).abs() < 2e-3, "{} {e}", s.stats.inductor_cut_j);
    }

    /// 整流桥全关悬空时电感里只剩反向漏电流，这时 Boost 管开通：桥臂二极管一导通就没有漏电通路了，
    /// 为这点电流让路又会把它关掉，来回翻转（以前报「找不到自洽的开关组合」）
    #[test]
    fn leakage_current_when_bridge_turns_on() {
        let c = Circuit::parse("V V1 l n 19.6
D D1 l r vf=0 ron=1u
D D2 0 l vf=0 ron=1u
D D3 n r vf=0 ron=1u
D D4 0 n vf=0 ron=1u
            L L1 r x 13.1m
S Q1 x 0 gate=G ron=1u
D D5 x o vf=0 ron=1u
C C1 o 0 100u ic=200
R R1 o 0 3400
GATE G ext
").unwrap();
        let bit = |n: &str| 1 << c.switches.iter().position(|w| w.name == n).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.s.gate_on[0] = true;
        s.s.bits = bit("Q1");
        let l = c.inductor_states().next().unwrap();
        s.s.x[l] = -19.6e-6 + 1e-12;
        s.settle().unwrap();
        assert_eq!(s.s.bits, bit("Q1") | bit("D1") | bit("D4"), "{}", c.describe_bits(s.s.bits));
        assert!(s.s.x[l].abs() < 1e-12 && s.stats.inductor_cuts == 0, "{} {:?}", s.s.x[l], s.stats);
    }

    /// 比较器：LC 振荡只在峰顶附近几个毫弧度越过门槛，子步有 1 rad 也不能漏，时刻和解析解一致；
    /// 门槛带斜坡时按当时的门槛算
    #[test]
    fn comparator_catches_ringing_peak() {
        let c = Circuit::parse("C C1 a 0 1u ic=10\nL L1 a 0 1u\nV V1 b 0 1\nS S1 b d gate=G ron=1\nR R1 d 0 1\nGATE G ext\n").unwrap();
        let k = c.probe_index("v(a)").unwrap();
        let cmp = |below, level, slope| Cmp { probe: k, below, level, slope, blank: 0, gate: 0, on: false, since: -1, fired: false };
        // ω = 1e6：v = 10·cos ωt
        for (depth, t) in [(1e-2, 0.0), (1e-4, 0.0), (1e-5, 0.0), (1e-4, 1.3e-6)] {
            let mut s = Sim::new(&c, 1e-6).unwrap();
            s.run_until(t).unwrap(); // 换个起点，子步落在别的相位上
            s.cmps = vec![cmp(true, -10.0 * (1.0 - depth), 0.0)];
            s.run_until(6e-6).unwrap();
            assert_eq!(s.tripped, Some(0), "depth {depth}");
            let want = (std::f64::consts::PI - (1.0f64 - depth).acos()) * 1e-6;
            assert!((s.s.t - want).abs() < 1e-14, "{} {want}", s.s.t);
        }
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.cmps = vec![cmp(true, 0.0, 5e6)]; // 10·cos θ = 5·θ
        s.run_until(6e-6).unwrap();
        assert_eq!(s.tripped, Some(0));
        let th = s.s.t * 1e6;
        assert!((10.0 * th.cos() - 5.0 * th).abs() < 1e-7 && th < 1.6, "{th}");
        // 够不着的门槛不触发，也不影响波形
        let (mut a, mut b) = (Sim::new(&c, 1e-6).unwrap(), Sim::new(&c, 1e-6).unwrap());
        a.cmps = vec![cmp(false, 10.001, 0.0)];
        a.run_until(1e-4).unwrap();
        b.run_until(1e-4).unwrap();
        assert!(a.tripped.is_none() && a.s.x.iter().zip(&b.s.x).all(|(x, y)| (x - y).abs() < 1e-9));
    }

    /// RC 放电：任意（非 hmax 整数倍）步长走二进制位连乘，和解析解一致
    #[test]
    fn rc_binary_powers() {
        let net = "V V1 a 0 0\nR R1 a b 1k\nC C1 b 0 1u ic=1\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-4).unwrap();
        s.run_until(3.3333e-3).unwrap();
        let vb = s.sys(s.s.bits).p.row_dot(c.probe_index("v(b)").unwrap(), &s.s.x);
        let exact = (-3.3333e-3f64 / 1e-3).exp();
        assert!((vb - exact).abs() < 1e-12, "vb={vb} exact={exact}");
    }

    /// 二极管关断时刻（半波整流 RL 负载里电流过零）求根到刻度级
    #[test]
    fn root_tick_resolution() {
        // L 放电经二极管进恒压源：i(t) = i0 − (V/L)·t，到 0 的时刻 = i0·L/V = 1e-3·... 精确可算
        let net = "V V1 a 0 10\nL L1 0 b 1m ic=2\nD D1 b a\nR R1 b 0 1meg\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-5).unwrap();
        s.rec = Some(vec![]);
        s.run_until(1e-3).unwrap();
        // 二极管导通时 v(b) = 10 V：i_L = 2 − 1e4·t，i_R = 10 µA，i_D = i_L − i_R 到 0 → t = (2 − 1e-5)/1e4
        let t_off = s.rec.as_ref().unwrap().iter().find(|r| r.kind == 1).map(|r| r.t).expect("没有二极管事件");
        let exact = (2.0 - 1e-5) / 1e4;
        assert!((t_off - exact).abs() < 1e-13, "t_off={t_off:e} exact={exact:e}");
    }

    fn probe(s: &Sim, name: &str) -> f64 {
        let k = s.c.probe_index(name).unwrap();
        s.sys(s.s.bits).p.row_dot(k, &s.s.x)
    }

    #[test]
    fn ac_source_rl_analytic() {
        // 正弦源串 RL 从 0 起：i = A/|Z|·[sin(ωt+ph−φ) − sin(ph−φ)·e^{−t/τ}]
        let (amp, f, ph_deg, r, l): (f64, f64, f64, f64, f64) = (311.0, 50.0, 30.0, 2.0, 10e-3);
        let net = format!("V V1 a 0 0 amp={amp} f={f} ph={ph_deg}\nR R1 a b {r}\nL L1 b 0 {l}\n");
        let c = Circuit::parse(&net).unwrap();
        assert_eq!(c.nu, 3);
        let mut s = Sim::new(&c, 1e-4).unwrap();
        let w = 2.0 * std::f64::consts::PI * f;
        let z = (r * r + (w * l) * (w * l)).sqrt();
        let phi = (w * l / r).atan();
        let ph = ph_deg.to_radians();
        for &t in &[1.234e-3, 0.0173, 0.4, 1.0] {
            s.run_until(t).unwrap();
            let t = s.s.t;
            let exact = amp / z * ((w * t + ph - phi).sin() - (ph - phi).sin() * (-t * r / l).exp());
            let got = probe(&s, "i(L1)");
            assert!((got - exact).abs() < 1e-9 * amp / z, "t={t} got={got} exact={exact}");
            let v = probe(&s, "v(a)");
            assert!((v - amp * (w * t + ph).sin()).abs() < 1e-9 * amp, "v(a)={v}");
        }
    }

    #[test]
    fn ac_source_cap_current() {
        // 电容直接跨在交流源上：i(V1)（从 + 端流出）= C·dv/dt = C·amp·ω·cos(ωt)，走的是约束电流那一步
        let net = "V V1 a 0 5 amp=100 f=1k\nC C1 a 0 1u\nR R1 a 0 1k\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-5).unwrap();
        s.run_until(3.3e-4).unwrap();
        let w = 2.0 * std::f64::consts::PI * 1e3;
        let t = s.s.t;
        let v = 5.0 + 100.0 * (w * t).sin();
        let exact = 1e-6 * 100.0 * w * (w * t).cos() + v / 1e3;
        let got = probe(&s, "i(V1)");
        assert!((got - exact).abs() < 1e-9, "got={got} exact={exact}");
        assert!((probe(&s, "i(C1)") - 1e-6 * 100.0 * w * (w * t).cos()).abs() < 1e-9);
    }

    #[test]
    fn ac_source_floating_cap_divider() {
        // 交流源两端各一颗电容接地（图腾柱 PFC 的零线节点就是这样）：电荷守恒 Ca·va + Cb·vb = 0，va − vb = vac
        // → vb = −vac·Ca/(Ca+Cb)。漏掉 E_dR·dy_R/dt 时 vb 会漂。
        let net = "V V1 a b 0 amp=10 f=1k\nC Ca a 0 1u\nC Cb b 0 3u\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        for &t in &[1.3e-4, 3.3e-4, 2.7e-3] {
            s.run_until(t).unwrap();
            let vac = 10.0 * (2.0 * std::f64::consts::PI * 1e3 * s.s.t).sin();
            let vb = probe(&s, "v(b)");
            assert!((vb + vac * 0.25).abs() < 1e-9, "t={t} vb={vb} exact={}", -vac * 0.25);
        }
    }

    #[test]
    fn mosfet_single_switch_reverse() {
        // 电感电流反向流过开着的 MOSFET（s→d）：single=1 时只有一个 Ron，τ = L/Ron；
        // 不加 single 时沟道 ∥ 体二极管，τ = L/(Ron/2)
        for (single, tau) in [(1, 1e-3), (0, 2e-3)] {
            let net = format!("L L1 a 0 1m ic=2\nM Q1 a 0 gate=G ron=1 rd=1 vf=0 single={single}\nGATE G period=1 on=0 off=0.999\n");
            let c = Circuit::parse(&net).unwrap();
            let mut s = Sim::new(&c, 1e-5).unwrap();
            s.run_until(1e-3).unwrap();
            let exact = 2.0 * (-s.s.t / tau).exp();
            let got = probe(&s, "i(L1)");
            assert!((got - exact).abs() < 1e-9, "single={single} got={got} exact={exact}");
        }
    }

    #[test]
    fn body_diode_parallel_channel_no_zeno() {
        // 48 V LLC 高压输入（Vin 405 V、Io 3 A）工况：体二极管与导通沟道并联（rd = ron = 1 µΩ），沟道电流反向时体二极管开通。
        // 开通事件若插值回电压 = 0 点，开通电流是负的舍入量，会原地翻转（芝诺）。
        let net = "V Vdc p 0 405
GATE GL period=4.790046417141e-06 on=2e-07 off=2.39502320857e-06
GATE GH period=4.790046417141e-06 on=2.59502320857e-06 off=0
M Qh p sw gate=GH ron=1u vf=0 rd=1u
M Ql sw 0 gate=GL ron=1u vf=0 rd=1u
R Rcsw sw csw 1m
C Csw csw 0 4.5e-10
R Rp sw x1 0.3
L Lr x1 x2 2e-05
C Cr x2 a 6.461810181272e-08
L Lm a 0 2e-04
C Cp a 0 1.5e-10
K T 4:1 a 0 s1 s2
R Rs s1 s1r 0.01
D D1 s1r op
D D2 s2 op
D D3 neg s1r
D D4 neg s2
V Vout op neg 48.1
R Rg1 s2 0 1g
R Rg2 neg 0 1g
.ic v(a)=0 v(x2)=202.5
";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 4.790046417141e-06 / 4000.0).unwrap();
        s.run_until(1e-4).unwrap();
        assert!(s.stats.diode_events > 0);
    }

    /// 全桥串联谐振：谐振腔的中间节点只接电感和电容，副边都关断时 Lr、Lm 是一个电感割集。lc = 谐振腔那几行
    fn slr(lc: &str) -> Vec<f64> {
        let net = format!("V Vg vin 0 200
GATE GA period=25u on=0 off=7u
GATE GB period=25u on=12.5u off=19.5u
M Q1 vin a gate=GA ron=50m vf=0.7 rd=20m coss=100p
M Q2 a 0 gate=GB ron=50m vf=0.7 rd=20m coss=100p
M Q3 vin b gate=GB ron=50m vf=0.7 rd=20m coss=100p
M Q4 b 0 gate=GA ron=50m vf=0.7 rd=20m coss=100p
{lc}
L Lm y b 10m
K T 4:1:1 y b s1 0 0 s2
D D1 s1 vo vf=0.5
D D2 s2 vo vf=0.5
C Co vo 0 470u
R RL vo 0 1.875
.ic v(vo)=24
");
        let c = Circuit::parse(&net).unwrap();
        // 上管开、副边都关断：必须认出 i(Lr) = i(Lm) 这条约束（漏判时 A 里冒出 1e29）
        let on = c.switches.iter().enumerate().filter(|(_, s)| s.name == "Q1.ch" || s.name == "Q4.ch").fold(0, |b, (i, _)| b | 1 << i);
        assert_eq!(c.mode(on).unwrap().cons.map(|k| k.0.r), Some(1));
        let mut s = Sim::new(&c, 25e-6 / 400.0).unwrap();
        s.run_until(103e-6).unwrap();
        ["i(Lr)", "i(Lm)", "v(vo)"].iter().map(|n| probe(&s, n)).collect()
    }

    #[test]
    fn series_resonant_tank_order_irrelevant() {
        // 同一个谐振腔，Lr、Cr 前后对调是同一个电路。以前 Lr 在前会挂住、串个小电阻会 NaN。
        let a = slr("L Lr a x 50u\nC Cr x y 50n");
        let b = slr("C Cr a x 50n\nL Lr x y 50u");
        for (p, q) in a.iter().zip(&b) {
            assert!((p - q).abs() < 1e-6 * (1.0 + q.abs()), "{a:?} {b:?}");
        }
        assert!(b[0].abs() > 0.1, "{b:?}");
        let c = slr("L Lr a x1 50u\nR Rr x1 x 1u\nC Cr x y 50n");
        for (p, q) in c.iter().zip(&b) {
            assert!((p - q).abs() < 1e-4 * (1.0 + q.abs()), "{c:?} {b:?}");
        }
    }

    #[test]
    fn pss_simultaneous_turn_off_converges() {
        // 半桥串联谐振、电流断续、没有 Coss：原边体二极管和整流管几乎同时过零。只靠牛顿时在 2e-2 和 5e-1 之间来回跳，
        // 收不收敛看舍入。
        let net = |tank: &str| format!("V Vg vin 0 400
GATE HS period=16.6667u on=0 off=4.7u
GATE LS period=16.6667u on=8.33335u off=13.03335u
M Q1 vin sw gate=HS ron=50m vf=0.7 rd=20m
M Q2 sw 0 gate=LS ron=50m vf=0.7 rd=20m
{tank}
L Lm a b 20m
C Cr b 0 10n
K T 8:1:1 a b s1 0 0 s2
D D1 s1 vo vf=0.5
D D2 s2 vo vf=0.5
C Co vo 0 470u
R RL vo 0 1.5625
.ic v(vo)=12 v(b)=200 v(sw)=200
");
        for tank in ["L Lr sw a 100u", "L Lr sw m 50u\nL Lr2 m a 50u"] {
            for warm in [5, 20, 23] {
                let c = Circuit::parse(&net(tank)).unwrap();
                let t = 16.6667e-6;
                let mut s = Sim::new(&c, t / 400.0).unwrap();
                let r = s.pss(t, warm, 1e-9).unwrap();
                assert!(r.converged, "{tank} warm={warm}: {:?}", r.history);
                let t0 = s.s.tk;
                let n = 400;
                let sum: f64 = (1..=n).map(|k| { s.run_until_tk(t0 + to_ticks(t) * k / n).unwrap(); probe(&s, "i(RL)") }).sum();
                // 瞬态跑 50 ms 的平均值 7.687 A
                assert!((sum / n as f64 - 7.687).abs() < 2e-3, "{}", sum / n as f64);
            }
        }
    }

    #[test]
    fn large_and_tiny_caps_keep_charge_accuracy() {
        // 浮地母线串 1 F 电容计电荷，同一电路里还有 200 pF 的 Coss：两种容值差 10 个数量级，计电荷那颗的电压不能丢位。
        // 等价电路换元件顺序，v(q) 应该不变；而且 1 F × Δv(q) 就是母线送出的电荷（母线送出的平均电流 × 400 V ≈ 输出功率）。
        let head = "GATE G1 period=11u on=0 off=5.2u
GATE G2 period=11u on=5.5u off=10.7u
GATE GS1 period=11u on=0.3u off=4.6u
GATE GS2 period=11u on=5.8u off=10.1u
.ic v(b)=200 v(sw)=200 v(vin)=400 v(q)=0 v(vo)=48 v(c)=48
";
        let mut el = vec!["V Vg vin q 400", "C CQ q 0 1", "M Q1 vin sw gate=G1 ron=160m vf=0.7 rd=1m coss=200p",
            "M Q2 sw 0 gate=G2 ron=160m vf=0.7 rd=1m coss=200p", "L LR sw a 23u", "L LM a b 220u", "C CR b 0 66n",
            "K T 16:4:4 a b s1 0 0 s2", "M SR1 vo s1 gate=GS2 ron=3.8m vf=0.7 rd=1m coss=2.3n",
            "M SR2 vo s2 gate=GS1 ron=3.8m vf=0.7 rd=1m coss=2.3n", "R ESR vo c 3.3m", "C Co c 0 1320u", "R RL vo 0 4.823"];
        let run = |el: &[&str]| {
            let c = Circuit::parse(&format!("{}\n{head}", el.join("\n"))).unwrap();
            let mut s = Sim::new(&c, 11e-6 / 400.0).unwrap();
            s.run_until(1.1e-3).unwrap();
            probe(&s, "v(q)")
        };
        let q1 = run(&el);
        el.reverse();
        let q2 = run(&el);
        assert!(q1.abs() > 1e-4, "{q1}");
        assert!((q1 - q2).abs() < 1e-5 * q1.abs(), "{q1} {q2}");
    }

    #[test]
    fn three_phase_rectifier_no_capacitors() {
        // 三相二极管整流桥，一颗电容都没有，输出只经 1 MΩ 接地。以前 1 MΩ 被当成断开，t = 0 就报奇异。
        // 平均值对教科书公式：3√3·Vm/π − 3ωL·Id/π（换相重叠）− 2Vf − 2Ron·Id
        for extra in ["", "R RP p m 100k\n"] {
            let net = format!("V Va a0 0 0 amp=326.6 f=50 ph=0
V Vb b0 0 0 amp=326.6 f=50 ph=-120
V Vc c0 0 0 amp=326.6 f=50 ph=120
L La a0 a 0.5m
L Lb b0 b 0.5m
L Lc c0 c 0.5m
D D1 a p vf=0.8 ron=10m
D D4 m a vf=0.8 ron=10m
D D3 b p vf=0.8 ron=10m
D D6 m b vf=0.8 ron=10m
D D5 c p vf=0.8 ron=10m
D D2 m c vf=0.8 ron=10m
L Ldc p q 10m
R RL q m 20
R Rg m 0 1meg
{extra}");
            let c = Circuit::parse(&net).unwrap();
            // 全关断：三相电流 0、直流电感电流 0（并了 100 kΩ 就有通路，少一条）
            assert_eq!(c.mode(0).unwrap().cons.map(|k| k.0.r), Some(if extra.is_empty() { 4 } else { 3 }));
            let mut s = Sim::new(&c, 2e-5).unwrap();
            s.run_until(0.1).unwrap();
            let (mut sum, n) = (0.0, 2000);
            for k in 0..n {
                s.run_until(0.1 + 0.02 * (k + 1) as f64 / n as f64).unwrap();
                sum += probe(&s, "i(Ldc)");
            }
            let id = sum / n as f64;
            let pi = std::f64::consts::PI;
            let want = (3.0 * 3f64.sqrt() * 326.6 / pi - 1.6) / (20.0 + 0.02 + 3.0 * 2.0 * pi * 50.0 * 0.5e-3 / pi);
            assert!((id / want - 1.0).abs() < 1e-3, "Id {id} 应为 {want}");
            assert_eq!(s.stats.inductor_cuts, 0);
        }
    }

    #[test]
    fn turn_off_with_only_bleed_resistors_no_zeno() {
        // 两相电源各串一颗电容，P 轨经双向开关在两相间切换。电流过零关断后 P 轨只剩 1 MΩ 泄放电阻，
        // 插值状态的舍入误差乘上它就超过关断侧容差，被翻回导通；每次又插值回同一个状态，0.49 ms 处报芝诺。
        let net = "V VA a a0 379
C CA a0 0 1 ic=0
V VB b b0 -94
C CB b0 0 1 ic=0
M QA1 p sa gate=A1 ron=65m vf=0.001 rd=1m
M QA2 a sa gate=A2 ron=65m vf=0.001 rd=1m
M QB1 p sb gate=B1 ron=65m vf=0.001 rd=1m
M QB2 b sb gate=B2 ron=65m vf=0.001 rd=1m
S SN a n gate=N ron=0.1
L Lk p t 40u
K T 1:1.1 h 0 t n
V VP bp 0 299
V VN bn 0 -299
M QH bp h gate=H ron=3m vf=0.001 rd=1m
M QL h bn gate=L ron=3m vf=0.001 rd=1m
R R1 p 0 1meg
R R2 n 0 1meg
R R3 sa 0 1meg
R R4 sb 0 1meg
R R5 h 0 1meg
.ic v(a0)=0 v(b0)=0 v(a)=379 v(b)=-94
GATE A1 period=10u on=6.69u off=2.94u
GATE A2 period=10u on=5.08u off=9.05u
GATE B1 period=10u on=1.16u off=8.54u
GATE B2 period=10u on=1.06u off=3.86u
GATE N period=1 on=0 off=1
GATE H period=10u on=0.1u off=4.9u
GATE L period=10u on=5.1u off=9.9u
";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, c.period.map_or(1e-7, |p| p / 400.0)).unwrap();
        s.run_until(1e-3).unwrap();
        assert!(s.stats.diode_events > 0);
    }

    /// 半桥 LLC 开环小电路（400 V → 12 V、100 kHz、死区 300 ns、源内阻 0.5 Ω；独立脚本用同一电路算参照值）。
    const LLC_NET: &str = "V Vdc p0 0 400
R Rs p0 p 0.5
R RinL p lt 1m
M FETD lt hb gate=GH ron=0.1 rd=0.1 vf=0 single=1
M FETD1 hb 0 gate=GL ron=0.1 rd=0.1 vf=0 single=1
C C3 lt hb 150p
C C4 hb 0 150p
L Lr hb a 75u
L Lm a b 375u
C Cr b 0 33n
K Tr 16:1:1 a b s1 vo vo s2
D D1 0 s1 vf=0.5
D D2 0 s2 vf=0.5
R ESRo vo co 2m
C Co co 0 3000u
R RL vo 0 0.6
GATE GH period=10u on=0.15u off=4.85u
GATE GL period=10u on=5.15u off=9.85u
.probe iLr = i(Lr)
.probe iLm = i(Lm)
.probe vCr = v(b)
.probe vCo = v(co)
.period 10u
";

    #[test]
    fn llc_steady_state_independent_of_hmax() {
        // 用独立实现对照查出过的 bug：两只整流管都关（Lr、Lm 串联，指数 2）时约束残差会漂到几 nA，
        // 死区门极事件里 settle 把它当成「电感电流无处可去」开通 D1 让路——D1 其实还反偏 ~1.3 ns。
        // 子步越大残差越大、越容易触发，稳态被输出电容慢模态放大：hmax 200 ns 时 vCo +616 ppm、iLr −0.15 %；
        // 修好后各 hmax 的稳态和独立实现（scipy expm）一致。
        let c = Circuit::parse(LLC_NET).unwrap();
        let p = 1e-5;
        let mut got = vec![];
        for h in [p / 4000.0, 2e-7, 1e-6] {
            let mut s = Sim::new(&c, h).unwrap();
            let r = s.pss(p, 300, 1e-11).unwrap();
            assert!(r.converged && r.residual < 1e-9, "hmax={h} 稳态没收敛 {r:?}");
            got.push(["iLr", "iLm", "vCr", "vCo"].map(|k| probe(&s, k)));
        }
        // 参照（scipy 独立实现，语义 A）周期起点状态：iLr −1.22346889、iLm −1.27599429、vCr 99.9281473、vCo 12.0282930
        let refv = [-1.22346889, -1.27599429, 99.9281473, 12.0282930];
        let scale = [5.0, 5.0, 400.0, 30.0];
        for g in &got {
            for k in 0..4 {
                assert!((g[k] - refv[k]).abs() / scale[k] < 1e-5, "got={g:?} ref={refv:?}");
            }
        }
    }

    /// 「开通让路」只给物理量级的约束残差；积分漂移量级（相对 ~1e-8）的残差直接投影（磁链守恒）。
    /// 修正前门槛 1e-9 把 LLC 谐振腔几 nA 的漂移当成「电流无处可去」，提前开通反偏的 D1（vCo +616 ppm）。
    /// expm 平衡后小电路的漂移已不到 1e-9，llc_steady_state_independent_of_hmax 单独挡不住门槛回退，
    /// 这里直接注入残差：OHMSEEK_YIELD_RESID=1e-9 时本测试失败。
    #[test]
    fn yield_ignores_drift_residual() {
        // D1 关断（反偏 5 V）时 L1、L2 串联 = 电感割集（指数 2），约束 i(L1) = i(L2)；i(L2) − i(L1) > 0 时 D1 可让路
        for (d, want_on) in [(1e-8, false), (0.5, true)] {
            let net = format!("V V1 a 0 10\nL L1 a b 1m ic=1\nL L2 b 0 1m ic={}\nD D1 0 b\n", 1.0 + d);
            let c = Circuit::parse(&net).unwrap();
            let s = Sim::new(&c, 1e-6).unwrap();
            assert_eq!(s.s.bits & 1 == 1, want_on, "残差 {d}：D1 导通 = {}", s.s.bits & 1);
            if !want_on {
                // 投影：等电感 → 两边各取平均
                for nm in ["i(L1)", "i(L2)"] {
                    let i = probe(&s, nm);
                    assert!((i - (1.0 + d / 2.0)).abs() < 1e-12, "{nm}={i}");
                }
            }
        }
    }

    /// LLC_NET 阻抗整体缩小 k 倍（R、L ÷ k，C × k）：电压不变、电流 × k，物理上完全等价。
    fn llc_scaled(k: f64) -> String {
        format!("V Vdc p0 0 400
R Rs p0 p {}
R RinL p lt {}
M FETD lt hb gate=GH ron={r} rd={r} vf=0 single=1
M FETD1 hb 0 gate=GL ron={r} rd={r} vf=0 single=1
C C3 lt hb {cs}
C C4 hb 0 {cs}
L Lr hb a {}
L Lm a b {}
C Cr b 0 {}
K Tr 16:1:1 a b s1 vo vo s2
D D1 0 s1 vf=0.5
D D2 0 s2 vf=0.5
R ESRo vo co {}
C Co co 0 {}
R RL vo 0 {}
GATE GH period=10u on=0.15u off=4.85u
GATE GL period=10u on=5.15u off=9.85u
.probe iLr = i(Lr)
.probe iLm = i(Lm)
.probe vCr = v(b)
.probe vCo = v(co)
", 0.5 / k, 1e-3 / k, 75e-6 / k, 375e-6 / k, 33e-9 * k, 2e-3 / k, 3000e-6 * k, 0.6 / k, r = 0.1 / k, cs = 150e-12 * k)
    }

    #[test]
    fn llc_impedance_scale_invariant() {
        // 换流判据曾用绝对门槛（settle 保留带 1e-6 A），k ≥ 50（原边几十安，48 V / 3 kW 量级）
        // 时整流管刚开通的漂移电流 −1.2e-6 A 超出保留带，settle 来回翻转报错。判据改成按量级的相对门槛后
        // 各 k 的稳态（电流 ÷ k）应和 k = 1 一致。
        let p = 1e-5;
        let mut base: Option<[f64; 4]> = None;
        // k = 1000 以前在 [FETD.ch] 组合报「方程奇异」（零空间门槛低于 Jacobi 舍入）
        for (k, h) in [(1.0, 2e-7), (50.0, 2e-7), (100.0, 2e-7), (300.0, 2e-7), (1000.0, 2e-7), (1000.0, 1e-6), (3000.0, 2e-7)] {
            let c = Circuit::parse(&llc_scaled(k)).unwrap();
            let mut s = Sim::new(&c, h).unwrap();
            let r = s.pss(p, 300, 1e-11).unwrap_or_else(|e| panic!("k={k} hmax={h}：{e}"));
            assert!(r.converged && r.residual < 1e-9, "k={k} hmax={h} 稳态没收敛 {r:?}");
            let v = [probe(&s, "iLr") / k, probe(&s, "iLm") / k, probe(&s, "vCr"), probe(&s, "vCo")];
            let b = *base.get_or_insert(v);
            let scale = [5.0, 5.0, 400.0, 30.0];
            for j in 0..4 {
                assert!((v[j] - b[j]).abs() / scale[j] < 1e-7, "k={k} hmax={h} got={v:?} k=1：{b:?}");
            }
        }
    }

    /// 芝诺推断：settle 接受的状态在 diode_cands 里不能算事件。修前保留带里的贴零负电流
    /// （settle 留着导通）会被候选判据（−1e-12 A）当成越界，root 起点已在界外、返回 +1 刻度，
    /// 翻转后 settle 又翻回来，每圈只走 1 刻度。
    #[test]
    fn settle_and_cands_agree_on_keep_band() {
        // D1 关断时 L1、L2 串联（电感割集），v(b) = 5 V 正偏 → 初始化时 D1 开通，i(D1) = i(L1) − i(L2) = 0
        let net = "V V1 a 0 10\nL L1 a b 1m ic=1\nL L2 b 0 1m ic=1\nD D1 b 0\n";
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        let bits = s.s.bits;
        assert_eq!(bits & 1, 1);
        // 注入积分漂移量级的负电流：i(L2) += 5e-7 → i(D1) = −5e-7 A（关掉会正偏 5 V，应留在保留带里）
        let nx = s.s.x.len();
        let k = c.probe_index("i(L2)").unwrap();
        let row = &s.sys(bits).p.a[k * nx..(k + 1) * nx];
        let j = (0..nx).find(|&j| row[j] == 1.0 && (0..nx).all(|q| q == j || row[q] == 0.0)).expect("i(L2) 是状态");
        s.s.x[j] += 5e-7;
        let x = s.s.x.clone();
        assert!((probe(&s, "i(D1)") + 5e-7).abs() < 1e-12);
        assert_eq!(s.diode_viol(bits, 0, true, &x), 0.0, "保留带内应算自洽");
        assert!(s.diode_cands(bits, &x).is_empty(), "settle 接受的状态被当成事件");
        s.settle().unwrap();
        assert_eq!(s.s.bits, bits);
        s.run_until(2e-5).unwrap();
        assert!(probe(&s, "i(D1)") > 0.0);
    }

    /// 阻值跨度 1e15 以上的正常电路不能报「方程奇异」（solve 先行列平衡再判主元）
    #[test]
    fn wide_resistance_span() {
        // 1 µΩ 接源的代数节点 + 只经 1 GΩ 的代数节点
        let c = Circuit::parse("V V1 a 0 1\nR R1 a d 1u\nR R2 d b 1k\nC C1 b 0 1u\nR R3 b c 1g\nR R4 c 0 1g\n").unwrap();
        let mut s = Sim::new(&c, 1e-4).unwrap();
        s.run_until(1e-3).unwrap();
        let (rs, rl) = (1e3 + 1e-6, 2e9);
        let tau = 1e-6 * rs * rl / (rs + rl);
        let vb = rl / (rs + rl) * (1.0 - (-s.s.t / tau).exp());
        assert!((probe(&s, "v(b)") - vb).abs() < 1e-9, "v(b)={} 解析 {vb}", probe(&s, "v(b)"));
        // 1 nΩ 电流表 + 1 MΩ 分压
        let c = Circuit::parse("V V1 a 0 10\nR R1 a b 1k\nC C1 b 0 1u\nR Ramm b x 1n\nR Rd1 x m 1meg\nR Rd2 m 0 1meg\n").unwrap();
        let mut s = Sim::new(&c, 1e-4).unwrap();
        s.run_until(1e-3).unwrap();
        assert!((probe(&s, "v(m)") - probe(&s, "v(b)") / 2.0).abs() < 1e-9);
        // 10 pΩ 串在电感支路上
        let c = Circuit::parse("V V1 a 0 10\nL L1 a b 1m\nR Ramm b x 10p\nR RL x 0 1\nR Rd1 x m 1meg\nR Rd2 m 0 1meg\n").unwrap();
        let mut s = Sim::new(&c, 1e-4).unwrap();
        s.run_until(1e-3).unwrap();
        let r = 1.0 / (1.0 + 1.0 / 2e6) + 1e-11;
        let il = 10.0 / r * (1.0 - (-s.s.t * r / 1e-3).exp());
        // 节点 x 的 KCL 里 1e11 S 和 5e-7 S 相差 1e17 倍，超过双精度：2 MΩ 支路的 5e-7 相对影响本来就分辨不出，
        // 实测相对差 4e-7，这里只要求不报错、到 1e-6
        assert!((probe(&s, "i(L1)") - il).abs() < 1e-6 * il, "i(L1)={} 解析 {il}", probe(&s, "i(L1)"));
    }

    /// 指数 2 判零空间门槛低于 Jacobi 舍入时，真割集找不到零空间向量，报「方程奇异」
    #[test]
    fn index2_cutset_found() {
        // 只有一颗 single=1 MOSFET 给电感续流：门极关断时沟道断开，电感电流转体二极管（ron = rd = 1 Ω，τ 不变）
        let c = Circuit::parse("L L1 b 0 1m ic=2\nM Q2 b 0 gate=G ron=1 rd=1 vf=0 single=1\nGATE G period=10u on=0 off=9u\n").unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        s.run_until(2e-5).unwrap();
        let exact = 2.0 * (-s.s.t / 1e-3).exp();
        assert!((probe(&s, "i(L1)") - exact).abs() < 1e-9, "i(L1)={} 解析 {exact}", probe(&s, "i(L1)"));
        // 无 Coss 同步 buck 带死区（死区里电感电流转体二极管）跑 10 个周期
        for single in [0, 1] {
            let net = format!("V Vin vin 0 48\nM Q1 vin sw gate=GH ron=10m rd=10m vf=0.7 single={single}\n\
                M Q2 sw 0 gate=GL ron=10m rd=10m vf=0.7 single={single}\nL L1 sw vo 10u ic=5\nC Co vo 0 47u ic=12\nR RL vo 0 2.4\n\
                GATE GH period=10u on=0 off=2.4u\nGATE GL period=10u on=2.6u off=9.8u\n");
            let c = Circuit::parse(&net).unwrap();
            let mut s = Sim::new(&c, 1e-7).unwrap();
            s.run_until(1e-4).unwrap_or_else(|e| panic!("single={single}：{e}"));
            let vo = probe(&s, "v(vo)");
            assert!(vo > 0.0 && vo < 48.0, "single={single} v(vo)={vo}");
        }
    }

    /// 电容全落在约束方向（浮空副边直接挂电容）时，零空间块只剩舍入噪声，不能当成状态
    #[test]
    fn cap_only_in_constraint_direction() {
        let c = Circuit::parse("V V1 p 0 400\nK T 3:1 p 0 s1 s2\nC Co s1 s2 1u\nR RL s1 s2 10\nR Rg s2 0 1k\n").unwrap();
        let mut s = Sim::new(&c, 1e-6).unwrap();
        for t in [0.0, 1e-4] {
            s.run_until(t).unwrap();
            assert!((probe(&s, "i(V1)").abs() - 400.0 / 3.0 / 10.0 / 3.0).abs() < 1e-9, "t={t} i(V1)={}", probe(&s, "i(V1)"));
            assert!(probe(&s, "v(s2)").abs() < 1e-9, "t={t} v(s2)={}", probe(&s, "v(s2)"));
        }
    }

    /// 让路门槛按约束行自己的量级：1000 A 电感上 1e-5 A（相对 1e-8）的漂移也只投影，不开通二极管
    #[test]
    fn yield_threshold_relative() {
        let net = "V V1 a 0 10\nL L1 a b 1m ic=1000\nL L2 b 0 1m ic=1000.00001\nD D1 0 b\n";
        let c = Circuit::parse(net).unwrap();
        let s = Sim::new(&c, 1e-6).unwrap();
        assert_eq!(s.s.bits & 1, 0, "漂移级残差被当成让路");
    }

    #[test]
    fn expm_input_column_balanced() {
        // PFC+LLC 级联里 PFC 电感电流 +0.14 % 的根因：交流源幅值在 A 的增广输入列里，源上挂 10 mΩ + 5 nF 时这一列 ~6e12，
        // 不平衡的缩放平方多平方几次，舍入进了母线电容慢模态（级联里等效 ~0.7 W 虚假损耗）。expm 先平衡后修好。
        // 参照值：独立脚本（手写方程 + mpmath 60 位一步到位）。修前 hmax 200 ns 差 −1.3e-5 V，1 µs 差 +4.9e-5 V。
        let net = "V Vac acl 0 0 amp=311.12698372208087 f=50\nR R3 acl cn 10e-3\nC Coss3 cn 0 5e-9\nR ESR1 acl l1 0.05\n\
                   L L1 l1 vb 1e-3\nR ESR vb cb 0.5\nC C1 cb 0 470e-6\nR RL vb 0 300\n";
        let c = Circuit::parse(net).unwrap();
        for h in [2e-7, 1e-6] {
            let mut s = Sim::new(&c, h).unwrap();
            s.run_until(0.02).unwrap();
            let v = probe(&s, "v(cb)");
            let i = probe(&s, "i(L1)");
            assert!((v - -27.9506303115962).abs() < 2e-6, "hmax={h} vC1={v}");
            assert!((i - 47.9866733229758).abs() < 5e-6, "hmax={h} iL={i}");
        }
    }

    /// 跑到 t_end，返回 (二极管事件时刻, 结束时各探针值)
    fn run_events(net: &str, hmax: f64, t_end: f64, probes: &[&str]) -> (Vec<f64>, Vec<f64>) {
        let c = Circuit::parse(net).unwrap();
        let mut s = Sim::new(&c, hmax).unwrap();
        s.rec = Some(vec![]);
        s.run_until(t_end).unwrap();
        let ev: Vec<f64> = s.rec.as_ref().unwrap().iter().filter(|r| r.kind == 1).map(|r| r.t).collect();
        let vals = probes.iter().map(|p| probe(&s, p)).collect();
        (ev, vals)
    }

    /// 无阻尼 LC，v(a) = −cos ωt，D1 在 v(a) > 0.5 时导通（首次 ωt = 2π/3）。子步 10.5 个谐振周期、终点在界外时，
    /// 判据在子步里出界又回来好几次，按位二分只保证找到「某个」根，以前跳过了前 10 次导通。
    #[test]
    fn root_finds_earliest_of_multiple_crossings() {
        let net = "L L1 a 0 1m\nC C1 a 0 1u ic=-1\nD D1 a k vf=0\nV Vk k 0 0.5\n";
        let t_end = 2.5e-3;
        let (ev_ref, v_ref) = run_events(net, 1e-6, t_end, &["i(L1)", "v(a)"]);
        let (ev, v) = run_events(net, 2.0865e-3, t_end, &["i(L1)", "v(a)"]);
        let t1 = (2.0 * std::f64::consts::PI / 3.0) * (1e-3f64 * 1e-6).sqrt();
        assert!((ev_ref[0] - t1).abs() < 1e-12, "参考首个事件 {:e}，解析 {t1:e}", ev_ref[0]);
        assert_eq!(ev.len(), ev_ref.len(), "事件数：大步长 {} 参考 {}（首个 {:e}）", ev.len(), ev_ref.len(), ev[0]);
        let dt = ev.iter().zip(&ev_ref).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        assert!(dt < 1e-12, "事件时刻最大差 {dt:e}");
        for (a, b) in v.iter().zip(&v_ref) {
            assert!((a - b).abs() < 1e-9 * b.abs().max(1.0), "终值 {a} 参考 {b}");
        }
    }

    /// 两个独立 LC 槽：A 在 30 µs 导通、54.8 µs 关断，B 在 90 µs 导通。hmax = 100 µs 时子步终点只有 B 越界，
    /// A 的整个导通脉冲落在同一子步里，以前没人查，A 槽状态静默算错。
    #[test]
    fn pulse_of_other_diode_inside_step_with_candidate() {
        let net = "L LA a 0 205.18u\nC CA a 0 1u ic=-1\nD DA a ka vf=0\nV VA ka 0 0.5\n\
                   L LB b 0 1.847m\nC CB b 0 1u ic=-1\nD DB b kb vf=0\nV VB kb 0 0.5\n";
        let pr = ["i(LA)", "v(a)", "i(LB)", "v(b)"];
        for t_end in [9.5e-5, 4e-4] {
            let (ev_ref, v_ref) = run_events(net, 1e-6, t_end, &pr);
            let (ev, v) = run_events(net, 1e-4, t_end, &pr);
            assert_eq!(ev.len(), ev_ref.len(), "t_end={t_end:e} 事件 {ev:?} 参考 {ev_ref:?}");
            let dt = ev.iter().zip(&ev_ref).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            assert!(dt < 1e-12, "事件时刻最大差 {dt:e}");
            for (a, b) in v.iter().zip(&v_ref) {
                assert!((a - b).abs() < 1e-9 * b.abs().max(1e-2), "t_end={t_end:e} 终值 {a} 参考 {b}");
            }
        }
    }

    /// 子步本身已比谐振周期短（ω_A·h = 0.9 rad），但 A 槽只在峰顶附近 0.28 rad 越界（v(a) > 0.99），
    /// 整个脉冲落在 B 终点越界的那个子步 [2.7, 3.6] rad 里：有候选时也要查 [0, τ] 里别的二极管
    #[test]
    fn short_pulse_inside_step_ending_in_other_event() {
        let w_a = 1.0 / (1e-3f64 * 1e-6).sqrt();
        let net = "L LA a 0 1m\nC CA a 0 1u ic=-1\nD DA a ka vf=0\nV VA ka 0 0.99\n\
                   L LB b 0 2.714m\nC CB b 0 1u ic=-1\nD DB b kb vf=0\nV VB kb 0 0.5\n";
        let pr = ["i(LA)", "v(a)", "i(LB)", "v(b)"];
        let t_end = 2e-4;
        let (ev_ref, v_ref) = run_events(net, 1e-7, t_end, &pr);
        let (ev, v) = run_events(net, 0.9 / w_a, t_end, &pr);
        assert!((ev_ref[0] * w_a - (std::f64::consts::PI - 0.99f64.acos())).abs() < 1e-6, "参考 {ev_ref:?}");
        assert_eq!(ev.len(), ev_ref.len(), "事件 {ev:?} 参考 {ev_ref:?}");
        let dt = ev.iter().zip(&ev_ref).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        assert!(dt < 1e-12, "事件时刻最大差 {dt:e}");
        for (a, b) in v.iter().zip(&v_ref) {
            assert!((a - b).abs() < 1e-9 * b.abs().max(1e-2), "终值 {a} 参考 {b}");
        }
    }
}
