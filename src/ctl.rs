// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 外部控制：离散控制器（采样 → 计算 → 给外部门极排边沿），相当于板上 DSP 的控制中断。
//!
//! 时序约定（先采样、后动作）：
//! - 仿真走到采样刻度 ts 停下（ts 时刻的二极管事件已处理，ts 时刻排好的门极边沿还没执行）；
//! - 控制器读测量（`Sim::probe_val`）、更新内部状态、用 `Sim::schedule` 排边沿（刻度 ≥ ts）；
//! - 继续仿真，ts 时刻的边沿先执行。
//!
//! PWM 比较在控制器里算成边沿刻度（载波是分段线性的，交点解析可求），不需要仿真器为载波设事件。

use crate::sim::{to_ticks, Sim};

pub trait Controller {
    /// 下一个采样刻度；`i64::MAX` = 不再采样
    fn next_sample(&self) -> i64;
    /// 采样时刻调用
    fn step(&mut self, sim: &mut Sim) -> Result<(), String>;
    /// 比较器 k（`Sim::cmps` 的下标）触发时调用，仿真停在触发的那个刻度。不设比较器的控制器用不到
    fn trip(&mut self, _sim: &mut Sim, _k: usize) {}
}

/// 带控制器跑到 t_end（刻度）
pub fn run_controlled<C: Controller + ?Sized>(sim: &mut Sim, ctl: &mut C, end: i64) -> Result<(), String> {
    if end > crate::sim::MAX_TICKS {
        return Err(tr!("结束刻度 {end} 超出上限（{:.0} s）", "end tick {end} is beyond the limit ({:.0} s)", crate::sim::t_max()));
    }
    loop {
        let ts = ctl.next_sample();
        if ts < sim.s.tk {
            return Err(tr!("控制器采样刻度 {ts} 早于当前刻度 {}（next_sample 没往前走）", "controller sample tick {ts} is before the current tick {} (next_sample did not advance)", sim.s.tk));
        }
        sim.run_until_tk(ts.min(end))?;
        if let Some(k) = sim.tripped.take() {
            ctl.trip(sim, k); // 可能把下一次 step 提前，重新看
            continue;
        }
        if ts > end {
            return Ok(());
        }
        let before = sim.s.tk;
        ctl.step(sim)?;
        if ctl.next_sample() <= before {
            return Err(tr!("控制器 step 之后 next_sample 没往前走（刻度 {before}）", "next_sample did not advance after the controller step (tick {before})"));
        }
    }
}

/// 带控制器跑到 `tend` 秒；给了 `win` 就把这段时间里每次开关动作边算边写进文件，返回写了多少行。
/// 中途出错时已经算好的行也写完
pub fn run_traced<C: Controller + ?Sized>(sim: &mut Sim, ctl: &mut C, tend: f64, win: Option<((f64, f64), crate::trace::Sink)>) -> Result<Option<crate::table::Saved>, String> {
    let mut rows = None;
    if let Some(((a, b), sink)) = win {
        run_controlled(sim, ctl, to_ticks(a))?;
        sim.record_to(sink);
        let r = run_controlled(sim, ctl, to_ticks(b));
        let n = sim.record_end();
        r?;
        rows = n?;
    }
    run_controlled(sim, ctl, to_ticks(tend))?;
    Ok(rows)
}

/// 固定频率采样时钟（刻度整数，长仿真不漂）
#[derive(Clone, Debug)]
pub struct Clock {
    pub period: i64,
    pub next: i64,
}

impl Clock {
    pub fn new(period_s: f64, first_s: f64) -> Self {
        Clock { period: to_ticks(period_s), next: to_ticks(first_s) }
    }
    pub fn tick(&mut self) {
        // 饱和：接近 i64 上限时不回绕成负数（i64::MAX 永远到不了，等于不再采样）
        self.next = self.next.saturating_add(self.period);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::circuit::Circuit;

    const BUCK: &str = "V Vin vin 0 12
S S1 vin sw gate=G ron=10m
D D1 0 sw
C Csw sw 0 1n
L L1 sw vo 22u
C C1 vo 0 47u
R R1 vo 0 2
";

    /// 每 10 µs 采样一次，排「开 → 4 µs 后关」——应和周期门极逐位一致
    struct FixedDuty {
        clk: Clock,
        on: i64,
        g: usize,
    }

    impl Controller for FixedDuty {
        fn next_sample(&self) -> i64 {
            self.clk.next
        }
        fn step(&mut self, sim: &mut Sim) -> Result<(), String> {
            let t = self.clk.next;
            sim.schedule(self.g, t, true);
            sim.schedule(self.g, t + self.on, false);
            self.clk.tick();
            Ok(())
        }
    }

    #[test]
    fn ext_gate_matches_periodic() {
        let c1 = Circuit::parse(&format!("{BUCK}GATE G period=10u on=0 off=4u\n")).unwrap();
        let mut s1 = Sim::new(&c1, 1e-6).unwrap();
        s1.run_until(1e-3).unwrap();

        let c2 = Circuit::parse(&format!("{BUCK}GATE G ext\n")).unwrap();
        let mut s2 = Sim::new(&c2, 1e-6).unwrap();
        let g = s2.gate_index("G").unwrap();
        let mut ctl = FixedDuty { clk: Clock::new(10e-6, 0.0), on: to_ticks(4e-6), g };
        run_controlled(&mut s2, &mut ctl, to_ticks(1e-3)).unwrap();

        assert_eq!(s1.s.tk, s2.s.tk);
        // 外部门极 t = 0 的开通是一次事件（周期门极初始就是开的）
        assert_eq!(s1.stats.gate_events + 1, s2.stats.gate_events);
        assert_eq!(s1.stats.diode_events, s2.stats.diode_events);
        for (a, b) in s1.s.x.iter().zip(&s2.s.x) {
            assert!((a - b).abs() <= 1e-12 * a.abs().max(1.0), "{a} vs {b}");
        }
        // 降压比大致对：Vo ≈ 0.4 × 12（还在起机过程中，只查量级）
        let vo = s2.probe_val(c2.probe_index("v(vo)").unwrap());
        assert!(vo > 2.0 && vo < 8.0, "vo={vo}");
    }

    /// 采样时读到的值 = 该刻度的状态（不含当刻门极动作）
    #[test]
    fn sample_before_switch() {
        let c = Circuit::parse("V V1 a 0 1\nS S1 a b gate=G ron=1\nR R1 b 0 1\nC C1 b 0 1u\nGATE G ext\n").unwrap();
        let mut s = Sim::new(&c, 1e-7).unwrap();
        let g = s.gate_index("G").unwrap();
        let k = c.probe_index("v(b)").unwrap();
        s.schedule(g, to_ticks(1e-6), true);
        s.run_until_tk(to_ticks(1e-6)).unwrap();
        assert!(s.probe_val(k).abs() < 1e-15, "开关还没合上");
        s.run_until_tk(to_ticks(2e-6)).unwrap();
        // 戴维南 0.5 V / 0.5 Ω，τ = 0.5 µs：v = 0.5·(1 − e^{−t/τ})，t = 实际走过的刻度时间
        let dt = crate::sim::from_ticks(to_ticks(2e-6) - to_ticks(1e-6));
        let v = s.probe_val(k);
        let exact = 0.5 * (1.0 - (-dt / 0.5e-6).exp());
        assert!((v - exact).abs() < 1e-12, "v={v} exact={exact}");
        s.cancel_from(g, 0);
        assert_eq!(s.s.next_edge[g].0, i64::MAX);
    }
}
