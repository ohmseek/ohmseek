// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司
//! 电网侧对地悬空：EMI 滤波接整流桥，只经两只电感接出去，「两只电感电流之和为 0」是每个开关组合都有的约束。

use ohmseek::circuit::Circuit;
use ohmseek::sim::Sim;

const NET: &str = "
V Vg gp gn 0 amp=170 f=50
R R1 fp gp 0.01
C C1 fp cm 2.2n
C C2 cm gn 2.2n
C C3 fp gn 220n
R R2 fp rm 220k
R R3 rm gn 220k
L L1 fp ap 0.11m
L L2 an gn 0.11m
D D1 ap r vf=0 ron=1u
D D2 0 ap vf=0 ron=1u
D D3 an r vf=0 ron=1u
D D4 0 an vf=0 ron=1u
L L3 r x 700u
GATE G period=10u on=1u off=3u
M Q x 0 gate=G ron=1u vf=0 rd=1u
D D5 x o vf=0 ron=1u
C Co o 0 360u ic=300
R Ro o 0 500
.probe vgp = v(gp)
.probe icm = i(L1) - i(L2)
";

#[test]
fn grid_side_behind_two_inductors() {
    let c = Circuit::parse(NET).unwrap();
    let mut s = Sim::new(&c, 1e-6).unwrap();
    let (kv, ki) = (c.probe_index("vgp").unwrap(), c.probe_index("icm").unwrap());
    for k in 1..=400 {
        s.run_until(k as f64 * 5e-6).unwrap();
        let (v, i) = (s.probe_val(kv), s.probe_val(ki));
        // 桥通着时电网侧被钳在母线和地之间，全关时靠漏电定位，都在母线电压以内
        assert!(v.abs() < 320.0, "t={} v(gp)={v}", s.s.t);
        assert!(i.abs() < 1e-9, "t={} i(L1)-i(L2)={i}", s.s.t);
    }
}
