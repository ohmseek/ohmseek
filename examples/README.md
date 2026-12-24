# 例子 / Examples

每个例子一个网表（`.cir`）和一份电路图布局（`.layout`），闭环的另有一份 C 控制代码（`.c`）。在 Ohmseek 所在目录运行表里的命令，双击生成的网页看电路图和波形。

Each example is a netlist (`.cir`) with a schematic layout (`.layout`); closed-loop ones also have control code in C (`.c`). Run the command from the Ohmseek folder and open the HTML page it writes.

「核对」一列是自动测试里和手算公式比对的量（`tests/examples.rs`）。 / The "Checked" column lists what the automatic tests compare with a hand formula.

## 直流变换 / DC-DC

| 例子 / Example | 核对 / Checked | 命令 / Command |
|---|---|---|
| [boost](dcdc/boost.cir)<br>Boost 升压 12 V → 24 V / 1 A，200 kHz，占空比 50 %，连续导通<br>Boost converter, 12 V to 24 V / 1 A, 200 kHz, 50 % duty, continuous conduction | `Vo` 平均 / mean = `Vin/(1-D) - Vf`<br>`iL` 峰峰 / p-p = `Vin*D*T/L` | `ohmseek examples/dcdc/boost.cir --pss --record 3 --out boost.csv --html boost.html` |
| [buck_boost](dcdc/buck_boost.cir)<br>反极性 Buck-Boost 12 V → -12 V / 1 A，200 kHz<br>Inverting buck-boost, 12 V to -12 V / 1 A, 200 kHz | `Vo` 平均 / mean = `-(Vin*D/(1-D) - Vf)` | `ohmseek examples/dcdc/buck_boost.cir --pss --record 3 --out buck_boost.csv --html buck_boost.html` |
| [cuk](dcdc/cuk.cir)<br>Cuk 变换器 12 V → -18 V / 1 A，200 kHz，占空比 60 %：输入和输出电流都连续<br>Cuk converter, 12 V to -18 V / 1 A, 200 kHz, 60 % duty; both input and output currents are continuous | `Vo` 平均 / mean = `-(Vin*D/(1-D) - Vf)`<br>`VC1` 平均 / mean = `Vin - Vo` | `ohmseek examples/dcdc/cuk.cir --pss --record 3 --out cuk.csv --html cuk.html` |
| [sepic](dcdc/sepic.cir)<br>SEPIC 12 V → 12 V / 1 A，200 kHz：输出不反极性，可升可降<br>SEPIC, 12 V to 12 V / 1 A, 200 kHz: non-inverting, steps up or down | `Vo` 平均 / mean = `Vin*D/(1-D) - Vf`<br>`VC1` 平均 / mean = `Vin` | `ohmseek examples/dcdc/sepic.cir --pss --record 3 --out sepic.csv --html sepic.html` |
| [flyback](dcdc/flyback.cir)<br>反激 48 V → 12 V / 2 A，100 kHz，匝比 4:1，占空比 50 %（没有算漏感）<br>Flyback, 48 V to 12 V / 2 A, 100 kHz, turns ratio 4:1, 50 % duty (no leakage inductance) | `Vo` 平均 / mean = `Vin/n*D/(1-D) - Vf`<br>`Vds` 最大 / max = `Vin + n*(Vo+Vf)` | `ohmseek examples/dcdc/flyback.cir --pss --record 3 --out flyback.csv --html flyback.html` |
| [forward](dcdc/forward.cir)<br>单管正激 48 V → 12 V / 5 A，100 kHz，带去磁绕组（第三个绕组把励磁电流送回输入）<br>Single-switch forward converter, 48 V to 12 V / 5 A, 100 kHz; a third winding returns the magnetizing current to the input | `Vo` 平均 / mean = `D*Vin*Ns/Np - Vf`<br>`Vds` 最大 / max = `2*Vin + Vf` | `ohmseek examples/dcdc/forward.cir --pss --record 3 --out forward.csv --html forward.html` |
| [watkins_johnson](dcdc/watkins_johnson.cir)<br>Watkins-Johnson 变换器 24 V → 12 V / 2 A，100 kHz：耦合电感在关断时把能量送回输入；占空比低于 50 % 时输出反极性<br>Watkins-Johnson converter, 24 V to 12 V / 2 A, 100 kHz: the coupled inductor returns energy to the input while the switch is off; below 50 % duty the output polarity reverses | `Vo` 平均 / mean = `Vin - (Vin+Vf)*(1-D)/D` | `ohmseek examples/dcdc/watkins_johnson.cir --pss --record 3 --out watkins_johnson.csv --html watkins_johnson.html` |
| [multiphase_buck](dcdc/multiphase_buck.cir)<br>四相交错同步 Buck 12 V → 1.75 V / 78 A，每相 500 kHz、相差 90°：各相纹波错开，输出电流纹波小很多<br>Four-phase interleaved synchronous buck, 12 V to 1.75 V / 78 A, 500 kHz per phase, 90 degrees apart: the phase ripples largely cancel at the output | `Vo` 平均 / mean = `D*Vin - drops`<br>`iSum` 峰峰 / p-p = `Vo*(1-4*D)*T/L` | `ohmseek examples/dcdc/multiphase_buck.cir --pss --record 3 --out multiphase_buck.csv --html multiphase_buck.html` |
| [three_level_buck](dcdc/three_level_buck.cir)<br>飞跨电容三电平 Buck 400 V → 160 V / 10 A，每管 100 kHz：每只管子只承受一半母线电压，电感看到 200 kHz<br>Three-level flying-capacitor buck, 400 V to 160 V / 10 A, 100 kHz per switch: each switch blocks half the bus and the inductor sees 200 kHz | `Vo` 平均 / mean = `D*Vin`<br>`Vcf` 平均 / mean = `Vin/2` | `ohmseek examples/dcdc/three_level_buck.cir --pss --record 3 --out three_level_buck.csv --html three_level_buck.html` |
| [series_capacitor_buck](dcdc/series_capacitor_buck.cir)<br>串联电容两相 Buck 48 V → 4.8 V / 20 A，500 kHz：串联电容分掉一半输入电压，两相自动均流<br>Two-phase series-capacitor buck, 48 V to 4.8 V / 20 A, 500 kHz: the series capacitor takes half the input voltage and the two phases share current by themselves | `Vo` 平均 / mean = `D*Vin/2 - drops`<br>`Vcs` 平均 / mean = `Vin/2` | `ohmseek examples/dcdc/series_capacitor_buck.cir --pss --record 3 --out series_capacitor_buck.csv --html series_capacitor_buck.html` |
| [slr_half_bridge](dcdc/slr_half_bridge.cir)<br>半桥串联谐振 400 V → 12 V / 7.7 A，60 kHz（低于谐振频率的一半）：电流断续、零电流关断，输出像恒流源<br>Half-bridge series resonant converter, 400 V to 12 V / 7.7 A, 60 kHz (below half the resonant frequency): discontinuous current, zero-current turn-off, output behaves as a current source | `Io` 平均 / mean = `n*8*Cr*(Vg/2)*fs` | `ohmseek examples/dcdc/slr_half_bridge.cir --pss --record 3 --out slr_half_bridge.csv --html slr_half_bridge.html` |
| [slr_full_bridge](dcdc/slr_full_bridge.cir)<br>全桥串联谐振 200 V → 24 V / 12.8 A，40 kHz（低于谐振频率的一半）<br>Full-bridge series resonant converter, 200 V to 24 V / 12.8 A, 40 kHz (below half the resonant frequency) | `Io` 平均 / mean = `n*8*Cr*Vg*fs` | `ohmseek examples/dcdc/slr_full_bridge.cir --pss --record 3 --out slr_full_bridge.csv --html slr_full_bridge.html` |
| [dual_active_bridge](dcdc/dual_active_bridge.cir)<br>双有源桥（DAB）400 V → 48 V / 1 kW，100 kHz，单移相：两个桥错开 1.25 µs，功率从超前的一侧流向滞后的一侧<br>Dual active bridge, 400 V to 48 V / 1 kW, 100 kHz, single phase shift: the bridges are 1.25 us apart and power flows from the leading side to the lagging side | `Io` 平均 / mean = `n*Vin*phi*(1-phi)/(2*fs*Lk)` | `ohmseek examples/dcdc/dual_active_bridge.cir --pss --record 3 --out dual_active_bridge.csv --html dual_active_bridge.html` |
| [phase_shifted_full_bridge](dcdc/phase_shifted_full_bridge.cir)<br>移相全桥 400 V → 48 V / 20 A，100 kHz，中心抽头整流；能看到漏感造成的占空比丢失<br>Phase-shifted full bridge, 400 V to 48 V / 20 A, 100 kHz, centre-tapped rectifier; shows the duty-cycle loss caused by leakage inductance | `Vo` 平均 / mean = `(D - duty loss)*Vin/n - Vf` | `ohmseek examples/dcdc/phase_shifted_full_bridge.cir --pss --record 3 --out phase_shifted_full_bridge.csv --html phase_shifted_full_bridge.html` |

## 整流 / Rectifiers

| 例子 / Example | 核对 / Checked | 命令 / Command |
|---|---|---|
| [single_phase_bridge](rectifier/single_phase_bridge.cir)<br>单相二极管整流桥 230 Vac，LC 滤波，约 205 V / 10 A（电感够大，直流电流连续）<br>Single-phase diode bridge, 230 Vac, LC filter, about 205 V / 10 A (large inductor, continuous dc current) | `Vo` 平均 / mean = `2*sqrt(2)/pi*Vrms - 2*Vf` | `ohmseek examples/rectifier/single_phase_bridge.cir --tend 1 --from 0.96 --out single_phase_bridge.csv --html single_phase_bridge.html` |
| [three_phase_bridge](rectifier/three_phase_bridge.cir)<br>三相二极管整流桥 400 Vac，直流侧电感，约 535 V / 27 A；能看到进线电感造成的换相重叠<br>Three-phase diode bridge, 400 Vac, dc-side inductor, about 535 V / 27 A; shows the commutation overlap caused by line inductance | `Idc` 平均 / mean = `(3*sqrt(2)/pi*VLL - 2*Vf)/(R + 3*w*Ls/pi)` | `ohmseek examples/rectifier/three_phase_bridge.cir --tend 0.2 --from 0.16 --out three_phase_bridge.csv --html three_phase_bridge.html` |

## 逆变 / Inverters

| 例子 / Example | 核对 / Checked | 命令 / Command |
|---|---|---|
| [h_bridge_square_wave](inverter/h_bridge_square_wave.cir)<br>单相 H 桥方波逆变 48 V，1 kHz，带阻感负载：电流按指数上升和下降<br>Single-phase H-bridge, square-wave output, 48 V, 1 kHz, resistive-inductive load: the current rises and falls exponentially | `iL` 最大 / max = `V/R*tanh(T/(4*tau))` | `ohmseek examples/inverter/h_bridge_square_wave.cir --pss --record 2 --out h_bridge_square_wave.csv --html h_bridge_square_wave.html` |
