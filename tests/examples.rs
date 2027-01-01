// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! examples/ 里每个例子都真跑一遍，结果和手算公式比对；命令要和网表开头写的一致，电路图布局不能有对不上的地方。

use std::path::Path;
use std::process::Command;

/// （例子，参数，信号，avg / max / pp / rms / pf，手算值，允许相对误差，从哪一刻起 s）；pf 的信号写成 电压:电流，|x| 取绝对值
const CASES: &[(&str, &str, &str, &str, f64, f64, f64)] = &[
    ("dcdc/boost", "--pss --record 3", "Vo", "avg", 23.44, 0.01, 0.0), // Vin/(1-D) - Vf
    ("dcdc/boost", "--pss --record 3", "iL", "pp", 1.3636363636363638, 0.02, 0.0), // Vin*D*T/L
    ("dcdc/buck_boost", "--pss --record 3", "Vo", "avg", -11.46, 0.01, 0.0), // -(Vin*D/(1-D) - Vf)
    ("dcdc/cuk", "--pss --record 3", "Vo", "avg", -17.42, 0.01, 0.0), // -(Vin*D/(1-D) - Vf)
    ("dcdc/cuk", "--pss --record 3", "VC1", "avg", 29.42, 0.01, 0.0), // Vin - Vo
    ("dcdc/sepic", "--pss --record 3", "Vo", "avg", 11.46, 0.01, 0.0), // Vin*D/(1-D) - Vf
    ("dcdc/sepic", "--pss --record 3", "VC1", "avg", 12.0, 0.01, 0.0), // Vin
    ("dcdc/flyback", "--pss --record 3", "Vo", "avg", 11.41, 0.01, 0.0), // Vin/n*D/(1-D) - Vf
    ("dcdc/flyback", "--pss --record 3", "Vds", "max", 95.84, 0.015, 0.0), // Vin + n*(Vo+Vf)
    ("dcdc/forward", "--pss --record 3", "Vo", "avg", 12.257222222222225, 0.01, 0.0), // D*Vin*Ns/Np - Vf
    ("dcdc/forward", "--pss --record 3", "Vds", "max", 96.5, 0.01, 0.0), // 2*Vin + Vf
    ("dcdc/watkins_johnson", "--pss --record 3", "Vo", "avg", 11.705, 0.01, 0.0), // Vin - (Vin+Vf)*(1-D)/D
    ("dcdc/multiphase_buck", "--pss --record 3", "Vo", "avg", 1.7605, 0.01, 0.0), // D*Vin - drops
    ("dcdc/multiphase_buck", "--pss --record 3", "iSum", "pp", 6.545454545454546, 0.03, 0.0), // Vo*(1-4*D)*T/L
    ("dcdc/three_level_buck", "--pss --record 3", "Vo", "avg", 159.6, 0.005, 0.0), // D*Vin
    ("dcdc/three_level_buck", "--pss --record 3", "Vcf", "avg", 200.0, 0.01, 0.0), // Vin/2
    ("dcdc/series_capacitor_buck", "--pss --record 3", "Vo", "avg", 4.75, 0.015, 0.0), // D*Vin/2 - drops
    ("dcdc/series_capacitor_buck", "--pss --record 3", "Vcs", "avg", 24.0, 0.01, 0.0), // Vin/2
    ("dcdc/slr_half_bridge", "--pss --record 3", "Io", "avg", 7.68, 0.03, 0.0), // n*8*Cr*(Vg/2)*fs
    ("dcdc/slr_full_bridge", "--pss --record 3", "Io", "avg", 12.8, 0.03, 0.0), // n*8*Cr*Vg*fs
    ("dcdc/dual_active_bridge", "--pss --record 3", "Io", "avg", 20.833333333333332, 0.02, 0.0), // n*Vin*phi*(1-phi)/(2*fs*Lk)
    ("dcdc/phase_shifted_full_bridge", "--pss --record 3", "Vo", "avg", 47.25111111111111, 0.015, 0.0), // (D - duty loss)*Vin/n - Vf
    ("rectifier/single_phase_bridge", "--tend 1 --from 0.96", "Vo", "avg", 205.2733133580032, 0.005, 0.0), // 2*sqrt(2)/pi*Vrms - 2*Vf
    ("rectifier/three_phase_bridge", "--tend 0.2 --from 0.16", "Idc", "avg", 26.70263022976063, 0.005, 0.0), // (3*sqrt(2)/pi*VLL - 2*Vf)/(R + 3*w*Ls/pi)
    ("inverter/h_bridge_square_wave", "--pss --record 2", "iL", "max", 9.118639335898042, 0.005, 0.0), // V/R*tanh(T/(4*tau))
    ("dcdc/buck_switching_loss", "--pss --record 3 --zoom", "Vo", "avg", 196.0, 0.005, 0.0), // D*Vin
    ("dcdc/buck_switching_loss", "--pss --record 3 --zoom", "iL", "pp", 4.998, 0.02, 0.0), // Vin*D*(1-D)*T/L
    ("dcdc/buck_voltage_mode", "--ctl examples/dcdc/buck_voltage_mode.c --tend 6m", "Vo", "avg", 5.0, 0.003, 0.005), // Vref
    ("dcdc/buck_voltage_mode", "--ctl examples/dcdc/buck_voltage_mode.c --tend 6m", "Vo", "max", 5.0, 0.02, 0.0), // Vref
    ("dcdc/flyback_closed", "--ctl examples/dcdc/flyback_closed.c --tend 20m", "Vo", "avg", 12.0, 0.005, 0.016), // Vref
    ("dcdc/flyback_closed", "--ctl examples/dcdc/flyback_closed.c --tend 20m", "Vo", "max", 12.0, 0.03, 0.0), // Vref
    ("pfc/boost_pfc", "--ctl examples/pfc/boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "Vbus", "avg", 400.0, 0.004, 0.3), // Vref
    ("pfc/boost_pfc", "--ctl examples/pfc/boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "|vac|:|iL|", "pf", 1.0, 0.005, 0.3), // 1
    ("pfc/boost_pfc", "--ctl examples/pfc/boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "iL", "rms", 4.3478260869565215, 0.03, 0.3), // Po/Vac
    ("pfc/bridgeless_pfc", "--ctl examples/pfc/bridgeless_pfc.c --tend 0.4 --trace 0.385 0.3851", "Vbus", "avg", 400.0, 0.004, 0.3), // Vref
    ("pfc/bridgeless_pfc", "--ctl examples/pfc/bridgeless_pfc.c --tend 0.4 --trace 0.385 0.3851", "|vac|:|iL|", "pf", 1.0, 0.005, 0.3), // 1
    ("pfc/bridgeless_pfc", "--ctl examples/pfc/bridgeless_pfc.c --tend 0.4 --trace 0.385 0.3851", "iL", "rms", 4.3478260869565215, 0.03, 0.3), // Po/Vac
    ("inverter/single_phase_spwm", "--ctl examples/inverter/single_phase_spwm.c --tend 0.1 --trace 0.085 0.0852", "Vo", "rms", 226.31899558851083, 0.01, 0.06), // Vpk/sqrt(2) - dead time - Ron
    ("inverter/grid_tied", "--ctl examples/inverter/grid_tied.c --tend 0.2 --trace 0.185 0.1852", "iL", "rms", 8.695652173913043, 0.01, 0.16), // P/Vg
    ("inverter/grid_tied", "--ctl examples/inverter/grid_tied.c --tend 0.2 --trace 0.185 0.1852", "Vg:iL", "pf", 1.0, 0.003, 0.16), // 1
    ("inverter/three_phase_svpwm", "--ctl examples/inverter/three_phase_svpwm.c --tend 0.1 --trace 0.085 0.0852", "ia", "rms", 22.561794217496605, 0.006, 0.06), // Vph/|R + jwL|
    ("inverter/npc_leg", "--ctl examples/inverter/three_level_leg.c --tend 0.1 --trace 0.085 0.0852", "Vo", "rms", 229.2, 0.01, 0.06), // Vpk/sqrt(2) - Ron
    ("inverter/t_type_leg", "--ctl examples/inverter/three_level_leg.c --tend 0.1 --trace 0.085 0.0852", "Vo", "rms", 229.2, 0.01, 0.06), // Vpk/sqrt(2) - Ron
    ("inverter/flying_capacitor_leg", "--ctl examples/inverter/flying_capacitor_leg.c --tend 0.1 --trace 0.085 0.0852", "Vo", "rms", 226.31899558851083, 0.01, 0.06), // Vpk/sqrt(2) - dead time - Ron
    ("inverter/flying_capacitor_leg", "--ctl examples/inverter/flying_capacitor_leg.c --tend 0.1 --trace 0.085 0.0852", "Vfly", "avg", 400.0, 0.02, 0.06), // Vbus/2
    ("inverter/cascaded_h_bridge", "--ctl examples/inverter/cascaded_h_bridge.c --tend 0.1 --trace 0.085 0.0852", "Vo", "rms", 226.95949779425544, 0.015, 0.06), // Vpk/sqrt(2) - dead time - Ron
    ("rectifier/three_phase_active", "--ctl examples/rectifier/three_phase_active.c --tend 0.2 --trace 0.185 0.1852", "Vdc", "avg", 700.0, 0.003, 0.16), // Vref
    ("rectifier/three_phase_active", "--ctl examples/rectifier/three_phase_active.c --tend 0.2 --trace 0.185 0.1852", "ia", "rms", 14.433763459484426, 0.02, 0.16), // P/(3*Vph)
    ("rectifier/three_phase_active", "--ctl examples/rectifier/three_phase_active.c --tend 0.2 --trace 0.185 0.1852", "ea:ia", "pf", 1.0, 0.003, 0.16), // 1
    ("pfc/three_level_boost_pfc", "--ctl examples/pfc/three_level_boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "Vbus", "avg", 400.0, 0.004, 0.3), // Vref
    ("pfc/three_level_boost_pfc", "--ctl examples/pfc/three_level_boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "Vc1", "avg", 200.0, 0.01, 0.3), // Vref/2
    ("pfc/three_level_boost_pfc", "--ctl examples/pfc/three_level_boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "|vac|:|iL|", "pf", 1.0, 0.005, 0.3), // 1
    ("pfc/three_level_boost_pfc", "--ctl examples/pfc/three_level_boost_pfc.c --tend 0.4 --trace 0.385 0.3851", "iL", "rms", 4.3478260869565215, 0.03, 0.3), // Po/Vac
    ("rectifier/vienna", "--ctl examples/rectifier/vienna.c --tend 0.2 --trace 0.185 0.1851", "Vdc", "avg", 800.0, 0.003, 0.16), // Vref
    ("rectifier/vienna", "--ctl examples/rectifier/vienna.c --tend 0.2 --trace 0.185 0.1851", "Vc1", "avg", 400.0, 0.01, 0.16), // Vref/2
    ("rectifier/vienna", "--ctl examples/rectifier/vienna.c --tend 0.2 --trace 0.185 0.1851", "ia", "rms", 14.433763459484426, 0.02, 0.16), // P/(3*Vph)
    ("rectifier/vienna", "--ctl examples/rectifier/vienna.c --tend 0.2 --trace 0.185 0.1851", "ea:ia", "pf", 1.0, 0.004, 0.16), // 1
    ("inverter/statcom", "--ctl examples/inverter/statcom.c --tend 0.2 --trace 0.185 0.1852", "Vdc", "avg", 750.0, 0.005, 0.16), // Vref
    ("inverter/statcom", "--ctl examples/inverter/statcom.c --tend 0.2 --trace 0.185 0.1852", "ia", "rms", 14.433763459484426, 0.02, 0.16), // Q/(3*Vph)
    ("inverter/statcom", "--ctl examples/inverter/statcom.c --tend 0.2 --trace 0.185 0.1852", "iq", "avg", -20.412329046744233, 0.01, 0.16), // -Q/(1.5*Vpk)
    ("inverter/active_filter", "--ctl examples/inverter/active_filter.c --tend 0.4 --trace 0.385 0.3851", "Vdc", "avg", 450.0, 0.01, 0.3), // Vref
    ("inverter/active_filter", "--ctl examples/inverter/active_filter.c --tend 0.4 --trace 0.385 0.3851", "Vg:iload", "pf", 0.9003163161571062, 0.01, 0.3), // 2*sqrt(2)/pi
    ("inverter/active_filter", "--ctl examples/inverter/active_filter.c --tend 0.4 --trace 0.385 0.3851", "Vg:ig", "pf", 1.0, 0.02, 0.3), // 1
    ("dcdc/battery_charger", "--ctl examples/dcdc/battery_charger.c --tend 0.1", "Vo", "avg", 54.6, 0.001, 0.09), // Vset
    ("dcdc/battery_charger", "--ctl examples/dcdc/battery_charger.c --tend 0.1", "Ibat", "max", 10.0, 0.05, 0.002), // Iset
    ("dcdc/led_driver", "--ctl examples/dcdc/led_driver.c --tend 6m", "iL", "avg", 0.35, 0.01, 0.005), // Iref
    ("dcdc/led_driver", "--ctl examples/dcdc/led_driver.c --tend 6m", "Vo", "avg", 32.7, 0.003, 0.005), // Vled + Iref*Rled
    ("rectifier/precharge", "--tend 0.4", "Ipre", "max", 6.8836665248830275, 0.005, 0.0), // (Vpk - 2*Vf)/R
    ("dcdc/cuk_coupled", "--pss", "Vo", "avg", -11.5, 0.02, 0.0), // -(Vin*D/(1-D) - Vf)
    ("dcdc/cuk_coupled", "--pss", "iLm", "pp", 0.8, 0.03, 0.0), // Vin*D*T/Lm
    ("dcdc/cuk_coupled", "--pss", "VC1", "avg", 35.5, 0.02, 0.0), // Vin - Vo
    ("inverter/z_source", "--ctl examples/inverter/z_source.c --tend 0.2 --trace 0.185 0.1852", "VC", "avg", 485.7142857142857, 0.01, 0.14), // Vin*(1-D0)/(1-2*D0)
    ("inverter/z_source", "--ctl examples/inverter/z_source.c --tend 0.2 --trace 0.185 0.1852", "ia", "rms", 16.6509079547242, 0.015, 0.14), // Vph/|R + jwL|
    ("inverter/matrix_converter", "--ctl examples/inverter/matrix_converter.c --tend 0.15 --trace 0.1 0.1001", "iu", "rms", 10.538913475468625, 0.015, 0.05), // Vph/|R + jwL|
    ("inverter/matrix_converter", "--ctl examples/inverter/matrix_converter.c --tend 0.15 --trace 0.1 0.1001", "iw", "rms", 10.538913475468625, 0.015, 0.05), // Vph/|R + jwL|
    ("rectifier/swiss", "--ctl examples/rectifier/swiss.c --tend 0.1 --trace 0.085 0.08505", "Vo", "avg", 395.4, 0.01, 0.06), // Vo - drops
    ("rectifier/swiss", "--ctl examples/rectifier/swiss.c --tend 0.1 --trace 0.085 0.08505", "ea:ia", "pf", 1.0, 0.01, 0.06), // 1
    ("rectifier/swiss", "--ctl examples/rectifier/swiss.c --tend 0.1 --trace 0.085 0.08505", "ia", "rms", 10.827014315600133, 0.02, 0.06), // P/(3*Vph)
    ("rectifier/thyristor_2pulse", "--tend 0.2 --from 0.16", "Idc", "avg", 10.163502165734426, 0.005, 0.0), // (2/pi*Vpk*cos(alpha) - 2*Vf)/R
    ("rectifier/thyristor_6pulse", "--tend 0.2 --from 0.16", "Idc", "avg", 90.31358154179952, 0.005, 0.0), // (3*sqrt(2)/pi*VLL*cos(alpha) - 2*Vf)/(R + 3*w*Ls/pi)
    ("analog/sallen_key", "--tend 3m", "Vo", "max", 1.0432139182637723, 0.002, 0.0), // 1 + exp(-pi)
    ("analog/line_reflection", "--tend 40n", "Va", "max", 4.714285714285714, 0.001, 0.0), // 2*Vdd*Z0/(Z0+Ron)
    ("analog/line_reflection", "--tend 40n", "Vb", "max", 3.3, 0.001, 0.0), // Vdd
    ("dcdc/buck_type3", "--ctl examples/dcdc/buck_type3.c --tend 2.5m", "Vo", "avg", 3.3, 0.005, 0.0022), // Vref*(1+R1/Rb)
    ("dcdc/buck_type3", "--ctl examples/dcdc/buck_type3.c --tend 2.5m", "Vo", "max", 3.3, 0.02, 0.0), // Vref*(1+R1/Rb)
    ("inverter/mmc_leg", "--ctl examples/inverter/mmc_leg.c --tend 0.6 --trace 0.58 0.6", "Io", "rms", 9.947963282559831, 0.015, 0.4), // V/|R + jw(L + La/2)|
    ("inverter/mmc_leg", "--ctl examples/inverter/mmc_leg.c --tend 0.6 --trace 0.58 0.6", "Vc1", "avg", 400.0, 0.01, 0.4), // Vdc/N
    ("inverter/pv_inverter", "--ctl examples/inverter/pv_inverter.c --tend 0.5 --trace 0.48 0.4802", "Ppv", "avg", 3072.0, 0.02, 0.3), // Vmpp*Impp
    ("inverter/pv_inverter", "--ctl examples/inverter/pv_inverter.c --tend 0.5 --trace 0.48 0.4802", "Vbus", "avg", 400.0, 0.01, 0.3), // Vref
    ("inverter/pv_inverter", "--ctl examples/inverter/pv_inverter.c --tend 0.5 --trace 0.48 0.4802", "Vg:ig", "pf", 1.0, 0.003, 0.3), // 1
    ("inverter/microgrid_droop", "--ctl examples/inverter/microgrid_droop.c --tend 2 --trace 1.95 1.9502", "io1", "rms", 8.761904761904761, 0.02, 1.8), // 2/3 * V/R
    ("inverter/microgrid_droop", "--ctl examples/inverter/microgrid_droop.c --tend 2 --trace 1.95 1.9502", "io2", "rms", 4.3809523809523805, 0.03, 1.8), // 1/3 * V/R
    ("inverter/microgrid_droop", "--ctl examples/inverter/microgrid_droop.c --tend 2 --trace 1.95 1.9502", "f1", "avg", 49.74809523809524, 0.0002, 1.8), // f0 - df*P/Prated
    ("rectifier/thyristor_halfwave", "--tend 0.1 --from 0.06", "iL", "avg", 6.3725039296260135, 0.003, 0.0), // (Vpk*(cos(alpha) - cos(beta)) - Vf*(beta - alpha))/(2*pi*R)
    ("dcdc/buck_peak_current", "--ctl examples/dcdc/buck_peak_current.c --tend 4m --trace 3.9m 3.95m", "Vo", "avg", 15.0, 0.003, 0.003), // Vref
    ("dcdc/buck_peak_current", "--ctl examples/dcdc/buck_peak_current.c --tend 4m --trace 3.9m 3.95m", "iL", "avg", 4.352968460111317, 0.02, 0.003), // Io - (Vin-Vo)*D/(2*L*fs)
    ("dcdc/buck_peak_current", "--ctl examples/dcdc/buck_peak_current.c --tend 4m --trace 3.9m 3.95m", "ipk", "avg", 6.754174397031541, 0.02, 0.003), // Io + (Vin-Vo)*D/(2*L*fs) + Se*D/fs
    ("dcdc/buck_bcm", "--ctl examples/dcdc/buck_bcm.c --tend 10m --trace 9.9m 10m", "Vo", "avg", 24.0, 0.003, 0.0085), // Vref
    ("dcdc/buck_bcm", "--ctl examples/dcdc/buck_bcm.c --tend 10m --trace 9.9m 10m", "fsw", "avg", 61.23086535457669, 0.02, 0.0085), // 1/(L*2*Io*(1/(Vin-Vo) + 1/(Vo+Vf)))
    ("dcdc/igbt_buck", "--pss --record 2", "Vo", "avg", 199.5, 0.005, 0.0), // D*Vin - (1-D)*Vf
    ("dcdc/igbt_buck", "--pss --record 2", "itail", "avg", 0.08982499999999999, 0.03, 0.0), // k*Ipk*tau*fs
    ("dcdc/flyback_multi", "--pss --record 3", "Vo1", "avg", 12.0, 0.03, 0.0), // Vin*N2/N1*D/(1-D) - Vf
    ("dcdc/flyback_multi", "--pss --record 3", "Vo2", "avg", 5.000000000000001, 0.04, 0.0), // Vin*N3/N1*D/(1-D) - Vf
    ("pfc/led_two_stage", "--ctl examples/pfc/led_two_stage.c --tend 0.4 --trace 0.385 0.3851", "Vbus", "avg", 400.0, 0.004, 0.3), // Vref
    ("pfc/led_two_stage", "--ctl examples/pfc/led_two_stage.c --tend 0.4 --trace 0.385 0.3851", "Iled", "avg", 2.0, 0.005, 0.3), // Iref
    ("pfc/led_two_stage", "--ctl examples/pfc/led_two_stage.c --tend 0.4 --trace 0.385 0.3851", "Vo", "avg", 48.0, 0.005, 0.3), // Vled + Iref*Rled
    ("pfc/led_two_stage", "--ctl examples/pfc/led_two_stage.c --tend 0.4 --trace 0.385 0.3851", "|vac|:|iL|", "pf", 1.0, 0.01, 0.3), // 1
    ("dcdc/pv_shading", "--ctl examples/dcdc/pv_shading.c --tend 0.2 --trace 0.19 0.1901", "Ppv", "avg", 621.4533333333334, 0.02, 0.12), // (2*Vmpp - Vbypass)*Impp
    ("inverter/cycloconverter", "--ctl examples/inverter/cycloconverter.c --tend 0.4 --trace 0.204 0.207", "io", "rms", 28.184849547485214, 0.03, 0.2), // (m*3*sqrt(2)/pi*VLL - 4/pi*2*Vf)/sqrt(2)/|R + 3*w*Ls/pi + j*wo*L|
    ("inverter/hvdc_link", "--ctl examples/inverter/hvdc_link.c --tend 0.6 --trace 0.58 0.581", "Vdc2", "avg", 200000.0, 0.001, 0.52), // Vref
    ("inverter/hvdc_link", "--ctl examples/inverter/hvdc_link.c --tend 0.6 --trace 0.58 0.581", "Vdc1", "avg", 198994.97487437187, 0.001, 0.52), // Vref - 2*Rc*P/Vdc
    ("inverter/hvdc_link", "--ctl examples/inverter/hvdc_link.c --tend 0.6 --trace 0.58 0.581", "ia1", "rms", 577.3478515505593, 0.01, 0.52), // P/(3*Vph)
    ("inverter/hvdc_link", "--ctl examples/inverter/hvdc_link.c --tend 0.6 --trace 0.58 0.581", "ea1:ia1", "pf", -1.0, 0.003, 0.52), // -1
    ("pfc/totem_pfc_thd", r#"--ctl examples/pfc/totem_pfc_thd.c --tend 0.3 --trace 0.28 0.3 --keep "vac iL Vbus""#, "Vbus", "avg", 400.0, 0.004, 0.2), // Vref
    ("pfc/totem_pfc_thd", r#"--ctl examples/pfc/totem_pfc_thd.c --tend 0.3 --trace 0.28 0.3 --keep "vac iL Vbus""#, "iL", "rms", 2.272727272727273, 0.03, 0.2), // Po/Vac
    ("pfc/totem_pfc_thd", r#"--ctl examples/pfc/totem_pfc_thd.c --tend 0.3 --trace 0.28 0.3 --keep "vac iL Vbus""#, "|vac|:|iL|", "pf", 1.0, 0.01, 0.2), // 1
    ("dcdc/buck_cascaded", "--ctl examples/dcdc/buck_cascaded.c --tend 8m --trace 1.95m 2.1m", "iL", "avg", 15.0, 0.005, 0.007), // Imax
    ("dcdc/buck_cascaded", "--ctl examples/dcdc/buck_cascaded.c --tend 8m --trace 1.95m 2.1m", "Vo", "avg", 5.153873616565513, 0.01, 0.007), // Imax*(RL || RL2)
    ("dcdc/buck_junction_temp", "--ctl examples/dcdc/buck_junction_temp.c --tend 0.12 --trace 0.1199 0.12", "Vo", "avg", 12.0, 0.003, 0.1), // Vref
    ("dcdc/buck_junction_temp", "--ctl examples/dcdc/buck_junction_temp.c --tend 0.12 --trace 0.1199 0.12", "Tj", "max", 94.56826464816372, 0.01, 0.0), // Ta + Rth*(I^2*D*R25*(1 + 0.006*(Tj-25)) + Vin*I*tov*fs/2)
    ("dcdc/psfb_current_doubler", "--pss --record 3", "Vo", "avg", 11.993055555555557, 0.02, 0.0), // Vin/n*(D - Lk*Io/(n*Vin*T)) - Vf
    ("dcdc/psfb_current_doubler", "--pss --record 3", "iLm1", "avg", 24.985532407407412, 0.02, 0.0), // Io/2
    ("dcdc/thyristor_chopper", "--tend 0.1 --from 0.09", "Vx", "avg", 100.0, 0.03, 0.0), // Vin*f*(ton + 2*C*Vin/Io)
    ("dcdc/flyback_saturation", "--pss --record 3", "iLm", "max", 9.000000000000002, 0.03, 0.0), // Isat + (Vin*ton - L1*Isat)/L2
    ("dcdc/flyback_saturation", "--pss --record 3", "flux", "max", 0.00024000000000000003, 0.01, 0.0), // Vin*ton
    ("rectifier/vienna_hysteresis", "--ctl examples/rectifier/vienna_hysteresis.c --tend 0.2 --trace 0.185 0.1852", "Vdc", "avg", 800.0, 0.003, 0.16), // Vref
    ("rectifier/vienna_hysteresis", "--ctl examples/rectifier/vienna_hysteresis.c --tend 0.2 --trace 0.185 0.1852", "ia", "rms", 14.433696288763983, 0.03, 0.16), // P/(3*Vph)
    ("rectifier/vienna_hysteresis", "--ctl examples/rectifier/vienna_hysteresis.c --tend 0.2 --trace 0.185 0.1852", "ea:ia", "pf", 1.0, 0.01, 0.16), // 1
    ("inverter/pv_inverter_3ph", "--ctl examples/inverter/pv_inverter_3ph.c --tend 0.6 --trace 0.58 0.5802", "Ppv", "avg", 11946.666666666668, 0.01, 0.5), // Vmpp*Impp
    ("inverter/pv_inverter_3ph", "--ctl examples/inverter/pv_inverter_3ph.c --tend 0.6 --trace 0.58 0.5802", "f", "avg", 50.0, 0.0002, 0.5), // fgrid
    ("inverter/pv_inverter_3ph", "--ctl examples/inverter/pv_inverter_3ph.c --tend 0.6 --trace 0.58 0.5802", "ea:ia", "pf", 1.0, 0.003, 0.5), // 1
    ("analog/opamp_basics", "--tend 2m", "Vo1", "rms", 3.5355339059327373, 0.003, 0.0), // R2/R1*Vin
    ("analog/opamp_basics", "--tend 2m", "Vo2", "max", 5.5, 0.003, 0.0), // (1 + R4/R3)*Vin
    ("analog/opamp_basics", "--tend 2m", "Vo3", "avg", 5.0, 0.003, 0.0), // R6/R5*Vref
    ("analog/triangle_generator", "--tend 1m --from 0.5m", "Vtri", "max", 5.0, 0.01, 0.0), // Vsat*R1/R2
    ("analog/triangle_generator", "--tend 1m --from 0.5m", "Vsq", "rms", 10.0, 0.01, 0.0), // Vsat
    ("inverter/hvdc_mmc", "--ctl examples/inverter/hvdc_mmc.c --tend 0.26 --trace 0.24 0.241", "Vdc2", "avg", 200000.0, 0.002, 0.22), // Vref
    ("inverter/hvdc_mmc", "--ctl examples/inverter/hvdc_mmc.c --tend 0.26 --trace 0.24 0.241", "Vdc2", "max", 200000.0, 0.005, 0.22), // Vref
    ("inverter/hvdc_mmc", "--ctl examples/inverter/hvdc_mmc.c --tend 0.26 --trace 0.24 0.241", "ia1", "rms", 577.3478515505593, 0.02, 0.22), // P/(3*Vph)
    ("inverter/hvdc_mmc", "--ctl examples/inverter/hvdc_mmc.c --tend 0.26 --trace 0.24 0.241", "ea1:ia1", "pf", -1.0, 0.01, 0.22), // -1
    ("inverter/hvdc_mmc", "--ctl examples/inverter/hvdc_mmc.c --tend 0.26 --trace 0.24 0.241", "VcA11", "avg", 100000.0, 0.02, 0.22), // Vdc/2
    ("dcdc/four_switch_buck_boost", "--ctl examples/dcdc/four_switch_buck_boost.c --tend 24m --trace 17.45m 17.47m", "Vo", "avg", 20.0, 0.002, 0.014), // Vref
    ("dcdc/four_switch_buck_boost", "--ctl examples/dcdc/four_switch_buck_boost.c --tend 24m --trace 17.45m 17.47m", "Vo", "max", 20.0, 0.02, 0.0), // Vref
    ("dcdc/four_switch_buck_boost", "--ctl examples/dcdc/four_switch_buck_boost.c --tend 24m --trace 17.45m 17.47m", "iL", "max", 6.382978723404256, 0.04, 0.014), // Vo*Io/(0.94*Vin_min)
    ("dcdc/buck_cot", "--ctl examples/dcdc/buck_cot.c --tend 3m --trace 1.49m 1.52m", "Vf", "avg", 1.2, 0.003, 0.001), // Vref
    ("dcdc/buck_cot", "--ctl examples/dcdc/buck_cot.c --tend 3m --trace 1.49m 1.52m", "Vf", "max", 1.2, 0.015, 0.0), // Vref
    ("dcdc/buck_cot", "--ctl examples/dcdc/buck_cot.c --tend 3m --trace 1.49m 1.52m", "fsw", "avg", 500.0, 0.04, 0.0026), // FN
    ("dcdc/active_clamp_forward", "--ctl examples/dcdc/active_clamp_forward.c --tend 3m --trace 2.9m 2.912m", "Vo", "avg", 5.0, 0.003, 0.0026), // Vref
    ("dcdc/active_clamp_forward", "--ctl examples/dcdc/active_clamp_forward.c --tend 3m --trace 2.9m 2.912m", "Vo", "max", 5.0, 0.03, 0.0), // Vref
    ("dcdc/active_clamp_forward", "--ctl examples/dcdc/active_clamp_forward.c --tend 3m --trace 2.9m 2.912m", "Vcc", "avg", 82.28571428571429, 0.04, 0.0026), // Vin/(1 - N*Vo/Vin)
    ("dcdc/llc_isop", "--pss --record 3", "Vo", "avg", 47.5, 0.02, 0.0), // Vin/4*Ns/Np - Vf
    ("dcdc/llc_isop", "--pss --record 3", "Vi1", "avg", 400.0, 0.02, 0.0), // Vin/2
    ("dcdc/llc_three_phase", "--pss --record 3", "Vo", "avg", 47.97959183673469, 0.02, 0.0), // Vin*Ns/Np - 2*Vf
    ("dcdc/llc_three_phase", "--pss --record 3", "Irect", "avg", 62.5, 0.02, 0.0), // Vo/RL
    ("dcdc/dab_three_phase", "--pss --record 3", "Io", "avg", 25.318287037037038, 0.03, 0.0), // n*Vin/(w*Lk)*phi*(2/3 - phi/(2*pi))
    ("pfc/totem_pfc_tcm", "--ctl examples/pfc/totem_pfc_tcm.c --tend 0.1 --trace 85m 85.05m", "Vbus", "avg", 400.0, 0.01, 0.06), // Vref
    ("pfc/totem_pfc_tcm", "--ctl examples/pfc/totem_pfc_tcm.c --tend 0.1 --trace 85m 85.05m", "iavg", "rms", 1.3636363636363635, 0.04, 0.06), // Po/Vac
    ("pfc/totem_pfc_tcm", "--ctl examples/pfc/totem_pfc_tcm.c --tend 0.1 --trace 85m 85.05m", "vac:iavg", "pf", 1.0, 0.01, 0.06), // 1
    ("dcdc/llc_charge_control", "--ctl examples/dcdc/llc_charge_control.c --tend 2.5m --trace 0.98m 1.06m", "Vo", "avg", 24.0, 0.003, 0.0015), // Vref
    ("dcdc/llc_charge_control", "--ctl examples/dcdc/llc_charge_control.c --tend 2.5m --trace 0.98m 1.06m", "Vo", "max", 24.0, 0.02, 0.0), // Vref
    ("dcdc/llc_charge_control", "--ctl examples/dcdc/llc_charge_control.c --tend 2.5m --trace 0.98m 1.06m", "Io", "avg", 20.0, 0.01, 0.0015), // Vref/(RL||RL2)
    ("dcdc/llc_morphing", "--ctl examples/dcdc/llc_morphing.c --tend 50m --trace 25m 25.03m", "Vo", "avg", 48.0, 0.003, 0.02), // Vref
    ("dcdc/llc_morphing", "--ctl examples/dcdc/llc_morphing.c --tend 50m --trace 25m 25.03m", "Vo", "max", 48.0, 0.02, 0.02), // Vref
    ("dcdc/llc_morphing", "--ctl examples/dcdc/llc_morphing.c --tend 50m --trace 25m 25.03m", "g", "max", 0.8818181818181818, 0.05, 0.02), // N*(Vo + Vf)/Vin_min
    ("dcdc/buck_llc", "--ctl examples/dcdc/buck_llc.c --tend 25m --trace 17.5m 17.52m", "Vo", "avg", 12.0, 0.003, 0.015), // Vref
    ("dcdc/buck_llc", "--ctl examples/dcdc/buck_llc.c --tend 25m --trace 17.5m 17.52m", "Vo", "max", 12.0, 0.02, 0.0), // Vref
    ("dcdc/buck_llc", "--ctl examples/dcdc/buck_llc.c --tend 25m --trace 17.5m 17.52m", "Vb", "avg", 31.0, 0.03, 0.015), // 2*Np/Ns*(Vo + Vf)
    ("inverter/anpc_leg", "--ctl examples/inverter/anpc_leg.c --tend 0.1 --trace 0.085 0.0851", "Vo", "rms", 229.4, 0.01, 0.06), // Vpk/sqrt(2) - Ron
    ("inverter/anpc_leg", "--ctl examples/inverter/anpc_leg.c --tend 0.1 --trace 0.085 0.0851", "iL", "rms", 21.73913043478261, 0.02, 0.06), // Vo/RL
    ("inverter/heric", "--ctl examples/inverter/heric.c --tend 0.1 --trace 0.085 0.0852", "iL", "rms", 13.043478260869565, 0.015, 0.06), // P/Vg
    ("inverter/heric", "--ctl examples/inverter/heric.c --tend 0.1 --trace 0.085 0.0852", "Vg:iL", "pf", 1.0, 0.003, 0.06), // 1
    ("inverter/heric", "--ctl examples/inverter/heric.c --tend 0.1 --trace 0.085 0.0852", "Vcm", "avg", 200.0, 0.01, 0.06), // Vin/2
    ("inverter/heric", "--ctl examples/inverter/heric.c --tend 0.1 --trace 0.085 0.0852", "Vcm", "max", 200.0, 0.03, 0.06), // Vin/2
    ("inverter/lcl_active_damping", "--ctl examples/inverter/lcl_active_damping.c --tend 0.12 --trace 59.5m 63m", "ig", "rms", 17.391304347826086, 0.015, 0.08), // P/Vg
    ("inverter/lcl_active_damping", "--ctl examples/inverter/lcl_active_damping.c --tend 0.12 --trace 59.5m 63m", "Vg:ig", "pf", 1.0, 0.005, 0.08), // 1
    ("rectifier/vienna_occ", "--ctl examples/rectifier/vienna_occ.c --tend 0.16 --trace 0.145 0.1451", "Vdc", "avg", 750.0, 0.005, 0.12), // Vref
    ("rectifier/vienna_occ", "--ctl examples/rectifier/vienna_occ.c --tend 0.16 --trace 0.145 0.1451", "Vc1", "avg", 375.0, 0.01, 0.12), // Vref/2
    ("rectifier/vienna_occ", "--ctl examples/rectifier/vienna_occ.c --tend 0.16 --trace 0.145 0.1451", "ea:ia", "pf", 1.0, 0.01, 0.12), // 1
    ("inverter/current_source", "--ctl examples/inverter/current_source.c --tend 0.1 --trace 0.085 0.0851", "va", "rms", 230.0, 0.01, 0.06), // Vref
    ("inverter/current_source", "--ctl examples/inverter/current_source.c --tend 0.1 --trace 0.085 0.0851", "Idc", "avg", 25.23977788995457, 0.02, 0.06), // P/(Vin - 2Vf - 2*I*Ron)
    ("dcdc/dab_isop", "--ctl examples/dcdc/dab_isop.c --tend 0.025 --trace 0.02 0.02004", "Vo", "avg", 400.0, 0.005, 0.02), // Vref
    ("dcdc/dab_isop", "--ctl examples/dcdc/dab_isop.c --tend 0.025 --trace 0.02 0.02004", "V1", "avg", 750.0, 0.005, 0.02), // Vin/2
    ("dcdc/dab_isop", "--ctl examples/dcdc/dab_isop.c --tend 0.025 --trace 0.02 0.02004", "V1", "max", 750.0, 0.06, 0.0), // Vin/2
    ("inverter/dab_inverter", "--ctl examples/inverter/dab_inverter.c --tend 0.08 --trace 0.065 0.06504", "ig", "rms", 14.347826086956522, 0.03, 0.04), // P/Vg
    ("inverter/dab_inverter", "--ctl examples/inverter/dab_inverter.c --tend 0.08 --trace 0.065 0.06504", "Vg:ig", "pf", 1.0, 0.01, 0.04), // 1
    ("pfc/onboard_charger", "--ctl examples/pfc/onboard_charger.c --tend 0.12 --trace 0.105 0.10504", "Ibat", "avg", 18.0, 0.02, 0.08), // Iref
    ("pfc/onboard_charger", "--ctl examples/pfc/onboard_charger.c --tend 0.12 --trace 0.105 0.10504", "Vbus", "avg", 400.0, 0.01, 0.08), // Vref
    ("pfc/onboard_charger", "--ctl examples/pfc/onboard_charger.c --tend 0.12 --trace 0.105 0.10504", "Vac:iL", "pf", 1.0, 0.01, 0.08), // 1
];

/// CSV 里两列：（t_s，name）
fn column(p: &Path, name: &str) -> Vec<(f64, f64)> {
    let s = std::fs::read_to_string(p).unwrap();
    let mut l = s.lines();
    let abs = name.starts_with('|');
    let name = name.trim_matches('|');
    let k = l.next().unwrap().split(',').position(|h| h == name).unwrap_or_else(|| panic!("{name}"));
    l.map(|r| {
        let v: Vec<&str> = r.split(',').collect();
        let y: f64 = v[k].parse().unwrap();
        (v[0].parse().unwrap(), if abs { y.abs() } else { y })
    })
    .collect()
}

/// 按空格拆参数，双引号里的不拆
fn words(s: &str) -> Vec<&str> {
    s.split('"').enumerate().flat_map(|(k, p)| if k % 2 == 1 { vec![p] } else { p.split_whitespace().collect() }).collect()
}

/// 按时间加权的平均
fn mean(v: &[(f64, f64)]) -> f64 {
    v.windows(2).map(|w| 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0)).sum::<f64>() / (v[v.len() - 1].0 - v[0].0)
}

fn measure(csv: &Path, sig: &str, how: &str, from: f64) -> f64 {
    let v: Vec<Vec<(f64, f64)>> = sig.split(':').map(|s| column(csv, s).into_iter().filter(|x| x.0 >= from - 1e-12).collect()).collect();
    let product = |a: &[(f64, f64)], b: &[(f64, f64)]| mean(&a.iter().zip(b).map(|(x, y)| (x.0, x.1 * y.1)).collect::<Vec<_>>());
    let max = v[0].iter().fold(f64::MIN, |m, x| m.max(x.1));
    let min = v[0].iter().fold(f64::MAX, |m, x| m.min(x.1));
    match how {
        "max" => max,
        "pp" => max - min,
        "avg" => mean(&v[0]),
        "rms" => product(&v[0], &v[0]).sqrt(),
        "pf" => product(&v[0], &v[1]) / (product(&v[0], &v[0]) * product(&v[1], &v[1])).sqrt(),
        _ => panic!("{how}"),
    }
}

/// 跑一个例子，返回和手算对不上的项
fn check(root: &Path, d: &Path, ex: &str) -> Vec<String> {
    let base = ex.rsplit('/').next().unwrap();
    let csv = d.join(format!("{base}.csv"));
    let args = CASES.iter().find(|c| c.0 == ex).unwrap().1;
    let cir = root.join(format!("examples/{ex}.cir"));
    let cmd = format!("ohmseek examples/{ex}.cir {args} --out {base}.csv --html {base}.html");
    assert!(std::fs::read_to_string(&cir).unwrap().contains(&cmd), "{ex}: 网表开头的命令 / command in the netlist header");
    // 布局和网表对得上：每条提示都会进电路图 JSON 的 warn
    let (text, _) = ohmseek::spice::device::resolve(&std::fs::read_to_string(&cir).unwrap(), cir.to_str().unwrap()).unwrap();
    let c = ohmseek::circuit::Circuit::parse(&text).unwrap();
    let j = ohmseek::layout::drawing(&c, Some(&std::fs::read_to_string(cir.with_extension("layout")).unwrap())).unwrap();
    assert!(j.contains("\"warn\":[]"), "{ex}: {}", &j[j.find("\"warn\"").unwrap_or(0)..]);
    let o = Command::new(env!("CARGO_BIN_EXE_ohmseek")).current_dir(root).args([format!("examples/{ex}.cir")]).args(words(args))
        .args(["--out", csv.to_str().unwrap()]).output().unwrap();
    assert!(o.status.success(), "{ex}: {}", String::from_utf8_lossy(&o.stderr));
    let bad = CASES.iter().filter(|c| c.0 == ex).filter_map(|&(_, _, sig, how, want, tol, from)| {
        let got = measure(&csv, sig, how, from);
        ((got / want - 1.0).abs() > tol).then(|| format!("{ex} {sig} {how}: {got}, 手算 / by hand {want}"))
    });
    let bad = bad.collect();
    let _ = std::fs::remove_file(&csv);
    bad
}

#[test]
fn examples_match_hand_formulas() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let d = std::env::temp_dir().join(format!("ohmseek_examples_{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    let mut names: Vec<&str> = CASES.iter().map(|c| c.0).collect();
    names.dedup();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let bad = std::sync::Mutex::new(vec![]);
    let n = std::thread::available_parallelism().map_or(1, |n| n.get().min(8));
    std::thread::scope(|s| {
        for _ in 0..n {
            s.spawn(|| {
                while let Some(ex) = names.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                    let b = check(root, &d, ex);
                    bad.lock().unwrap().extend(b);
                }
            });
        }
    });
    let _ = std::fs::remove_dir_all(&d);
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
