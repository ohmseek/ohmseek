// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 小信号频率响应与环路补偿（设计说明见 docs/ac.md）。
//!
//! - 第 1 层 `sweep`：时域注入扫频（扰动后周期稳态 + DFT），可断环测环路增益；
//! - `sys`：被测系统（网表仿真 + PWM 调制器 + 数字控制器）和周期稳态打靶；
//! - `spec`：`ohmseek_ac` 配置文件。

pub mod comp;
pub mod cx;
pub mod lin;
pub mod spec;
pub mod sweep;
pub mod sys;

pub use cx::Cx;
