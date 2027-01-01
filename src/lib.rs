// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! Ohmseek：分段精确的电力电子仿真内核。
//!
//! 两次事件之间电路是线性定常的（仿射项并进增广状态 `1`），
//! 用矩阵指数 `x(t+h) = e^{A h} x(t)` 一步跨过去：步长只由事件决定，不受刚性和容差限制。

#[macro_use]
pub mod lang;
pub mod ac;
pub mod cctl;
pub mod circuit;
pub mod cli;
pub mod cores;
pub mod ctl;
pub mod dmat;
pub mod guard;
pub mod html;
pub mod layout;
pub mod nlcap;
pub mod numfmt;
pub mod pwm;
pub mod sim;
pub mod spice;
pub mod stat;
pub mod table;
pub mod trace;
