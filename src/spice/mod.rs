// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 器件级仿真：读厂家的 SPICE 模型，和整机仿真配合用。
//!
//! - [`net`] / [`sim`]：自带的 SPICE 内核（网表 → 方程；牛顿迭代 + TR-BDF2 变步长）；
//! - [`device`]：网表里写 `M … model=名字`，从厂家模型算出整机仿真要的 ron、vf、rd 和 Coss 表；
//! - [`zoom`]：整机跑完后挑一次开关，从那一刻的电流电压起跑，用厂家模型重算几百纳秒。

pub mod cmd;
pub mod device;
pub mod expr;
pub mod lu;
pub mod net;
pub mod sim;
mod vdmos;
pub mod zoom;
