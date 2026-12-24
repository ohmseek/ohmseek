// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 大小核处理器上让仿真能用大核。
//!
//! Windows 11 把低于普通优先级、又没有窗口的进程当成省电任务，全放到小核上跑。由脚本、计划任务或 AI 助手在后台
//! 启动仿真时常会这样，同时跑很多个工况会慢好几倍。这里只关掉本进程的省电调度，不改优先级，该让路时照样让路。

/// 命令行程序在 `main` 开头调一次；系统不支持就当没调过
#[cfg(windows)]
pub fn allow_big_cores() {
    #[repr(C)]
    struct PowerThrottling {
        version: u32,
        control_mask: u32,
        state_mask: u32,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentProcess() -> *mut std::ffi::c_void;
        fn SetProcessInformation(process: *mut std::ffi::c_void, class: i32, info: *const PowerThrottling, size: u32) -> i32;
    }
    // ProcessPowerThrottling = 4；control 置 EXECUTION_SPEED、state 为 0 = 明确要求不省电
    let info = PowerThrottling { version: 1, control_mask: 1, state_mask: 0 };
    unsafe {
        SetProcessInformation(GetCurrentProcess(), 4, &info, std::mem::size_of::<PowerThrottling>() as u32);
    }
}

#[cfg(not(windows))]
pub fn allow_big_cores() {}
