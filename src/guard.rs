// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 别把电脑拖垮：内存或磁盘快用完时让仿真报错停下，不等系统卡死、重启。
//!
//! 环境变量 OHMSEEK_MAX_MEM=数字（MB）：本程序用到这么多内存就停。不设就只看整机还剩多少。

use std::path::Path;

const MB: u64 = 1 << 20;
/// 写波形的磁盘至少留这么多
const DISK_KEEP: u64 = 1024 * MB;

/// 该不该停：整机可用不到总量的 5 %（至少 500 MB，最多按 2 GB 算），而且本程序自己占了 1 GB 以上（别的程序占满的不归我们停）
fn too_much(total: u64, avail: u64, own: u64, cap: Option<u64>) -> bool {
    cap.is_some_and(|c| own > c) || (own > 1024 * MB && avail < (total / 20).clamp(500 * MB, 2048 * MB))
}

/// 内存快用完时返回错误。仿真每几千个子步调一次；查不到（系统不支持）就当没事
pub fn memory() -> Result<(), String> {
    static CAP: std::sync::OnceLock<Option<u64>> = std::sync::OnceLock::new();
    let cap = *CAP.get_or_init(|| std::env::var("OHMSEEK_MAX_MEM").ok().and_then(|v| v.trim().parse::<u64>().ok()).map(|v| v * MB));
    let Some((total, avail, own)) = usage() else { return Ok(()) };
    if !too_much(total, avail, own, cap) {
        return Ok(());
    }
    let (own, avail) = (own / MB, avail / MB);
    if let Some(c) = cap.filter(|c| own * MB >= *c) {
        let c = c / MB;
        return Err(tr!("本程序占了 {own} MB 内存，超过 OHMSEEK_MAX_MEM 设的 {c} MB，仿真停下", "this program uses {own} MB of memory, above the {c} MB set by OHMSEEK_MAX_MEM; simulation stopped"));
    }
    Err(tr!("内存快用完了，仿真停下：本程序占 {own} MB，电脑还剩 {avail} MB", "running out of memory, simulation stopped: this program uses {own} MB and the computer has {avail} MB left"))
}

/// 文件所在磁盘快满时返回错误
pub fn disk(file: &Path) -> Result<(), String> {
    match free(file) {
        Some(b) if b < DISK_KEEP => {
            let (b, f) = (b / MB, file.display());
            Err(tr!("磁盘快满了，仿真停下：写 {f} 的磁盘只剩 {b} MB。用 --keep 少记几个信号，或缩短 --trace、--tend", "the disk is almost full, simulation stopped: only {b} MB left where {f} is written. Record fewer signals with --keep, or shorten --trace or --tend"))
        }
        _ => Ok(()),
    }
}

/// (整机内存, 可用, 本程序占用)，字节
#[cfg(windows)]
fn usage() -> Option<(u64, u64, u64)> {
    #[repr(C)]
    #[derive(Default)]
    struct Status {
        len: u32,
        load: u32,
        /// 物理总量、物理可用、提交上限、提交可用、虚拟总量、虚拟可用、扩展
        v: [u64; 7],
    }
    #[repr(C)]
    #[derive(Default)]
    struct Counters {
        cb: u32,
        faults: u32,
        /// 峰值工作集、工作集、四个分页池量、已提交、峰值已提交
        v: [usize; 8],
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentProcess() -> *mut std::ffi::c_void;
        fn GlobalMemoryStatusEx(s: *mut Status) -> i32;
        fn K32GetProcessMemoryInfo(p: *mut std::ffi::c_void, c: *mut Counters, n: u32) -> i32;
    }
    let (ns, nc) = (std::mem::size_of::<Status>() as u32, std::mem::size_of::<Counters>() as u32);
    let mut s = Status { len: ns, ..Default::default() };
    let mut c = Counters { cb: nc, ..Default::default() };
    unsafe {
        if GlobalMemoryStatusEx(&mut s) == 0 || K32GetProcessMemoryInfo(GetCurrentProcess(), &mut c, nc) == 0 {
            return None;
        }
    }
    // 物理内存和提交额度（内存 + 页面文件）哪个先见底都会出事
    Some((s.v[0], s.v[1].min(s.v[3]), c.v[6] as u64))
}

#[cfg(target_os = "linux")]
fn usage() -> Option<(u64, u64, u64)> {
    let kb = |file: &str, key: &str| -> Option<u64> {
        let t = std::fs::read_to_string(file).ok()?;
        t.lines().find_map(|l| l.strip_prefix(key))?.split_whitespace().next()?.parse::<u64>().ok().map(|v| v * 1024)
    };
    Some((kb("/proc/meminfo", "MemTotal:")?, kb("/proc/meminfo", "MemAvailable:")?, kb("/proc/self/status", "VmRSS:")?))
}

#[cfg(not(any(windows, target_os = "linux")))]
fn usage() -> Option<(u64, u64, u64)> {
    None
}

#[cfg(windows)]
fn free(file: &Path) -> Option<u64> {
    use std::os::windows::ffi::OsStrExt;
    #[link(name = "kernel32")]
    extern "system" {
        fn GetDiskFreeSpaceExW(dir: *const u16, avail: *mut u64, total: *mut u64, free: *mut u64) -> i32;
    }
    let dir = std::path::absolute(file).ok()?.parent()?.to_path_buf();
    let w: Vec<u16> = dir.as_os_str().encode_wide().chain([0]).collect();
    let mut a = 0;
    let ok = unsafe { GetDiskFreeSpaceExW(w.as_ptr(), &mut a, std::ptr::null_mut(), std::ptr::null_mut()) };
    (ok != 0).then_some(a)
}

/// 别的系统不查，写满时由写文件的错误报出来
#[cfg(not(windows))]
fn free(_: &Path) -> Option<u64> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stops_only_when_we_are_the_cause() {
        let g = 1024 * MB;
        assert!(!too_much(16 * g, 8 * g, 6 * g, None)); // 还宽裕
        assert!(too_much(16 * g, 700 * MB, 10 * g, None)); // 我们占满的
        assert!(!too_much(16 * g, 300 * MB, 200 * MB, None)); // 别的程序占满的
        assert!(!too_much(256 * g, 3 * g, 200 * g, None)); // 大内存机器按 2 GB 算，不提早停
        assert!(too_much(16 * g, 12 * g, 600 * MB, Some(500 * MB))); // 自己设的上限
    }

    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn reads_this_machine() {
        let (total, avail, own) = usage().unwrap();
        assert!(total > 256 * MB && avail <= total && own > MB / 4 && own < total, "{total} {avail} {own}");
    }
}
