// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 别把电脑拖垮：内存或磁盘快用完时让仿真停下或排队，不等系统卡死、重启。
//!
//! 同一台电脑上同时跑的 Ohmseek 互相看得见：每个进程在 [`state_dir`] 的 `run` 目录里放一个锁着的文件，
//! 进程没了（包括被强行结束）锁就没了。内存紧张时：
//! - 刚启动的先等着，最早启动的照跑，所以总有一个在往前走；
//! - 已经在跑的：几个 Ohmseek 合计不到 1 GB，说明内存是别的程序占的，除最早的以外都暂停，等内存回来接着算；
//!   合计超过 1 GB，就停掉一个（有一个占了一半以上就停它，否则停最晚启动的），其余的等它让出内存。
//!
//! 环境变量：OHMSEEK_MAX_MEM=数字（MB），本程序用到这么多内存就停；OHMSEEK_KEEP_FREE=数字（MB），整机至少留这么多，
//! 不设时是总量的 5 %（最少 500 MB、最多 2 GB）。

use crate::cli::state_dir;
use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};
use std::time::Duration;

const MB: u64 = 1 << 20;
/// 写波形的磁盘至少留这么多
const DISK_KEEP: u64 = 1024 * MB;
/// 几个进程合计占到这么多，才算是我们占满的
const OURS: u64 = 1024 * MB;

fn env_mb(k: &str) -> Option<u64> {
    std::env::var(k).ok().and_then(|v| v.trim().parse::<u64>().ok()).map(|v| v * MB)
}

/// 整机至少留多少
fn floor(total: u64) -> u64 {
    static KEEP: OnceLock<Option<u64>> = OnceLock::new();
    KEEP.get_or_init(|| env_mb("OHMSEEK_KEEP_FREE")).unwrap_or((total / 20).clamp(500 * MB, 2048 * MB))
}

#[derive(Debug, PartialEq)]
enum Act {
    Go,
    Wait,
    Stop,
}

/// 整机内存低于该留的量时怎么办。`all` 是正在跑的各个进程占的内存，按启动先后排，`me` 是自己在里面的位置
fn decide(all: &[u64], me: usize) -> Act {
    let sum: u64 = all.iter().sum();
    if sum < OURS {
        return if me == 0 { Act::Go } else { Act::Wait };
    }
    let big = (0..all.len()).max_by_key(|&i| all[i]).unwrap_or(0);
    let victim = if all[big] * 2 > sum { big } else { all.len() - 1 };
    if victim == me { Act::Stop } else { Act::Wait }
}

/// 自己的登记：文件（锁着）、文件名。文件名是「启动时刻_进程号」，按名字排就是按先后排
static ME: Mutex<Option<(File, PathBuf)>> = Mutex::new(None);

fn run_dir() -> Option<PathBuf> {
    let d = state_dir()?.join("run");
    std::fs::create_dir_all(&d).ok()?;
    Some(d)
}

/// 本机正在跑的 Ohmseek：(文件名, 进程号)，按启动先后。顺手清掉已经不在了的
pub fn running() -> Vec<(String, u32)> {
    let mine = ME.lock().ok().and_then(|m| m.as_ref().map(|m| m.1.clone()));
    let Some(d) = run_dir().and_then(|d| std::fs::read_dir(d).ok()) else { return vec![] };
    let mut v = vec![];
    for p in d.flatten().map(|e| e.path()) {
        let Some(n) = p.file_name().and_then(|n| n.to_str()) else { continue };
        let Some(pid) = n.split_once('_').and_then(|(_, p)| p.parse().ok()) else { continue };
        if mine.as_ref() != Some(&p) {
            let Ok(f) = File::open(&p) else { continue };
            if f.try_lock().is_ok() {
                let _ = std::fs::remove_file(&p); // 锁得上，说明主人已经不在了
                continue;
            }
        }
        v.push((n.to_string(), pid));
    }
    v.sort();
    v
}

/// 登记自己；内存紧张、又有更早启动的在跑，就等到轮到自己再开始。登记不了（目录不能写）就当只有自己
pub fn enter() {
    let ms = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_millis());
    let Some(d) = run_dir() else { return };
    let name = format!("{ms:015}_{}", std::process::id());
    // 先用别的名字建好、锁上，再改成正式的名字：别人看到时一定已经锁着
    let (tmp, p) = (d.join(format!("new-{name}")), d.join(&name));
    let Ok(f) = File::create(&tmp) else { return };
    if f.try_lock().is_err() || std::fs::rename(&tmp, &p).is_err() {
        let _ = std::fs::remove_file(&tmp);
        return;
    }
    if let Ok(mut m) = ME.lock() {
        *m = Some((f, p));
    }
    pause(|total, avail| {
        let v = running();
        avail < 2 * floor(total) && v.first().is_some_and(|f| *f.0 != name)
    });
}

/// 注销
pub fn leave() {
    if let Some((f, p)) = ME.lock().ok().and_then(|mut m| m.take()) {
        let _ = std::fs::remove_file(p);
        drop(f);
    }
}

/// `low(总量, 可用)` 成立就一直等，只提示一次
fn pause(low: impl Fn(u64, u64) -> bool) {
    let mut told = false;
    while let Some((total, avail, _)) = usage() {
        if !low(total, avail) {
            break;
        }
        if !told {
            told = true;
            let a = avail / MB;
            eprintln!("{}", tr!("[ohmseek] 电脑只剩 {a} MB 内存，先等别的仿真跑完或内存空出来，再接着算", "[ohmseek] only {a} MB of memory left on this computer; waiting for other simulations to finish or memory to be freed"));
        }
        std::thread::sleep(Duration::from_millis(300));
    }
}

/// 仿真每几千个子步调一次：内存够就继续，不够就按 [`decide`] 等或者返回错误；查不到（系统不支持）就当没事
pub fn memory() -> Result<(), String> {
    static CAP: OnceLock<Option<u64>> = OnceLock::new();
    let cap = *CAP.get_or_init(|| env_mb("OHMSEEK_MAX_MEM"));
    let Some((total, avail, own)) = usage() else { return Ok(()) };
    if let Some(c) = cap.filter(|c| own > *c) {
        let (own, c) = (own / MB, c / MB);
        return Err(tr!("本程序占了 {own} MB 内存，超过 OHMSEEK_MAX_MEM 设的 {c} MB，仿真停下", "this program uses {own} MB of memory, above the {c} MB set by OHMSEEK_MAX_MEM; simulation stopped"));
    }
    if avail >= floor(total) {
        return Ok(());
    }
    let stop = std::cell::Cell::new(false);
    pause(|total, avail| {
        if avail >= floor(total) {
            return false;
        }
        let pid = std::process::id();
        let mut v: Vec<u32> = running().into_iter().map(|r| r.1).collect();
        if !v.contains(&pid) {
            v = vec![pid]; // 没登记上
        }
        let all: Vec<u64> = v.iter().map(|&p| used_by(p).map_or(0, |u| u.0)).collect();
        let act = decide(&all, v.iter().position(|&p| p == pid).unwrap_or(0));
        stop.set(act == Act::Stop);
        act == Act::Wait
    });
    if !stop.get() {
        return Ok(());
    }
    let (own, avail) = (own / MB, avail / MB);
    Err(tr!("内存快用完了，仿真停下：本程序占 {own} MB，电脑还剩 {avail} MB", "running out of memory, simulation stopped: this program uses {own} MB and the computer has {avail} MB left"))
}

/// 整机还能再用多少内存（已经扣掉该留的）
pub fn spare() -> Option<u64> {
    usage().map(|(total, avail, _)| avail.saturating_sub(2 * floor(total)))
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
fn usage() -> Option<(u64, u64, u64)> {
    let (total, avail) = machine()?;
    Some((total, avail, used_by(std::process::id())?.0))
}

/// (整机内存, 可用)
#[cfg(windows)]
fn machine() -> Option<(u64, u64)> {
    #[repr(C)]
    #[derive(Default)]
    struct Status {
        len: u32,
        load: u32,
        /// 物理总量、物理可用、提交上限、提交可用、虚拟总量、虚拟可用、扩展
        v: [u64; 7],
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GlobalMemoryStatusEx(s: *mut Status) -> i32;
    }
    let mut s = Status { len: std::mem::size_of::<Status>() as u32, ..Default::default() };
    // 物理内存和提交额度（内存 + 页面文件）哪个先见底都会出事
    (unsafe { GlobalMemoryStatusEx(&mut s) } != 0).then(|| (s.v[0], s.v[1].min(s.v[3])))
}

/// 一个进程占的内存：(现在, 最多的时候)
#[cfg(windows)]
pub fn used_by(pid: u32) -> Option<(u64, u64)> {
    use std::ffi::c_void;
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
        fn OpenProcess(access: u32, inherit: i32, pid: u32) -> *mut c_void;
        fn CloseHandle(h: *mut c_void) -> i32;
        fn K32GetProcessMemoryInfo(p: *mut c_void, c: *mut Counters, n: u32) -> i32;
    }
    const QUERY_LIMITED: u32 = 0x1000;
    let n = std::mem::size_of::<Counters>() as u32;
    let mut c = Counters { cb: n, ..Default::default() };
    unsafe {
        let h = OpenProcess(QUERY_LIMITED, 0, pid);
        if h.is_null() {
            return None;
        }
        let ok = K32GetProcessMemoryInfo(h, &mut c, n);
        CloseHandle(h);
        (ok != 0).then_some((c.v[6] as u64, c.v[7] as u64))
    }
}

#[cfg(target_os = "linux")]
fn proc_kb(file: &str, key: &str) -> Option<u64> {
    let t = std::fs::read_to_string(file).ok()?;
    t.lines().find_map(|l| l.strip_prefix(key))?.split_whitespace().next()?.parse::<u64>().ok().map(|v| v * 1024)
}

#[cfg(target_os = "linux")]
fn machine() -> Option<(u64, u64)> {
    Some((proc_kb("/proc/meminfo", "MemTotal:")?, proc_kb("/proc/meminfo", "MemAvailable:")?))
}

#[cfg(target_os = "linux")]
pub fn used_by(pid: u32) -> Option<(u64, u64)> {
    let f = format!("/proc/{pid}/status");
    Some((proc_kb(&f, "VmRSS:")?, proc_kb(&f, "VmHWM:")?))
}

#[cfg(not(any(windows, target_os = "linux")))]
fn machine() -> Option<(u64, u64)> {
    None
}

#[cfg(not(any(windows, target_os = "linux")))]
pub fn used_by(_: u32) -> Option<(u64, u64)> {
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
    fn who_waits_and_who_stops() {
        let g = 1024 * MB;
        // 内存是别的程序占的：最早的照跑，别的等
        assert_eq!(decide(&[200 * MB], 0), Act::Go);
        assert_eq!([0, 1, 2].map(|i| decide(&[40 * MB; 3], i)), [Act::Go, Act::Wait, Act::Wait]);
        // 我们占满的：占了一半以上的停；差不多大的停最晚启动的
        assert_eq!(decide(&[10 * g], 0), Act::Stop);
        assert_eq!([0, 1, 2].map(|i| decide(&[30 * g, 40 * MB, 40 * MB], i)), [Act::Stop, Act::Wait, Act::Wait]);
        assert_eq!([0, 1, 2].map(|i| decide(&[g, g, g], i)), [Act::Wait, Act::Wait, Act::Stop]);
    }

    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn reads_this_machine() {
        let (total, avail, own) = usage().unwrap();
        assert!(total > 256 * MB && avail <= total && own > MB / 4 && own < total, "{total} {avail} {own}");
    }
}
