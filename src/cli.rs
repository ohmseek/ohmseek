// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 三个命令行程序共用的外壳：定语言、打印错误、存出错报告、程序末尾的提示。
//! 联网只有两处，都在这个目录里：`report`（用户按回车才发）和 `update`（每天问一次最新版本号，可以关）。

pub mod batch;
pub mod json;
pub mod net;
pub mod report;
pub mod update;

use crate::lang;
use std::path::{Path, PathBuf};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// 本机存放出错报告、联系方式、更新检查结果的目录。测试用环境变量 OHMSEEK_HOME 指到别处
pub fn state_dir() -> Option<PathBuf> {
    let var = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    let d = var("OHMSEEK_HOME").or_else(|| {
        if cfg!(windows) {
            var("LOCALAPPDATA").map(|d| d.join("Ohmseek"))
        } else {
            var("XDG_STATE_HOME").or_else(|| var("HOME").map(|h| h.join(".local/state"))).map(|d| d.join("ohmseek"))
        }
    })?;
    std::fs::create_dir_all(&d).ok()?;
    Some(d)
}

/// 先写临时文件再改名：同时跑很多个也不会读到半份
fn write_atomic(p: &Path, s: &str) -> std::io::Result<()> {
    let t = p.with_extension(format!("tmp{}", std::process::id()));
    let r = std::fs::write(&t, s).and_then(|_| std::fs::rename(&t, p));
    if r.is_err() {
        let _ = std::fs::remove_file(&t);
    }
    r
}

/// 独占地新建一个标记文件；已经有了返回 false。用来保证「只做一次」
fn claim(p: &Path) -> bool {
    std::fs::OpenOptions::new().write(true).create_new(true).open(p).is_ok()
}

fn now() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// 提示里给用户照抄的程序名：发行包在 PowerShell 里要写 `.\ohmseek`
fn shown_command() -> &'static str {
    match (update::package_dir().is_some(), cfg!(windows)) {
        (false, _) => "ohmseek",
        (_, true) => ".\\ohmseek",
        _ => "./ohmseek",
    }
}

/// 命令行程序的 `main`。`run` 收到去掉 `--lang` 的参数；返回 Err = 打印错误，退出码 2
pub fn main(prog: &'static str, run: fn(Vec<String>) -> Result<(), String>) {
    crate::cores::allow_big_cores();
    let argv: Vec<String> = std::env::args_os().skip(1).map(|a| a.to_string_lossy().into_owned()).collect();
    let args = lang::init(argv.clone());
    let first = args.as_ref().ok().and_then(|a| a.first()).cloned();
    let first = first.as_deref();
    if matches!(first, Some("--version" | "-V")) {
        println!("{prog} {VERSION}");
        return;
    }
    // ohmseek 的子命令：本身就是反馈 / 更新，出错不再存报告，也不再提示
    if let ("ohmseek", Ok(a), Some(cmd @ ("report" | "update" | update::CHECK))) = (prog, &args, first) {
        let r = match cmd {
            "report" => report::command(&a[1..]),
            "update" => update::command(&a[1..]),
            _ => {
                update::background_check();
                Ok(())
            }
        };
        if let Err(e) = r {
            eprintln!("[ohmseek] {e}");
            std::process::exit(2);
        }
        return;
    }
    report::watch_panics(prog, argv.clone());
    update::start_check();
    // batch 自己不算，只给它开的那些仿真算名额
    if !matches!(first, None | Some("batch" | "model")) {
        crate::guard::enter();
    }
    let r = args.and_then(run);
    crate::guard::leave();
    match &r {
        Ok(()) => report::first_run_tip(),
        Err(e) => {
            eprintln!("{}", tr!("[{prog}] 错误：{e}", "[{prog}] error: {e}"));
            report::on_error(prog, &argv, e, report::is_suspect(e));
        }
    }
    if let Some(n) = update::notice() {
        eprintln!("{n}");
    }
    if r.is_err() {
        std::process::exit(2);
    }
}
