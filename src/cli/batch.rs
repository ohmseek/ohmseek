// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `ohmseek batch 清单.txt [--jobs N] [--out 结果.csv]`：一行一个工况，写法就是 ohmseek 后面的参数。
//!
//! 先单独跑第一个，量出占多少内存，再按剩余内存和核数决定同时跑几个。名额和本机别的 Ohmseek 共用：
//! 另一个会话也在批量跑时，两边加起来不超过核数。有 `--stat` 的，结果合成一张表。

use crate::guard;
use std::collections::{HashMap, VecDeque};
use std::io::Write;
use std::process::{Child, Command, Output, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// 没量到之前，一个仿真按至少这么多内存算
const MIN_MEM: u64 = 64 << 20;
/// 第一个跑了这么久还没完，就按它目前占的内存开始放行别的
const PROBE: Duration = Duration::from_secs(20);

struct Job {
    /// 清单里的行号
    line: usize,
    args: Vec<String>,
}

/// 按空格拆开，双引号里的不拆
fn split(l: &str) -> Result<Vec<String>, String> {
    let (mut v, mut cur, mut quoted, mut any) = (vec![], String::new(), false, false);
    for ch in l.chars() {
        match ch {
            '"' => (quoted, any) = (!quoted, true),
            c if c.is_whitespace() && !quoted => {
                if any {
                    v.push(std::mem::take(&mut cur));
                }
                any = false;
            }
            c => {
                cur.push(c);
                any = true;
            }
        }
    }
    if quoted {
        return Err(tr!("引号没有配对", "unbalanced quotation mark"));
    }
    if any {
        v.push(cur);
    }
    Ok(v)
}

/// 读清单：空行和 # 开头的跳过，开头的 `ohmseek` 可写可不写；每个工况要有自己的 --out
fn parse(text: &str) -> Result<Vec<Job>, String> {
    let (mut jobs, mut outs) = (vec![], HashMap::new());
    for (i, l) in text.trim_start_matches('\u{feff}').lines().enumerate() {
        let (l, line) = (l.trim(), i + 1);
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let bad = |e: String| tr!("清单第 {line} 行：{e}", "line {line} of the list: {e}");
        let mut args = split(l).map_err(bad)?;
        if args.first().is_some_and(|a| a == "ohmseek") {
            args.remove(0);
        }
        if let Some(c) = args.first().filter(|a| a.starts_with("--") || ["batch", "report", "update"].contains(&a.as_str())) {
            return Err(bad(tr!("开头要写网表文件，不能是 {c}", "it must start with a netlist file, not {c}")));
        }
        let Some(out) = args.iter().position(|a| a == "--out").and_then(|k| args.get(k + 1)) else {
            return Err(bad(tr!("要用 --out 给出结果文件，每行一个不同的名字", "give a result file with --out, a different one on every line")));
        };
        if let Some(j) = outs.insert(out.replace('\\', "/").to_lowercase(), line) {
            return Err(bad(tr!("--out {out} 和第 {j} 行重名，会互相覆盖", "--out {out} is also used on line {j}; the results would overwrite each other")));
        }
        jobs.push(Job { line, args });
    }
    if jobs.is_empty() {
        return Err(tr!("清单里没有工况", "the list contains no cases"));
    }
    Ok(jobs)
}

/// 父进程没了，开的仿真也跟着结束，不留在后台占内存
#[cfg(windows)]
fn die_together() {
    use std::ffi::c_void;
    #[link(name = "kernel32")]
    extern "system" {
        fn CreateJobObjectW(attr: *const c_void, name: *const u16) -> *mut c_void;
        fn SetInformationJobObject(job: *mut c_void, class: i32, info: *const c_void, n: u32) -> i32;
        fn AssignProcessToJobObject(job: *mut c_void, process: *mut c_void) -> i32;
        fn GetCurrentProcess() -> *mut c_void;
    }
    /// JOBOBJECT_EXTENDED_LIMIT_INFORMATION：只用到 LimitFlags（第 16 字节起 4 个字节）
    #[repr(C, align(8))]
    struct Limits([u8; if cfg!(target_pointer_width = "64") { 144 } else { 112 }]);
    const KILL_ON_JOB_CLOSE: u32 = 0x2000;
    let mut l = Limits([0; _]);
    l.0[16..20].copy_from_slice(&KILL_ON_JOB_CLOSE.to_le_bytes());
    unsafe {
        // 句柄故意不关：进程结束时系统关掉它，里面的进程一起结束
        let j = CreateJobObjectW(std::ptr::null(), std::ptr::null());
        if !j.is_null() && SetInformationJobObject(j, 9, (&raw const l).cast(), std::mem::size_of::<Limits>() as u32) != 0 {
            AssignProcessToJobObject(j, GetCurrentProcess());
        }
    }
}

#[cfg(not(windows))]
fn die_together() {}

fn spawn(j: &Job) -> Result<Child, String> {
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut c = Command::new(exe);
    c.args(&j.args).args(["--lang", crate::lang::pick("zh", "en")]).env("OHMSEEK_NO_UPDATE_CHECK", "1");
    c.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    #[cfg(windows)]
    std::os::windows::process::CommandExt::creation_flags(&mut c, 0x0800_0000); // 不弹黑窗口
    c.spawn().map_err(|e| e.to_string())
}

/// 正在跑的一个
struct Live {
    start: Instant,
    mem: u64,
    peak: u64,
}

/// 现在能不能再开一个。`live` 是自己开的，`others` 是本机别的 Ohmseek 有几个，`est` 是估计一个要多少内存，
/// `spare` 是整机还能用多少（None = 查不到）。一个都没在跑就总能开：内存不够时它自己会排队
fn room(live: &[(u64, u64)], others: usize, slots: usize, est: Option<u64>, spare: Option<u64>) -> bool {
    if live.is_empty() {
        return true;
    }
    let Some(est) = est else { return false }; // 第一个还没量出来
    // 已经开的还会再长到 est
    let growth: u64 = live.iter().map(|&(mem, _)| est.saturating_sub(mem)).sum();
    live.len() + others < slots && spare.is_none_or(|s| s >= est + growth)
}

pub fn command(args: &[String]) -> Result<(), String> {
    let usage = || tr!("用法：ohmseek batch 清单.txt [--jobs 最多同时几个] [--out 结果.csv]\n  清单一行一个工况，写 ohmseek 后面的参数，例如：\n  a.cir --pss --stat \"iL Vo\" --no-csv --out a.csv", "usage: ohmseek batch list.txt [--jobs LARGEST_NUMBER_AT_ONCE] [--out results.csv]\n  one case per line, written as the arguments of ohmseek, for example:\n  a.cir --pss --stat \"iL Vo\" --no-csv --out a.csv");
    let opt = |k: &str| args.iter().position(|a| a == k).map(|i| args.get(i + 1).filter(|v| !v.starts_with("--")).ok_or_else(usage)).transpose();
    let file = args.first().filter(|a| !a.starts_with("--")).ok_or_else(usage)?;
    let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
    let slots = match opt("--jobs")? {
        Some(n) => n.parse::<usize>().ok().filter(|n| *n >= 1).ok_or_else(usage)?.min(cores),
        None => cores,
    };
    let text = std::fs::read_to_string(file).map_err(|e| tr!("读 {file}：{e}", "cannot read {file}: {e}"))?;
    let mut todo: VecDeque<Job> = parse(&text)?.into();
    let total = todo.len();
    let mut table: Box<dyn Write> = match opt("--out")? {
        Some(p) => Box::new(std::fs::File::create(p).map_err(|e| tr!("写 {p}：{e}", "cannot write {p}: {e}"))?),
        None => Box::new(std::io::stdout()),
    };
    let wr = |e: std::io::Error| tr!("写结果表：{e}", "cannot write the result table: {e}");
    writeln!(table, "line,exit,seconds,peak_mb,signal,{}", crate::stat::COLUMNS.join(",")).map_err(wr)?;

    die_together();
    let (tx, rx) = mpsc::channel::<(u32, Job, std::io::Result<Output>)>();
    let mut live: HashMap<u32, Live> = HashMap::new();
    let (mut done, mut failed, mut most) = (0, 0, 0);
    // 已经跑完的里面占内存最多的
    let mut seen: Option<u64> = None;
    let begin = Instant::now();
    while done < total {
        for (&pid, l) in &mut live {
            if let Some((m, p)) = guard::used_by(pid) {
                (l.mem, l.peak) = (m, l.peak.max(p));
            }
        }
        let probed = seen.or_else(|| live.values().filter(|l| l.start.elapsed() > PROBE).map(|l| l.peak).max());
        let est = probed.map(|m| live.values().map(|l| l.peak).fold(m, u64::max).max(MIN_MEM) * 5 / 4);
        let now: Vec<(u64, u64)> = live.values().map(|l| (l.mem, l.peak)).collect();
        // 有的刚开、还没登记，按进程号认自己的
        let others = guard::running().iter().filter(|r| !live.contains_key(&r.1)).count();
        if !todo.is_empty() && room(&now, others, slots, est, guard::spare()) {
            let job = todo.pop_front().unwrap();
            let line = job.line;
            let child = spawn(&job).map_err(|e| tr!("清单第 {line} 行启动不了：{e}", "cannot start line {line} of the list: {e}"))?;
            let (pid, tx) = (child.id(), tx.clone());
            live.insert(pid, Live { start: Instant::now(), mem: 0, peak: 0 });
            most = most.max(live.len());
            std::thread::spawn(move || tx.send((pid, job, child.wait_with_output())));
            continue;
        }
        let Ok((pid, job, r)) = rx.recv_timeout(Duration::from_millis(50)) else { continue };
        let l = live.remove(&pid).unwrap();
        seen = Some(seen.unwrap_or(0).max(l.peak));
        done += 1;
        let line = job.line;
        let (code, out, err) = match r {
            Ok(o) => (o.status.code().unwrap_or(-1), String::from_utf8_lossy(&o.stdout).into_owned(), String::from_utf8_lossy(&o.stderr).into_owned()),
            Err(e) => (-1, String::new(), e.to_string()),
        };
        let head = format!("{line},{code},{:.2},{:.0}", l.start.elapsed().as_secs_f64(), l.peak as f64 / 1048576.0);
        let rows: Vec<&str> = out.lines().skip_while(|l| !l.starts_with("signal,")).skip(1).collect();
        if rows.is_empty() {
            writeln!(table, "{head},{}", ",".repeat(crate::stat::COLUMNS.len())).map_err(wr)?;
        }
        for r in rows {
            writeln!(table, "{head},{r}").map_err(wr)?;
        }
        table.flush().map_err(wr)?;
        if code != 0 {
            failed += 1;
            let why: Vec<&str> = err.lines().filter(|l| !l.starts_with('{')).collect();
            let why = why[why.len().saturating_sub(6)..].join("\n    ");
            eprintln!("{}", tr!("[ohmseek] 清单第 {line} 行失败（退出码 {code}）：\n    {why}", "[ohmseek] line {line} of the list failed (exit code {code}):\n    {why}"));
        } else {
            // 成功的也可能有提示（波形抽稀、电感电流没有通路），别吞掉
            for l in err.lines().filter(|l| ["提示：", "警告：", "note: ", "warning: "].iter().any(|k| l.starts_with(&format!("[ohmseek] {k}")))) {
                eprintln!("{}", tr!("清单第 {line} 行 {l}", "line {line}: {l}"));
            }
        }
    }
    let (s, mem) = (begin.elapsed().as_secs_f64(), seen.unwrap_or(0) >> 20);
    eprintln!("{}", tr!("[ohmseek] {total} 个工况跑完，失败 {failed} 个，用时 {s:.1} s；最多同时 {most} 个，单个最多占 {mem} MB", "[ohmseek] {total} cases done, {failed} failed, {s:.1} s; at most {most} at once, at most {mem} MB each"));
    if failed > 0 {
        return Err(tr!("{failed} 个工况失败，原因见上面", "{failed} cases failed, see above"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn list_format() {
        let j = parse("# 注释\n\nohmseek a.cir --stat \"iL v(a,b)\" --out a.csv\r\n\"my dir/b.cir\" --out b.csv\n").unwrap();
        assert_eq!(j[0].args, ["a.cir", "--stat", "iL v(a,b)", "--out", "a.csv"]);
        assert_eq!((j[0].line, j[1].line, j[1].args[0].as_str()), (3, 4, "my dir/b.cir"));
        for bad in ["", "a.cir --pss", "a.cir --out x.csv\nb.cir --out X.csv", "--pss --out a.csv", "batch l.txt --out a", "a.cir --out \"x"] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn starts_by_memory_and_cores() {
        let g = 1u64 << 30;
        assert!(room(&[], 50, 8, None, Some(0))); // 总要有一个在跑
        assert!(!room(&[(g, g)], 0, 8, None, Some(60 * g))); // 第一个还没量出来
        assert!(room(&[(g, g)], 0, 8, Some(g), Some(g)));
        assert!(!room(&[(0, 0)], 0, 8, Some(g), Some(g))); // 刚开的那个还会长到 1 GB
        assert!(!room(&[(g, g); 3], 5, 8, Some(g), Some(60 * g))); // 和别的会话共用核
    }
}
