// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 新版提示和 `ohmseek update`。只对发行包有效（程序旁边有 MANIFEST.sha256），自己编译的不联网、不提示。
//!
//! - 提示：每天最多问一次最新版本号，由另起的后台进程去问，不等它，结果下次运行时显示；问不到就算了。
//!   只读 Gitee / GitHub 的公开发行版信息，不带任何本机内容。`update --off` 关掉。
//! - 更新：用户运行 `update` 才下载精简包，核对 SHA-256、试运行，再换文件。用户改过的例子不动，旧文件留一份可退回。
//!
//! 发行说明里可以藏一行给程序看的摘要（网页上不显示），没有这行就只提示版本号：
//! `<!-- ohmseek zh="……" en="…" wrong-before="0.4.0" -->`；wrong-before = 比它旧的版本会算错。

use super::{claim, json, net, now, shown_command, state_dir, write_atomic, VERSION};
use crate::cctl::{no_window, sha256_hex};
use crate::lang;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

/// 后台检查用的内部子命令
pub const CHECK: &str = "__update-check";
const MANIFEST: &str = "MANIFEST.sha256";
const SITES: [(&str, &str); 2] = [
    ("https://gitee.com/api/v5/repos/ohmseek/ohmseek/releases/latest", "https://gitee.com/ohmseek/ohmseek/releases/download"),
    ("https://api.github.com/repos/ohmseek/ohmseek/releases/latest", "https://github.com/ohmseek/ohmseek/releases/download"),
];

type Version = (u32, u32, u32);

fn version(s: &str) -> Option<Version> {
    let v: Vec<u32> = s.trim().trim_start_matches('v').split('.').map(|x| x.parse().ok()).collect::<Option<_>>()?;
    if let [a, b, c] = v[..] { Some((a, b, c)) } else { None }
}

fn show(v: Version) -> String {
    format!("{}.{}.{}", v.0, v.1, v.2)
}

fn current() -> Version {
    version(VERSION).unwrap_or_default()
}

pub fn exe_dir() -> Option<PathBuf> {
    std::env::current_exe().ok()?.parent().map(Path::to_path_buf)
}

/// 发行包的目录；自己编译的返回 None
pub fn package_dir() -> Option<PathBuf> {
    exe_dir().filter(|d| d.join(MANIFEST).is_file())
}

// ---------------------------------------------------------------- 最新版信息

struct Release {
    version: Version,
    body: String,
}

/// （接口，下载地址）；测试时用环境变量指到本机
fn sites() -> Vec<(String, String)> {
    match std::env::var("OHMSEEK_UPDATE_URL").ok().filter(|u| net::is_local(u)) {
        Some(u) => vec![(format!("{u}/latest"), format!("{u}/download"))],
        None => SITES.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
    }
}

fn fetch() -> Result<Release, String> {
    let mut why = String::new();
    for (api, _) in sites() {
        match net::get(&api, 20) {
            Ok(t) => {
                if let Some(v) = json::get(&t, "tag_name").and_then(|t| version(&t)) {
                    return Ok(Release { version: v, body: json::get(&t, "body").unwrap_or_default() });
                }
                why = tr!("{api} 的回答看不懂", "unexpected answer from {api}");
            }
            Err(e) => why = e,
        }
    }
    Err(tr!("查不到最新版本：{why}", "cannot look up the latest version: {why}"))
}

/// 摘要行里的一项；去掉控制字符，限长
fn note(body: &str, key: &str) -> String {
    let find = || {
        let s = &body[body.find("<!-- ohmseek ")?..];
        let s = &s[..s.find("-->")?];
        let s = &s[s.find(&format!(" {key}=\""))? + key.len() + 3..];
        Some(s[..s.find('"')?].chars().filter(|c| !c.is_control()).take(120).collect())
    };
    find().unwrap_or_default()
}

// ---------------------------------------------------------------- 提示

fn today() -> u64 {
    now() / 86400
}

fn check_is_off(d: &Path) -> bool {
    d.join("update-off").exists() || std::env::var_os("OHMSEEK_NO_UPDATE_CHECK").is_some_and(|v| !v.is_empty())
}

/// 程序开头调：今天还没查过就另起进程去查。很多个同时跑，只有抢到标记文件的那个去查
pub fn start_check() {
    let (Some(pkg), Some(d)) = (package_dir(), state_dir()) else { return };
    if check_is_off(&d) || !claim(&d.join(format!("check-{}", today()))) {
        return;
    }
    for e in std::fs::read_dir(&d).into_iter().flatten().flatten() {
        let n = e.file_name().to_string_lossy().into_owned();
        let day = n.strip_prefix("check-").or_else(|| n.strip_prefix("shown-")).and_then(|r| r.split('-').next()?.parse::<u64>().ok());
        if day.is_some_and(|x| x < today()) {
            let _ = std::fs::remove_file(e.path());
        }
    }
    keep_std_handles_private();
    let mut c = Command::new(pkg.join(if cfg!(windows) { "ohmseek.exe" } else { "ohmseek" }));
    no_window(&mut c);
    let _ = c.arg(CHECK).current_dir(&d).stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).spawn();
}

/// 后台进程不能拿着本程序的输出管道，否则等输出结束的调用方要陪它等到查完。
/// 标准库给子进程传输出时另外复制句柄，所以这里去掉继承不影响后面调编译器
#[cfg(windows)]
fn keep_std_handles_private() {
    use std::ffi::c_void;
    #[link(name = "kernel32")]
    extern "system" {
        fn GetStdHandle(n: u32) -> *mut c_void;
        fn SetHandleInformation(h: *mut c_void, mask: u32, flags: u32) -> i32;
    }
    for n in [-10i32, -11, -12] {
        unsafe { SetHandleInformation(GetStdHandle(n as u32), 1, 0) };
    }
}

#[cfg(not(windows))]
fn keep_std_handles_private() {}

/// 后台进程：查到就写进缓存，查不到不吭声
pub fn background_check() {
    if let (Some(d), Ok(r)) = (state_dir(), fetch()) {
        remember(&d, &r);
    }
}

fn remember(d: &Path, r: &Release) {
    let q = json::quote;
    let s = format!(
        "{{\"latest\":{},\"zh\":{},\"en\":{},\"wrong_before\":{}}}",
        q(&show(r.version)), q(&note(&r.body, "zh")), q(&note(&r.body, "en")), q(&note(&r.body, "wrong-before"))
    );
    let _ = write_atomic(&d.join("latest.json"), &s);
}

/// 有新版时末尾那行提示：平常一天一次，旧版会算错的每次都提示
pub fn notice() -> Option<String> {
    package_dir()?;
    let d = state_dir()?;
    if check_is_off(&d) {
        return None;
    }
    let t = std::fs::read_to_string(d.join("latest.json")).ok()?;
    let v = version(&json::get(&t, "latest")?).filter(|v| *v > current())?;
    let wrong = json::get(&t, "wrong_before").and_then(|w| version(&w)).is_some_and(|w| current() < w);
    if !wrong && !claim(&d.join(format!("shown-{}-{}", today(), show(v)))) {
        return None;
    }
    let what = json::get(&t, lang::pick("zh", "en")).filter(|s| !s.is_empty());
    let what = what.map_or(String::new(), |s| tr!("：{s}", ": {s}"));
    let (c, v) = (shown_command(), show(v));
    Some(if wrong {
        tr!("[ohmseek] ★ 重要：现在用的 {VERSION} 有些情况会算错，新版 {v} 已改正{what}。运行 `{c} update` 更新。", "[ohmseek] IMPORTANT: this version ({VERSION}) gives wrong results in some cases; fixed in {v}{what}. Run `{c} update`.")
    } else {
        tr!("[ohmseek] 有新版 {v}{what}。运行 `{c} update` 更新。", "[ohmseek] Version {v} is available{what}. Run `{c} update`.")
    })
}

// ---------------------------------------------------------------- update 命令

fn usage() -> String {
    let c = shown_command();
    tr!(
        "用法：{c} update            更新到最新版；改过的例子不动，旧文件留一份\n      {c} update --check    只看有没有新版\n      {c} update --rollback 退回更新前的版本\n      {c} update --off      关掉每天一次的新版检查（--on 再打开）",
        "usage: {c} update            update to the latest version; files you changed are kept, old files are backed up\n       {c} update --check    only look for a new version\n       {c} update --rollback go back to the version before the update\n       {c} update --off      turn off the daily check for a new version (--on turns it back on)"
    )
}

pub fn command(a: &[String]) -> Result<(), String> {
    let io = |e: std::io::Error| tr!("写用户目录失败：{e}", "cannot write the user folder: {e}");
    let what = match a {
        [] => "",
        [k] => k.as_str(),
        _ => return Err(usage()),
    };
    match what {
        "--off" | "--on" => {
            let f = state_dir().ok_or_else(|| tr!("本机没有可以写的用户目录", "no writable user folder on this computer"))?.join("update-off");
            if what == "--off" {
                std::fs::write(&f, "").map_err(io)?;
                println!("{}", tr!("已关掉新版检查，不再联网查版本。", "The daily check is off; Ohmseek no longer looks for new versions."));
            } else {
                if f.exists() {
                    std::fs::remove_file(&f).map_err(io)?;
                }
                println!("{}", tr!("已打开新版检查，每天最多查一次。", "The daily check is on, at most once a day."));
            }
            return Ok(());
        }
        "" | "--check" | "--rollback" => {}
        _ => return Err(usage()),
    }
    if what == "--check" {
        let r = fetch()?;
        if let Some(d) = state_dir() {
            remember(&d, &r);
        }
        let v = show(r.version);
        println!("{}", if r.version > current() { tr!("有新版 {v}，现在是 {VERSION}。{}", "Version {v} is available; this is {VERSION}. {}", note(&r.body, lang::pick("zh", "en"))) } else { tr!("已经是最新版 {VERSION}。", "{VERSION} is the latest version.") });
        return Ok(());
    }
    let root = package_dir().filter(|_| cfg!(windows)).ok_or_else(|| {
        tr!("这不是 Windows 发行包，不能自动更新。源码用 git pull 取新版再编译", "this is not the Windows package, so it cannot update itself. For a source checkout, use git pull and build again")
    })?;
    let stage = Stage::new(&root)?;
    if what == "--rollback" {
        let b = backups(&root).pop().ok_or_else(|| tr!("没有可以退回的旧版本", "there is no earlier version to go back to"))?;
        let v = b.file_name().unwrap().to_string_lossy().trim_start_matches("backup-").to_string();
        // 先挪进工作目录，换完留下的空壳随它一起删
        let from = stage.dir.join("old");
        std::fs::rename(&b, &from).map_err(|e| tr!("移动 {}：{e}", "cannot move {}: {e}", b.display()))?;
        let r = swap(&from, &root, &root.join(format!("backup-{VERSION}")));
        if r.is_err() {
            let _ = std::fs::rename(&from, &b);
        }
        report_kept(&r?, &root);
        println!("{}", tr!("已退回 {v}。", "Back to {v}."));
        return Ok(());
    }
    let r = fetch()?;
    let v = show(r.version);
    if r.version <= current() {
        println!("{}", tr!("已经是最新版 {VERSION}。", "{VERSION} is the latest version."));
        return Ok(());
    }
    let name = format!("ohmseek-{v}-windows-x64-lite.zip");
    let want = r.body.lines().find_map(|l| l.trim().strip_suffix(name.as_str()).map(|h| h.trim().to_ascii_lowercase())).filter(|h| h.len() == 64);
    let want = want.ok_or_else(|| tr!("{v} 的发行说明里没有 {name} 的校验值，没有更新", "the {v} release notes have no checksum for {name}; nothing was changed"))?;
    eprintln!("{}", tr!("正在下载 {v}（约 2 MB）……", "Downloading {v} (about 2 MB)..."));
    let mut why = String::new();
    let got = sites().iter().any(|(_, base)| {
        let r = net::download(&format!("{base}/v{v}/{name}"), &stage.dir, "new.zip").and_then(|_| {
            let b = std::fs::read(stage.dir.join("new.zip")).map_err(|e| e.to_string())?;
            if sha256_hex(&b) == want { Ok(()) } else { Err(tr!("校验值对不上", "checksum mismatch")) }
        });
        r.map_err(|e| why = e).is_ok()
    });
    if !got {
        return Err(tr!("下载失败：{why}。没有改动任何文件", "download failed: {why}. Nothing was changed"));
    }
    net::unzip(&stage.dir, "new.zip").map_err(|e| tr!("解压失败：{e}。没有改动任何文件", "cannot unpack: {e}. Nothing was changed"))?;
    let new = stage.dir.join(name.trim_end_matches(".zip"));
    // 换之前先试运行一次：被杀毒软件拦掉、文件坏了，都在这里停下
    let mut t = Command::new(new.join("ohmseek.exe"));
    no_window(&mut t);
    let o = t.arg("--version").output().map_err(|e| tr!("新版程序运行不起来：{e}。没有改动任何文件", "the new program does not run: {e}. Nothing was changed"))?;
    if String::from_utf8_lossy(&o.stdout).trim() != format!("ohmseek {v}") {
        return Err(tr!("新版程序运行不正常，没有改动任何文件", "the new program does not work; nothing was changed"));
    }
    let backup = root.join(format!("backup-{VERSION}"));
    let kept = swap(&new, &root, &backup)?;
    // 旧版只留最近一份
    for b in backups(&root).into_iter().filter(|b| *b != backup) {
        let _ = std::fs::remove_dir_all(b);
    }
    // 用户改过的文件，新版原件另放一处给他对照
    let beside = root.join(format!("new-files-{v}"));
    for p in &kept {
        let to = beside.join(p);
        let _ = std::fs::create_dir_all(to.parent().unwrap()).and_then(|_| std::fs::copy(new.join(p), &to));
    }
    report_kept(&kept, &beside);
    let c = shown_command();
    println!("{}", tr!("已更新到 {v}。{}\n旧文件在 {}，要退回运行 `{c} update --rollback`。", "Updated to {v}. {}\nThe old files are in {}; to go back, run `{c} update --rollback`.", note(&r.body, lang::pick("zh", "en")), backup.display()));
    Ok(())
}

fn report_kept(kept: &[String], beside: &Path) {
    if !kept.is_empty() {
        let l = kept.join("\n  ");
        println!("{}", tr!("这些文件您改过，没有动（对照用的原件在 {}）：\n  {l}", "You changed these files, so they were left alone (originals for comparison in {}):\n  {l}", beside.display()));
    }
}

/// 换文件用的工作目录，放在程序目录里（同一个盘才能直接改名），用完删掉；同时起锁的作用
struct Stage {
    dir: PathBuf,
}

impl Stage {
    fn new(root: &Path) -> Result<Stage, String> {
        let dir = root.join(".ohmseek-update");
        if let Ok(m) = std::fs::metadata(&dir).and_then(|m| m.modified()) {
            // 上次更新中途断电之类留下的
            if m.elapsed().is_ok_and(|t| t.as_secs() > 1800) {
                let _ = std::fs::remove_dir_all(&dir);
            }
        }
        match std::fs::create_dir(&dir) {
            Ok(()) => Ok(Stage { dir }),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => Err(tr!("另一个更新正在进行；确定没有的话，删掉 {} 再试", "another update is running; if not, delete {} and try again", dir.display())),
            Err(e) => Err(tr!("程序目录 {} 写不进去：{e}", "cannot write to the program folder {}: {e}", root.display())),
        }
    }
}

impl Drop for Stage {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

/// 备份目录，旧的在前
fn backups(root: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(root).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.join(MANIFEST).is_file() && p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("backup-"))).collect();
    v.sort_by_key(|p| std::fs::metadata(p.join(MANIFEST)).and_then(|m| m.modified()).ok());
    v
}

/// 相对路径 → sha256。出现绝对路径、`..` 整份不认
fn manifest(dir: &Path) -> Result<BTreeMap<String, String>, String> {
    let f = dir.join(MANIFEST);
    let bad = |e: String| tr!("{} 不对：{e}", "bad {}: {e}", f.display());
    let t = std::fs::read_to_string(&f).map_err(|e| bad(e.to_string()))?;
    t.lines()
        .filter(|l| !l.is_empty())
        .map(|l| match l.split_once("  ") {
            Some((h, p)) if h.len() == 64 && !p.contains([':', '\\']) && p.split('/').all(|s| !["", ".", ".."].contains(&s)) => Ok((p.to_string(), h.to_string())),
            _ => Err(bad(l.to_string())),
        })
        .collect()
}

fn hash(p: &Path) -> Option<String> {
    std::fs::read(p).ok().map(|b| sha256_hex(&b))
}

/// 用 `new` 里的文件换掉 `root` 里的，换下来的放进 `backup`（连清单一起，退回时反过来再做一遍）。
/// 用户改过的、自己放进来的都不动，返回它们的名字。中途出错就原样换回去。
fn swap(new: &Path, root: &Path, backup: &Path) -> Result<Vec<String>, String> {
    let (old, want) = (manifest(root)?, manifest(new)?);
    let mut kept = vec![];
    // （文件，有没有新的要放进去）
    let mut todo: Vec<(String, bool)> = vec![];
    for (p, h) in &want {
        let Some(n) = hash(&new.join(p)) else { continue };
        if n != *h {
            return Err(tr!("新版文件 {p} 不完整，没有改动任何文件", "the new file {p} is damaged; nothing was changed"));
        }
        match hash(&root.join(p)) {
            Some(cur) if cur == *h => {}
            Some(cur) if old.get(p) != Some(&cur) && !p.ends_with(".exe") => kept.push(p.clone()),
            None if root.join(p).exists() => return Err(tr!("读不了 {p}，没有改动任何文件", "cannot read {p}; nothing was changed")),
            _ => todo.push((p.clone(), true)),
        }
    }
    // 新版去掉的文件：没改过才拿走
    todo.extend(old.iter().filter(|(p, h)| !want.contains_key(*p) && hash(&root.join(p)).as_ref() == Some(h)).map(|(p, _)| (p.clone(), false)));
    // 清单最后换：中途断掉时，旧清单还认得没换的文件
    todo.push((MANIFEST.into(), true));
    if backup.exists() {
        std::fs::remove_dir_all(backup).map_err(|e| tr!("删不掉上次的备份 {}：{e}。没有改动任何文件", "cannot remove the previous backup {}: {e}. Nothing was changed", backup.display()))?;
    }
    let mv = |a: &Path, b: &Path| std::fs::create_dir_all(b.parent().unwrap()).and_then(|_| std::fs::rename(a, b));
    let mut done: Vec<(&str, bool, bool)> = vec![];
    let mut fail = None;
    for (p, put) in &todo {
        let (at, bak) = (root.join(p), backup.join(p));
        let had = at.exists();
        // 正在运行的程序也能改名，不能直接覆盖
        let r = if had { mv(&at, &bak) } else { Ok(()) };
        if let Err(e) = r {
            fail = Some(format!("{p}: {e}"));
            break;
        }
        done.push((p, had, *put));
        if let Err(e) = if *put { mv(&new.join(p), &at) } else { Ok(()) } {
            fail = Some(format!("{p}: {e}"));
            break;
        }
    }
    let Some(e) = fail else { return Ok(kept) };
    let mut stuck = vec![];
    for (p, had, put) in done.into_iter().rev() {
        let (at, bak) = (root.join(p), backup.join(p));
        if put && at.exists() {
            let _ = mv(&at, &new.join(p));
        }
        if had && mv(&bak, &at).is_err() {
            stuck.push(p.to_string());
        }
    }
    if stuck.is_empty() {
        let _ = std::fs::remove_dir_all(backup);
        Err(tr!("换文件失败（{e}），已恢复原样。关掉正在用这些文件的程序再试", "could not replace a file ({e}); everything was put back. Close programs that use these files and try again"))
    } else {
        Err(tr!("换文件失败（{e}），这些文件要从 {} 手动拷回来：{}", "could not replace a file ({e}); copy these back by hand from {}: {}", backup.display(), stuck.join(" ")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Tmp(PathBuf);
    impl Tmp {
        fn new(n: &str) -> Tmp {
            let d = std::env::temp_dir().join(format!("ohmseek_upd_{n}_{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            std::fs::create_dir_all(&d).unwrap();
            Tmp(d)
        }
        fn pack(&self, dir: &str, files: &[(&str, &str)]) -> PathBuf {
            let d = self.0.join(dir);
            let mut m = String::new();
            for (p, s) in files {
                std::fs::create_dir_all(d.join(p).parent().unwrap()).unwrap();
                std::fs::write(d.join(p), s).unwrap();
                m += &format!("{}  {p}\n", sha256_hex(s.as_bytes()));
            }
            std::fs::write(d.join(MANIFEST), m).unwrap();
            d
        }
    }
    impl Drop for Tmp {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }
    fn tree(d: &Path) -> BTreeMap<String, String> {
        fn walk(d: &Path, pre: &str, o: &mut BTreeMap<String, String>) {
            for e in std::fs::read_dir(d).unwrap().flatten() {
                let n = format!("{pre}{}", e.file_name().to_string_lossy());
                if e.path().is_dir() {
                    walk(&e.path(), &format!("{n}/"), o);
                } else {
                    o.insert(n, std::fs::read_to_string(e.path()).unwrap());
                }
            }
        }
        let mut o = BTreeMap::new();
        walk(d, "", &mut o);
        o
    }

    #[test]
    fn versions() {
        assert!(version("v0.10.0") > version("0.9.9"));
        for s in ["", "1.2", "1.2.3.4", "0.5.0-rc1", "../../x"] {
            assert_eq!(version(s), None, "{s}");
        }
    }

    #[test]
    fn notes_line() {
        let b = "前文\n<!-- ohmseek zh=\"新增\u{1b}[31m反馈\" en=\"new\" wrong-before=\"0.4.0\" -->\nzh=\"别的\"";
        assert_eq!(note(b, "zh"), "新增[31m反馈");
        assert_eq!(note(b, "wrong-before"), "0.4.0");
        assert_eq!(note("没有", "zh"), "");
    }

    #[test]
    fn manifest_rejects_paths_outside() {
        let t = Tmp::new("m");
        for p in ["../x", "/x", "C:/x", "a\\..\\x", "a//b"] {
            std::fs::write(t.0.join(MANIFEST), format!("{}  {p}\n", "0".repeat(64))).unwrap();
            assert!(manifest(&t.0).is_err(), "{p}");
        }
    }

    /// 更新再退回：没改过的换新，改过的和自己加的不动，退回后和更新前一模一样
    #[test]
    fn update_then_roll_back() {
        let t = Tmp::new("s");
        let root = t.pack("root", &[("ohmseek.exe", "v1"), ("examples/a.cir", "a1"), ("examples/b.cir", "b1"), ("examples/gone.cir", "g"), ("same", "s")]);
        std::fs::write(root.join("examples/b.cir"), "b 用户改过").unwrap();
        std::fs::write(root.join("mine.cir"), "自己的").unwrap();
        std::fs::write(root.join("examples/new.cir"), "撞名的自己的").unwrap();
        let before = tree(&root);
        let new = t.pack("new", &[("ohmseek.exe", "v2"), ("examples/a.cir", "a2"), ("examples/b.cir", "b2"), ("examples/new.cir", "n2"), ("examples/x.cir", "x2"), ("same", "s")]);
        let bak = root.join("backup-1");
        assert_eq!(swap(&new, &root, &bak).unwrap(), ["examples/b.cir", "examples/new.cir"]);
        let now = tree(&root);
        for (p, s) in [("ohmseek.exe", "v2"), ("examples/a.cir", "a2"), ("examples/x.cir", "x2"), ("examples/b.cir", "b 用户改过"), ("examples/new.cir", "撞名的自己的"), ("mine.cir", "自己的"), ("backup-1/ohmseek.exe", "v1")] {
            assert_eq!(now[p], s, "{p}");
        }
        assert!(!now.contains_key("examples/gone.cir"));
        assert_eq!(backups(&root), [bak.clone()]);
        let from = t.0.join("from");
        std::fs::rename(&bak, &from).unwrap();
        swap(&from, &root, &root.join("backup-2")).unwrap();
        std::fs::remove_dir_all(root.join("backup-2")).unwrap();
        assert_eq!(tree(&root), before);
    }

    /// 有一个文件换不了（被独占打开）：全部换回去
    #[cfg(windows)]
    #[test]
    fn failure_puts_everything_back() {
        use std::os::windows::fs::OpenOptionsExt;
        let t = Tmp::new("f");
        let root = t.pack("root", &[("a", "a1"), ("m", "m1"), ("z", "z1")]);
        let new = t.pack("new", &[("a", "a2"), ("b", "b2"), ("m", "m2"), ("z", "z2")]);
        let before = tree(&root);
        // 允许读、不允许改名
        let hold = std::fs::OpenOptions::new().read(true).share_mode(1).open(root.join("m")).unwrap();
        assert!(swap(&new, &root, &root.join("backup-1")).is_err());
        drop(hold);
        assert_eq!(tree(&root), before);
    }
}
