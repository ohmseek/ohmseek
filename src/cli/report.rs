// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `ohmseek report`：把上一次出错的情况发给开发者，不用注册。
//!
//! 出错时只在本机存一份（版本、系统、命令、错误信息，去掉目录和用户名），不联网；
//! 用户运行 `report`、看过内容、按了回车才发。网表和 C 代码默认不带。隐私说明见 docs/privacy.md。

use super::{claim, json, net, now, shown_command, state_dir, update, write_atomic, VERSION};
use crate::lang;
use std::io::{BufRead as _, IsTerminal as _, Write as _};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

const URL: &str = "https://rkdianzi.com/ohmseek/report";
/// 附带的文件加起来最多这么大
const MAX_FILES: usize = 600_000;

// ---------------------------------------------------------------- 出错时

static SUSPECT: Mutex<String> = Mutex::new(String::new());

/// 标记「这条错误多半是软件自己的问题」，原样返回。只标求解器走不下去的那几种，网表和 C 代码写错的不标
pub fn suspect(e: String) -> String {
    if let Ok(mut s) = SUSPECT.lock() {
        s.clone_from(&e);
    }
    e
}

/// 最后报出来的错误是不是标记过的那条（标记过但后来被别的办法绕过去的不算）
pub fn is_suspect(e: &str) -> bool {
    SUSPECT.lock().is_ok_and(|s| !s.is_empty() && e.contains(s.as_str()))
}

/// 程序内部出错（panic）也存一份报告
pub fn watch_panics(prog: &'static str, argv: Vec<String>) {
    static ONCE: std::sync::Once = std::sync::Once::new();
    std::panic::set_hook(Box::new(move |i| {
        let p = i.payload();
        let m = p.downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| p.downcast_ref::<String>().cloned()).unwrap_or_default();
        // 输出接到 head 之类提前关掉的管道，不是软件的问题
        if m.starts_with("failed printing to") {
            return;
        }
        let at = i.location().map_or(String::new(), |l| format!("{}:{}", l.file().replace('\\', "/"), l.line()));
        ONCE.call_once(|| {
            let e = tr!("程序内部出错：{m}（{at}）", "internal error: {m} ({at})");
            eprintln!("{}", tr!("[{prog}] 错误：{e}", "[{prog}] error: {e}"));
            on_error(prog, &argv, &e, true);
        });
    }));
}

fn hint() -> String {
    let c = shown_command();
    tr!(
        "[ohmseek] 像是软件自己的问题？运行 `{c} report`，一步发给开发者，不用注册。",
        "[ohmseek] Looks like a bug in Ohmseek? Run `{c} report` to send it to the developers; no account needed."
    )
}

/// 存报告；像软件自身问题的才提示
pub fn on_error(prog: &str, argv: &[String], e: &str, suspect: bool) {
    let saved = state_dir().is_some_and(|d| save(&d, prog, argv, e, suspect));
    if suspect && saved {
        eprintln!("{}", hint());
    }
}

/// 第一次用时末尾提示一行，只显示一次。自己编译的不提示
pub fn first_run_tip() {
    if update::package_dir().is_none() {
        return;
    }
    if state_dir().is_some_and(|d| claim(&d.join("welcomed"))) {
        let c = shown_command();
        eprintln!("{}", tr!("[ohmseek] 遇到问题运行 `{c} report`，一步发给开发者，不用注册。（只提示这一次）", "[ohmseek] If something goes wrong, run `{c} report` to tell the developers; no account needed. (shown once)"));
    }
}

fn last(d: &Path) -> PathBuf {
    d.join("last-error.json")
}

fn save(d: &Path, prog: &str, argv: &[String], e: &str, suspect: bool) -> bool {
    let p = last(d);
    // 刚出过软件自身的错，接着又手误写错一条命令：留着前面那份
    if !suspect {
        if let Ok(old) = std::fs::read_to_string(&p) {
            let t = json::get(&old, "time").and_then(|t| t.parse::<u64>().ok()).unwrap_or(0);
            if json::get(&old, "suspect").as_deref() == Some("yes") && now().saturating_sub(t) < 3600 {
                return true;
            }
        }
    }
    let cmd = std::iter::once(prog.to_string()).chain(argv.iter().map(|a| if a.contains(' ') { format!("\"{a}\"") } else { a.clone() }));
    let files: Vec<String> = input_files(argv).iter().map(|p| p.to_string_lossy().into_owned()).collect();
    let mut s = String::from("{");
    for (k, v) in [
        ("time", now().to_string()),
        ("suspect", if suspect { "yes" } else { "no" }.into()),
        ("command", scrub(&cmd.collect::<Vec<_>>().join(" "), argv)),
        ("error", scrub(e, argv)),
        // 只留在本机：用户同意附网表时按它去读，路径本身不发
        ("local_files", files.join("\n")),
    ] {
        s.push_str(&format!("{}{}:{}", if s.len() > 1 { "," } else { "" }, json::quote(k), json::quote(&v)));
    }
    s.push('}');
    write_atomic(&p, &s).is_ok()
}

/// 这条命令读了哪些网表、配置、控制代码（绝对路径）
fn input_files(argv: &[String]) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = vec![];
    let mut add = |p: PathBuf| {
        if let (true, Ok(p)) = (p.is_file(), std::path::absolute(&p)) {
            if !v.contains(&p) {
                v.push(p);
            }
        }
    };
    // 厂家的器件模型有版权，不收
    if argv.first().is_some_and(|a| a == "model") {
        return v;
    }
    for a in argv {
        let p = Path::new(a);
        let ext = p.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        if !["cir", "net", "sp", "txt", "ac", "c"].contains(&ext.as_str()) {
            continue;
        }
        add(p.to_path_buf());
        if ext == "ac" {
            // 扫频配置里写着用哪个网表
            for l in std::fs::read_to_string(p).unwrap_or_default().lines() {
                if let Some(n) = l.trim().strip_prefix("netlist ") {
                    add(p.parent().unwrap_or(Path::new("")).join(n.trim()));
                }
            }
        }
    }
    v
}

// ---------------------------------------------------------------- 去掉目录和用户名

/// 把 `text` 里的目录 `dir` 换成 `with`；大小写、两种斜杠不区分，后面必须正好是一级目录的结尾
fn replace_dir(text: &str, dir: &str, with: &str) -> String {
    let norm = |s: &str| s.to_ascii_lowercase().replace('\\', "/");
    let d = norm(dir.trim_end_matches(['/', '\\']));
    // 盘符根目录这种太短的不换
    if d.len() < 4 {
        return text.to_string();
    }
    // 只动了 ASCII 字符，字节位置和原文对得上
    let n = norm(text);
    let (mut o, mut at) = (String::new(), 0);
    while let Some(i) = n[at..].find(&d) {
        let (a, b) = (at + i, at + i + d.len());
        o.push_str(&text[at..a]);
        let end = n[b..].chars().next().is_none_or(|c| !c.is_alphanumeric() && !"_-.".contains(c));
        o.push_str(if end { with } else { &text[a..b] });
        at = b;
    }
    o.push_str(&text[at..]);
    o
}

/// 去掉目录和用户名，只留文件名
fn scrub(text: &str, argv: &[String]) -> String {
    let show = |p: PathBuf| p.to_string_lossy().into_owned();
    let mut dirs: Vec<(String, &str)> = vec![];
    for a in argv {
        // 不用 Path：Linux 上它不把反斜杠当分隔符。盘符和根目录不算文件夹
        if let Some(d) = a.rfind(['/', '\\']).map(|i| &a[..i]).filter(|d| !d.is_empty() && !d.ends_with(':')) {
            dirs.push((d.to_string(), ""));
        }
    }
    dirs.extend(std::env::current_dir().ok().map(|p| (show(p), "")));
    dirs.extend(update::exe_dir().map(|p| (show(p), "")));
    for k in ["USERPROFILE", "HOME"] {
        dirs.extend(std::env::var(k).ok().map(|p| (p, "~")));
    }
    dirs.sort_by_key(|d| std::cmp::Reverse(d.0.len()));
    let mut s = text.to_string();
    for (d, with) in &dirs {
        if with.is_empty() {
            // 连后面那个斜杠一起去掉
            for sep in ["/", "\\"] {
                s = replace_dir(&s, d, "\u{1}").replace(&format!("\u{1}{sep}"), "").replace('\u{1}', ".");
            }
        } else {
            s = replace_dir(&s, d, with);
        }
    }
    hide_users(&s)
}

/// 剩下的 `…\Users\名字`、`/home/名字` 把名字换掉
fn hide_users(text: &str) -> String {
    let n = text.to_ascii_lowercase().replace('\\', "/");
    let (mut o, mut at) = (String::new(), 0);
    while let Some((i, k)) = ["/users/", "/home/"].iter().filter_map(|k| n[at..].find(k).map(|i| (i, k.len()))).min() {
        let a = at + i + k;
        o.push_str(&text[at..a]);
        o.push_str("***");
        at = a + n[a..].find(['/', '"', '\'', ':', '\n']).unwrap_or(n.len() - a);
    }
    o.push_str(&text[at..]);
    o
}

// ---------------------------------------------------------------- report 命令

fn usage() -> String {
    let c = shown_command();
    tr!(
        "用法：{c} report            先列出要发的内容，您按回车才发\n      {c} report --yes      不提问，直接发（AI 要先问过用户再用）\n选项：--with-files          附上出错那次的网表和 C 代码（默认不附）\n      --attach 文件         另外附一个文件，可以写多次\n      --say \"说明\"          补一句说明，比如结果哪里不对\n      --contact 微信或邮箱   留联系方式并记在本机，以后自动带上\n      --no-contact          这次不带联系方式\n      --forget-contact      删掉本机记的联系方式\n      --text                不联网，只生成一段文字，自己粘到微信群",
        "usage: {c} report            show what would be sent; nothing is sent until you press Enter\n       {c} report --yes      send without asking (AI agents: ask the user first)\noptions: --with-files          attach the netlist and C code of the failed run (not attached by default)\n         --attach FILE         attach another file; can be repeated\n         --say \"TEXT\"          add a remark, e.g. what is wrong with a result\n         --contact ADDRESS     leave an email or WeChat ID; remembered on this computer\n         --no-contact          leave the contact out this time\n         --forget-contact      delete the remembered contact\n         --text                no network: print a short text to paste into a chat"
    )
}

#[derive(Default)]
struct Opts {
    yes: bool,
    with_files: bool,
    text: bool,
    no_contact: bool,
    forget: bool,
    attach: Vec<PathBuf>,
    say: String,
    contact: Option<String>,
}

fn parse(a: &[String]) -> Result<Opts, String> {
    let mut o = Opts::default();
    let mut it = a.iter();
    while let Some(k) = it.next() {
        let mut val = || it.next().cloned().ok_or_else(|| tr!("{k} 后面要写内容", "{k} needs a value"));
        match k.as_str() {
            "--yes" | "-y" => o.yes = true,
            "--with-files" => o.with_files = true,
            "--text" => o.text = true,
            "--no-contact" => o.no_contact = true,
            "--forget-contact" => o.forget = true,
            "--attach" => o.attach.push(val()?.into()),
            "--say" => o.say = val()?,
            "--contact" => o.contact = Some(val()?.trim().to_string()),
            _ => return Err(usage()),
        }
    }
    Ok(o)
}

/// 读一行；输入到头（没有人在终端前）返回 None
fn ask(q: &str) -> Option<String> {
    eprint!("{q}");
    let _ = std::io::stderr().flush();
    let mut s = String::new();
    match std::io::stdin().lock().read_line(&mut s) {
        Ok(n) if n > 0 => Some(s.trim().to_string()),
        _ => None,
    }
}

fn names(files: &[PathBuf]) -> String {
    files.iter().map(|p| crate::html::file_name(&p.to_string_lossy())).collect::<Vec<_>>().join(lang::pick("、", ", "))
}

fn read_files(files: &[PathBuf]) -> Result<Vec<(String, String)>, String> {
    let mut v = vec![];
    let mut total = 0;
    for p in files {
        let shown = p.display();
        let b = std::fs::read(p).map_err(|e| tr!("读 {shown}：{e}", "cannot read {shown}: {e}"))?;
        total += b.len();
        if total > MAX_FILES {
            return Err(tr!("附带的文件太大（最多 {} KB），请只附网表和 C 代码", "the attached files are too large (at most {} KB); attach only the netlist and C code", MAX_FILES / 1000));
        }
        v.push((crate::html::file_name(&p.to_string_lossy()), String::from_utf8_lossy(&b).into_owned()));
    }
    Ok(v)
}

struct Report {
    system: String,
    command: String,
    error: String,
    suspect: bool,
}

impl Report {
    /// 给人看的几行，和发出去的内容一致
    fn show(&self, o: &Opts, files: &[PathBuf], contact: &str) -> String {
        let mut s = tr!("  版本：Ohmseek {VERSION}\n  系统：{}\n", "  version: Ohmseek {VERSION}\n  system: {}\n", self.system);
        if !self.error.is_empty() {
            s += &tr!("  命令：{}\n  错误：{}\n", "  command: {}\n  error: {}\n", self.command, self.error);
        }
        if !o.say.is_empty() {
            s += &tr!("  说明：{}\n", "  remark: {}\n", o.say);
        }
        let none = lang::pick("不附", "none").to_string();
        s += &tr!("  附带文件：{}\n", "  attached files: {}\n", if files.is_empty() { none } else { names(files) });
        s + &tr!("  联系方式：{}", "  contact: {}", if contact.is_empty() { lang::pick("不留", "none") } else { contact })
    }

    /// 粘到微信群的一小段
    fn short(&self, o: &Opts) -> String {
        let cut = |s: &str| if s.chars().count() > 400 { s.chars().take(400).collect::<String>() + "……" } else { s.to_string() };
        let mut s = tr!("【Ohmseek 问题反馈】{VERSION}，{}", "[Ohmseek report] {VERSION}, {}", self.system);
        if !self.error.is_empty() {
            s += &tr!("\n命令：{}\n错误：{}", "\ncommand: {}\nerror: {}", cut(&self.command), cut(&self.error));
        }
        if !o.say.is_empty() {
            s += &tr!("\n说明：{}", "\nremark: {}", o.say);
        }
        s
    }

    fn json(&self, o: &Opts, files: &[(String, String)], contact: &str) -> String {
        let q = json::quote;
        let f: Vec<String> = files.iter().map(|(n, t)| format!("{{\"name\":{},\"text\":{}}}", q(n), q(t))).collect();
        format!(
            "{{\"v\":1,\"version\":{},\"system\":{},\"lang\":{},\"suspect\":{},\"command\":{},\"error\":{},\"say\":{},\"contact\":{},\"files\":[{}]}}",
            q(VERSION), q(&self.system), q(lang::pick("zh", "en")), self.suspect, q(&self.command), q(&self.error), q(&o.say), q(contact), f.join(",")
        )
    }
}

fn ago(t: u64) -> String {
    let m = now().saturating_sub(t) / 60;
    match m {
        0 => tr!("刚才", "just now"),
        1..=59 => tr!("{m} 分钟前", "{m} min ago"),
        60..=1439 => tr!("{} 小时前", "{} h ago", m / 60),
        _ => tr!("{} 天前", "{} days ago", m / 1440),
    }
}

fn url() -> String {
    // 只认本机地址：自动测试用，不能把用户的内容引到别处
    std::env::var("OHMSEEK_REPORT_URL").ok().filter(|u| net::is_local(u)).unwrap_or_else(|| URL.into())
}

pub fn command(a: &[String]) -> Result<(), String> {
    let mut o = parse(a)?;
    let dir = state_dir().ok_or_else(|| tr!("本机没有可以写的用户目录", "no writable user folder on this computer"))?;
    let cfile = dir.join("contact.txt");
    let save_contact = |c: &str| write_atomic(&cfile, c).map_err(|e| tr!("记联系方式失败：{e}", "cannot save the contact: {e}"));
    if o.forget {
        if cfile.exists() {
            std::fs::remove_file(&cfile).map_err(|e| tr!("删联系方式失败：{e}", "cannot delete the contact: {e}"))?;
        }
        eprintln!("{}", tr!("本机记的联系方式已删掉。", "The contact saved on this computer has been deleted."));
        return Ok(());
    }
    if let Some(c) = &o.contact {
        save_contact(c)?;
    }
    let c = shown_command();
    let old = std::fs::read_to_string(last(&dir)).unwrap_or_default();
    let field = |k: &str| json::get(&old, k).unwrap_or_default();
    let r = Report { system: system(), command: field("command"), error: field("error"), suspect: field("suspect") == "yes" };
    let kept: Vec<PathBuf> = field("local_files").lines().map(PathBuf::from).filter(|p| p.is_file()).collect();
    let human = !o.yes && !o.text && std::io::stdin().is_terminal();
    let cancelled = || tr!("没有发送。", "Nothing was sent.");

    if r.error.is_empty() {
        if human && o.say.is_empty() {
            o.say = ask(lang::pick("本机没有出错记录。哪里不对，写一句：", "No recorded error on this computer. What went wrong? ")).unwrap_or_default();
        }
        if o.say.is_empty() {
            return Err(tr!("本机没有出错记录。要说明哪里不对，写成：{c} report --say \"……\"，需要的话加 --attach 网表文件", "no recorded error on this computer. Describe the problem with {c} report --say \"...\", and add --attach NETLIST if it helps"));
        }
    } else {
        let t = ago(field("time").parse().unwrap_or(0));
        eprintln!("{}", tr!("上一次出错：{t}", "last error: {t}"));
    }
    if o.text {
        println!("{}", r.short(&o));
        return Ok(());
    }

    let mut files = o.attach.clone();
    if o.with_files {
        files.extend(kept.iter().cloned());
    }
    let saved = std::fs::read_to_string(&cfile).ok();
    let mut contact = if o.no_contact { String::new() } else { saved.clone().unwrap_or_default() };
    if human {
        eprintln!("{}\n{}\n", tr!("要发给开发者的内容：", "This will be sent to the developers:"), r.show(&o, &files, &contact));
        if !o.with_files && !kept.is_empty() {
            let n = names(&kept);
            let Some(x) = ask(&tr!("附上网表和 C 代码吗？附了开发者才能照着重现（{n}）[y/N] ", "Attach the netlist and C code, so that the developers can reproduce it ({n})? [y/N] ")) else { return Err(cancelled()) };
            if ["y", "yes", "是", "附"].contains(&x.to_lowercase().as_str()) {
                files.extend(kept.iter().cloned());
            }
        }
        // 只问一次：回车跳过也记下来，以后不再问
        if saved.is_none() && !o.no_contact {
            let Some(x) = ask(lang::pick("留个微信或邮箱，修好了告诉您（记在本机，以后自动带上；直接回车跳过）：", "Email or WeChat ID, so that we can tell you when it is fixed (remembered on this computer; press Enter to skip): ")) else { return Err(cancelled()) };
            save_contact(&x)?;
            contact = x;
        }
    }
    let body = r.json(&o, &read_files(&files)?, &contact);
    if human {
        eprintln!("\n{}\n{}\n", tr!("最后确认，发出去的就是这些：", "Final check. Exactly this will be sent:"), r.show(&o, &files, &contact));
        if ask(lang::pick("按回车发送，按 Ctrl+C 取消：", "Press Enter to send, Ctrl+C to cancel: ")).is_none_or(|x| ["n", "no", "不", "否"].contains(&x.to_lowercase().as_str())) {
            return Err(cancelled());
        }
    } else {
        eprintln!("{}\n{}", tr!("要发给开发者的内容：", "This will be sent to the developers:"), r.show(&o, &files, &contact));
        if !o.yes {
            eprintln!("\n{}\n{}", tr!("还没有发送。确认要发，再运行：{c} report --yes（附网表和 C 代码加 --with-files）", "Nothing was sent yet. To send it, run: {c} report --yes (add --with-files to attach the netlist and C code)"), usage());
            return Ok(());
        }
    }
    let why = match net::post(&url(), &body) {
        Ok((200, t)) => match json::get(&t, "id").filter(|i| i.len() < 20 && i.chars().all(|c| c.is_ascii_alphanumeric() || c == '-')) {
            Some(id) => {
                let _ = std::fs::rename(last(&dir), dir.join("sent-error.json"));
                println!("{}", tr!("收到了，编号 {id}，谢谢。", "Received as {id}. Thank you."));
                return Ok(());
            }
            None => tr!("服务器的回答看不懂", "unexpected answer from the server"),
        },
        Ok((429, _)) => tr!("今天发得太多了，明天再发", "too many reports today; try again tomorrow"),
        Ok((n, _)) => tr!("服务器返回 {n}", "the server answered {n}"),
        Err(e) => e,
    };
    println!("{}", r.short(&o));
    Err(tr!("没发出去：{why}。可以把上面这段话粘到微信群，或者等会儿再运行 {c} report", "not sent: {why}. Paste the text above into a chat or email, or run {c} report again later"))
}

#[cfg(windows)]
fn system() -> String {
    #[repr(C)]
    struct Info {
        size: u32,
        major: u32,
        minor: u32,
        build: u32,
        platform: u32,
        sp: [u16; 128],
    }
    #[link(name = "ntdll")]
    extern "system" {
        fn RtlGetVersion(i: *mut Info) -> i32;
    }
    let mut i = Info { size: std::mem::size_of::<Info>() as u32, major: 0, minor: 0, build: 0, platform: 0, sp: [0; 128] };
    unsafe { RtlGetVersion(&mut i) };
    format!("Windows {}.{}.{} {}", i.major, i.minor, i.build, std::env::consts::ARCH)
}

#[cfg(not(windows))]
fn system() -> String {
    format!("{} {}", std::env::consts::OS, std::env::consts::ARCH)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn folders_and_user_names_are_removed() {
        let argv = vec![r"D:\客户 甲\项目\llc.cir".to_string(), "--out".into(), "E:/out/x.csv".into()];
        let t = r"ohmseek D:\客户 甲\项目\llc.cir：读 d:/客户 甲/项目/llc.cir 失败，写 E:\out\x.meta.json；C:\Users\zhangsan\AppData\a.c；/home/li/b.c:3";
        let s = scrub(t, &argv);
        for bad in ["客户", "项目", "out\\", "zhangsan", "/li"] {
            assert!(!s.contains(bad), "{bad}: {s}");
        }
        for ok in ["llc.cir", "x.meta.json", "a.c", "b.c:3"] {
            assert!(s.contains(ok), "{ok}: {s}");
        }
    }

    #[test]
    fn a_folder_name_that_is_only_a_prefix_is_left_alone() {
        assert_eq!(replace_dir(r"C:\work2\a C:\WORK\b", "C:/work", "~"), r"C:\work2\a ~\b");
        assert_eq!(replace_dir("D:/a", "D:/", "~"), "D:/a");
    }

    #[test]
    fn suspect_only_when_it_is_the_final_error() {
        assert!(!is_suspect("读 a.cir"));
        let e = suspect("solver gave up 123".into());
        assert!(is_suspect(&format!("sweep: {e}")));
        assert!(!is_suspect("something else"));
    }
}
