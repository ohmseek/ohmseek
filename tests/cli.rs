// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! `ohmseek report` 和新版提示：对着本机的假服务器跑真程序，核对发了什么、什么时候不发。

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const BAD: &str = "V V1 a 0 1\nR R1 a 0 oops\n";
const GOOD: &str = "V V1 a 0 1\nR R1 a 0 1\n";

/// 假服务器：记下每个请求（首行 + 正文），按路径回答；`slow` = 回答前等多久
struct Server {
    port: u16,
    seen: Arc<Mutex<Vec<(String, String)>>>,
}

fn serve(latest: &str, slow: Duration) -> Server {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let seen = Arc::new(Mutex::new(vec![]));
    let (s2, latest) = (seen.clone(), latest.to_string());
    std::thread::spawn(move || {
        for c in l.incoming().flatten() {
            let (seen, latest) = (s2.clone(), latest.clone());
            std::thread::spawn(move || answer(c, &seen, &latest, slow));
        }
    });
    Server { port, seen }
}

fn answer(mut c: TcpStream, seen: &Mutex<Vec<(String, String)>>, latest: &str, slow: Duration) {
    let (mut b, mut buf) = (vec![], [0u8; 65536]);
    let (head, len) = loop {
        let n = c.read(&mut buf).unwrap_or(0);
        if n == 0 {
            return;
        }
        b.extend_from_slice(&buf[..n]);
        if let Some(i) = b.windows(4).position(|w| w == b"\r\n\r\n") {
            let h = String::from_utf8_lossy(&b[..i]).into_owned();
            let len = h.lines().find_map(|l| l.to_ascii_lowercase().strip_prefix("content-length:").map(|v| v.trim().parse::<usize>().unwrap())).unwrap_or(0);
            break (h, i + 4 + len);
        }
    };
    while b.len() < len {
        let n = c.read(&mut buf).unwrap();
        b.extend_from_slice(&buf[..n]);
    }
    let at = head.len() + 4;
    let first = head.lines().next().unwrap().to_string();
    let post = first.starts_with("POST");
    seen.lock().unwrap().push((first, String::from_utf8(b[at..].to_vec()).unwrap()));
    std::thread::sleep(slow);
    let body = if post { r#"{"id":"R-0128"}"# } else { latest };
    let _ = write!(c, "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}", body.len());
}

struct Env {
    dir: PathBuf,
    exe: PathBuf,
    port: u16,
}

impl Env {
    /// `package`：仿照发行包，程序旁边放一份清单
    fn new(name: &str, port: u16, package: bool) -> Env {
        let dir = std::env::temp_dir().join(format!("ohmseek_cli_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("secret place")).unwrap();
        std::fs::write(dir.join("secret place/bad.cir"), BAD).unwrap();
        std::fs::write(dir.join("good.cir"), GOOD).unwrap();
        let mut exe = PathBuf::from(env!("CARGO_BIN_EXE_ohmseek"));
        if package {
            let to = dir.join(exe.file_name().unwrap());
            if cfg!(unix) {
                // 在本进程里写，别的测试同时起子进程会把写句柄带过去，随后运行报 Text file busy
                assert!(Command::new("cp").arg(&exe).arg(&to).status().unwrap().success());
            } else {
                std::fs::copy(&exe, &to).unwrap();
            }
            std::fs::write(dir.join("MANIFEST.sha256"), "").unwrap();
            exe = to;
        }
        Env { dir, exe, port }
    }
    fn cmd(&self, args: &[&str]) -> Command {
        let mut c = Command::new(&self.exe);
        c.args(args).current_dir(&self.dir).stdin(Stdio::null());
        c.env("OHMSEEK_HOME", self.dir.join("home")).env("OHMSEEK_LANG", "zh").env_remove("OHMSEEK_NO_UPDATE_CHECK");
        c.env("OHMSEEK_REPORT_URL", format!("http://127.0.0.1:{}/report", self.port));
        c.env("OHMSEEK_UPDATE_URL", format!("http://127.0.0.1:{}", self.port));
        c
    }
    fn run(&self, args: &[&str]) -> (i32, String) {
        let o: Output = self.cmd(args).output().unwrap();
        (o.status.code().unwrap(), format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr)))
    }
    fn home(&self, f: &str) -> PathBuf {
        self.dir.join("home").join(f)
    }
}

impl Drop for Env {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn wait_for(p: &Path) {
    let t = Instant::now();
    while !p.exists() {
        assert!(t.elapsed() < Duration::from_secs(20), "没等到 {}", p.display());
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn report_sends_only_after_consent() {
    let s = serve("{}", Duration::ZERO);
    let e = Env::new("report", s.port, false);
    let bad = e.dir.join("secret place/bad.cir");
    let bad = bad.to_str().unwrap();

    // 网表写错是用户自己的错：存一份，不催报，不联网
    let (code, out) = e.run(&[bad]);
    assert_eq!(code, 2, "{out}");
    assert!(!out.contains("report"), "{out}");
    let kept = std::fs::read_to_string(e.home("last-error.json")).unwrap();
    assert!(!kept.contains("oops\\nR") && !kept.contains("V V1 a 0 1"), "报告里不该有网表：{kept}");

    // 没人在终端前、又没写 --yes：只列内容，不发
    let (code, out) = e.run(&["report"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("bad.cir") && out.contains("还没有发送") && !out.contains("secret place"), "{out}");
    assert!(s.seen.lock().unwrap().is_empty());

    // --text 不联网
    let (_, out) = e.run(&["report", "--text"]);
    assert!(out.contains("【Ohmseek 问题反馈】"), "{out}");
    assert!(s.seen.lock().unwrap().is_empty());

    // 同意后才发；默认不带网表
    let (code, out) = e.run(&["report", "--yes", "--contact", "wx \"号\""]);
    assert!(code == 0 && out.contains("R-0128"), "{out}");
    let b = s.seen.lock().unwrap().pop().unwrap();
    assert!(b.0.starts_with("POST /report"), "{}", b.0);
    assert!(b.1.contains("\"files\":[]") && b.1.contains(r#""contact":"wx \"号\"""#), "{}", b.1);
    assert!(!b.1.contains("secret place") && !b.1.contains("local_files"), "{}", b.1);

    // 发过的不会再当成新的错误；联系方式记住了
    let (code, out) = e.run(&["report", "--yes"]);
    assert_eq!(code, 2, "{out}");
    e.run(&[bad]);
    let (code, out) = e.run(&["report", "--yes", "--with-files", "--say", "说明"]);
    assert_eq!(code, 0, "{out}");
    let b = s.seen.lock().unwrap().pop().unwrap().1;
    assert!(b.contains(r#""name":"bad.cir","text":"V V1 a 0 1\nR R1 a 0 oops\n""#) && b.contains("号") && b.contains("说明"), "{b}");
    e.run(&["report", "--forget-contact"]);
    assert!(!e.home("contact.txt").exists());

    // 选项写错不发
    e.run(&[bad]);
    assert_eq!(e.run(&["report", "--yse"]).0, 2);
    assert!(s.seen.lock().unwrap().is_empty());
}

#[test]
fn offline_report_gives_text_to_paste() {
    // 端口上没有人听
    let e = Env::new("offline", 1, false);
    e.run(&["secret place/bad.cir"]);
    let (code, out) = e.run(&["report", "--yes"]);
    assert_eq!(code, 2);
    assert!(out.contains("【Ohmseek 问题反馈】") && out.contains("没发出去"), "{out}");
    assert!(e.home("last-error.json").exists(), "没发出去的要留着");
}

#[test]
fn update_notice() {
    let latest = r#"{"tag_name":"v99.0.0","body":"正文\n<!-- ohmseek zh=\"新增一条命令反馈\" en=\"x\" -->"}"#;
    let slow = Duration::from_secs(3);
    let s = serve(latest, slow);
    let e = Env::new("notice", s.port, true);

    // 同时跑 21 个：只查一次；服务器慢也不等它（output() 要等到输出管道关闭，所以也验证后台进程没占着管道）
    let t = Instant::now();
    let runs: Vec<_> = (0..21).map(|i| e.cmd(&["good.cir", "--tend", "1u", "--out", &format!("o{i}.csv")]).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap()).collect();
    let all: String = runs.into_iter().map(|p| String::from_utf8(p.wait_with_output().unwrap().stderr).unwrap()).collect();
    assert!(t.elapsed() < slow, "等了 {:?}", t.elapsed());
    assert_eq!(all.matches("ohmseek report").count(), 1, "第一次用的提示只出现一次：{all}");
    wait_for(&e.home("latest.json"));
    assert_eq!(s.seen.lock().unwrap().len(), 1);

    let go = || e.run(&["good.cir", "--tend", "1u"]).1;
    let out = go();
    assert!(out.contains("有新版 99.0.0：新增一条命令反馈") && out.trim_end().ends_with("更新。"), "{out}");
    assert!(!go().contains("新版"), "一天只提示一次");

    // 旧版会算错：每次都提示
    let p = e.home("latest.json");
    let t = std::fs::read_to_string(&p).unwrap();
    std::fs::write(&p, t.replace("\"wrong_before\":\"\"", "\"wrong_before\":\"98.0.0\"")).unwrap();
    assert!(go().contains("★ 重要") && go().contains("★ 重要"));

    // 关掉以后不提示、不联网
    assert_eq!(e.run(&["update", "--off"]).0, 0);
    for f in std::fs::read_dir(e.dir.join("home")).unwrap().flatten() {
        if f.file_name().to_string_lossy().starts_with("check-") {
            std::fs::remove_file(f.path()).unwrap();
        }
    }
    assert!(!go().contains("新版"));
    std::thread::sleep(Duration::from_millis(500));
    assert_eq!(s.seen.lock().unwrap().len(), 1);
}

#[test]
fn source_builds_never_go_online() {
    let s = serve("{}", Duration::ZERO);
    let e = Env::new("source", s.port, false);
    let (code, out) = e.run(&["good.cir", "--tend", "1u"]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("report"), "{out}");
    std::thread::sleep(Duration::from_millis(500));
    assert!(s.seen.lock().unwrap().is_empty());
    assert_eq!(e.run(&["update"]).0, 2);
}
