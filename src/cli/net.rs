// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 联网：调系统自带的 curl（Windows 10 1803 起自带），不引入第三方库。只走 https；本机测试地址例外。

use crate::cctl::no_window;
use std::io::Write as _;
use std::path::Path;
use std::process::{Command, Stdio};

/// Windows 固定用系统目录里的那个，不用 PATH 里排在前面的别的程序
fn system_tool(name: &str) -> Command {
    let p = std::env::var_os("SystemRoot").map(|r| Path::new(&r).join("System32").join(format!("{name}.exe")));
    let mut c = Command::new(p.filter(|p| cfg!(windows) && p.is_file()).unwrap_or_else(|| name.into()));
    no_window(&mut c);
    c
}

/// 只给自动测试用的本机地址
pub fn is_local(url: &str) -> bool {
    url.starts_with("http://127.0.0.1:") && !url.contains('@')
}

fn curl(url: &str, max_s: u32) -> Command {
    let mut c = system_tool("curl");
    // -q 要排第一个：不读用户的 .curlrc
    c.args(["-q", "-sS", "-L", "--connect-timeout", "8", "--max-time"]).arg(max_s.to_string()).args(["-A", "ohmseek"]);
    if !is_local(url) {
        c.args(["--proto", "=https", "--proto-redir", "=https"]);
    }
    c
}

fn finish(mut c: Command, input: Option<&[u8]>) -> Result<Vec<u8>, String> {
    c.stdin(if input.is_some() { Stdio::piped() } else { Stdio::null() }).stdout(Stdio::piped()).stderr(Stdio::piped());
    let mut p = c.spawn().map_err(|e| tr!("运行 {:?} 失败：{e}", "cannot run {:?}: {e}", c.get_program()))?;
    if let Some(b) = input {
        // 提前退出时写不进去，原因看它的 stderr；写完就关掉，让对方知道到头了
        let _ = p.stdin.take().unwrap().write_all(b);
    }
    let o = p.wait_with_output().map_err(|e| e.to_string())?;
    if o.status.success() { Ok(o.stdout) } else { Err(String::from_utf8_lossy(&o.stderr).trim().to_string()) }
}

pub fn get(url: &str, max_s: u32) -> Result<String, String> {
    let mut c = curl(url, max_s);
    c.args(["-f", "--max-filesize", "4000000"]).arg(url);
    finish(c, None).map(|b| String::from_utf8_lossy(&b).into_owned())
}

/// 下载到 `dir/name`（在 dir 里运行，路径有中文也不怕）
pub fn download(url: &str, dir: &Path, name: &str) -> Result<(), String> {
    let mut c = curl(url, 600);
    c.current_dir(dir).args(["-f", "-o", name]).arg(url);
    finish(c, None).map(|_| ())
}

/// 发 JSON，返回（HTTP 状态码，正文）
pub fn post(url: &str, body: &str) -> Result<(u32, String), String> {
    let mut c = curl(url, 60);
    c.args(["-H", "Content-Type: application/json", "-H", "Expect:", "--data-binary", "@-", "-w", "\n%{http_code}"]).arg(url);
    let o = String::from_utf8_lossy(&finish(c, Some(body.as_bytes()))?).into_owned();
    let (text, code) = o.rsplit_once('\n').unwrap_or(("", &o));
    Ok((code.trim().parse().unwrap_or(0), text.to_string()))
}

/// 解压 zip：Windows 自带的 tar 认 zip
pub fn unzip(dir: &Path, name: &str) -> Result<(), String> {
    let mut c = system_tool("tar");
    c.current_dir(dir).args(["-xf", name]);
    finish(c, None).map(|_| ())
}
