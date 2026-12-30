// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! C 控制代码：用户的 .c 编译成动态库（Windows .dll / 其他 .so）载入，每个控制周期调一次。
//!
//! - 接口有两版：第 1 版（`totem_pfc` 用）是固定的三个输入、一个占空比；第 2 版（`ohmseek --ctl` 用，见 `pwm.rs`）
//!   由 C 代码写明读哪些探针、驱动哪些门极，输出 PWM 频率和每个门极的开关时刻。
//! - 接口见 `examples/ohmseek_ctl.h`（编译时用程序自带的这份，版本号在编译期和载入时各核对一次）。
//! - 找编译器：`--cc` → 环境变量 `OHMSEEK_CC` → 随包的 w64devkit（Windows，第一次用时解压到 `%PUBLIC%\w64devkit-2.11`）
//!   → PATH 里的 gcc / cc。
//! - 源文件复制到纯英文的临时目录里编译（编译器放中文路径下会出错），报错里的文件名换回用户给的路径；用完整个目录删掉。
//! - 不用第三方 crate：Windows 直接调 LoadLibraryW / GetProcAddress，其他系统调 dlopen / dlsym。

use crate::circuit::Circuit;
use std::ffi::{c_char, c_void, CStr};
use std::path::{Path, PathBuf};
use std::process::Command;

/// 第 2 版一次最多驱动多少个门极（和 ohmseek_ctl.h 的 OHMSEEK_MAX_GATES 一致）
pub const MAX_GATES: usize = 128;
/// 每个门极一个周期里除 gate[k] 外还能再加几个脉冲（OHMSEEK_MAX_EXTRA）
pub const MAX_EXTRA: usize = 3;
/// 比较器个数（OHMSEEK_MAX_CMPS）
pub const MAX_CMPS: usize = 8;
const MAX_INPUTS: usize = 64;

/// 一个门极在一个 PWM 周期里的导通区间，按周期的比例（ohmseek_pulse）
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulse {
    pub on: f64,
    pub off: f64,
}

/// 比较器的动作（OHMSEEK_CMP_*）
pub const CMP_OFF: i32 = 1;
pub const CMP_SWAP: i32 = 2;
pub const CMP_RESTART: i32 = 3;

/// 一个比较器（ohmseek_cmp）
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CmpCfg {
    pub action: i32,
    pub input: i32,
    pub below: i32,
    pub gate: i32,
    pub other: i32,
    pub level: f64,
    pub slope: f64,
    pub blank: f64,
    pub delay: f64,
    pub dead: f64,
}

/// 第 2 版的输出（ohmseek_pwm）
#[repr(C)]
#[derive(Clone, Debug)]
pub struct Pwm {
    pub freq: f64,
    pub off: i32,
    pub gate: [Pulse; MAX_GATES],
    pub extra: [[Pulse; MAX_EXTRA]; MAX_GATES],
    pub cmp: [CmpCfg; MAX_CMPS],
    /// 程序写给 C 代码看的：刚结束的那个 PWM 周期实际多长（秒）
    pub last_period: f64,
}

impl Default for Pwm {
    fn default() -> Self {
        let p = Pulse::default();
        Pwm { freq: 0.0, off: 0, gate: [p; MAX_GATES], extra: [[p; MAX_EXTRA]; MAX_GATES], cmp: Default::default(), last_period: 0.0 }
    }
}

/// CSV 里的数：float 变量按 f32 的最短写法，double 按 f64 的
pub fn num(v: f64, f: Option<f32>) -> String {
    let big = v != 0.0 && !(1e-4..1e9).contains(&v.abs());
    match (f, big) {
        (Some(x), false) => format!("{x}"),
        (Some(x), true) => format!("{x:e}"),
        (None, false) => format!("{v}"),
        (None, true) => format!("{v:e}"),
    }
}

/// 编译用户代码时用的头文件
pub const HEADER: &str = include_str!("../examples/ohmseek_ctl.h");
/// 随包编译器（完整版压缩包的 compiler 目录里）
pub const DEVKIT_SFX: &str = "w64devkit-x64-2.11.0.7z.exe";
pub const DEVKIT_SHA256: &str = "54c2bb9962e8a30c8270e34c5efc3d5fee579f53087fa7d435b95fbba2af7b2b";
const DEVKIT_DIR: &str = "w64devkit-2.11";
const MARK: &str = ".ohmseek-ok";
const SRC: &str = "ohmseek_user_ctl.c";
/// 编译选项：C99、开警告（含 float 被悄悄提升成 double），不做乘加融合
pub const CFLAGS: [&str; 6] = ["-std=c99", "-O2", "-Wall", "-Wdouble-promotion", "-ffp-contract=off", "-DOHMSEEK_SIM"];
/// CSV 和网页里已经占用的列名，登记表不能用
pub const RESERVED: [&str; 3] = ["t_s", "kind", "ev"];

// ---------------------------------------------------------------- 找编译器

pub struct Compiler {
    pub exe: PathBuf,
    /// 从哪来的（给人看）
    pub how: String,
}

fn ascii(p: &Path) -> bool {
    p.to_str().is_some_and(|s| s.is_ascii())
}

fn exe_name(n: &str) -> String {
    if cfg!(windows) && !n.to_ascii_lowercase().ends_with(".exe") { format!("{n}.exe") } else { n.to_string() }
}

fn which(name: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path).map(|d| d.join(exe_name(name))).find(|p| p.is_file())
}

/// 写成路径就按路径找，只写名字就到 PATH 里找
fn resolve(c: &str) -> Option<PathBuf> {
    let p = Path::new(c);
    if p.components().count() > 1 || p.is_absolute() {
        [p.to_path_buf(), PathBuf::from(exe_name(c))].into_iter().find(|q| q.is_file())
    } else {
        which(c)
    }
}

pub(crate) fn no_window(cmd: &mut Command) {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    #[cfg(not(windows))]
    let _ = cmd;
}

pub fn find_compiler(cc: Option<&str>) -> Result<Compiler, String> {
    if let Some(c) = cc {
        return resolve(c).map(|exe| Compiler { exe, how: "--cc".into() }).ok_or_else(|| tr!("--cc {c}：找不到这个编译器", "--cc {c}: compiler not found"));
    }
    if let Some(c) = std::env::var("OHMSEEK_CC").ok().filter(|s| !s.is_empty()) {
        return resolve(&c).map(|exe| Compiler { exe, how: "OHMSEEK_CC".into() }).ok_or_else(|| tr!("环境变量 OHMSEEK_CC={c}：找不到这个编译器", "OHMSEEK_CC={c}: compiler not found"));
    }
    if let Some(sfx) = bundled_sfx() {
        return devkit(&sfx).map(|exe| Compiler { exe, how: "w64devkit".into() });
    }
    for n in ["gcc", "cc"] {
        if let Some(exe) = which(n) {
            return Ok(Compiler { exe, how: "PATH".into() });
        }
    }
    Err(tr!(
        "没找到 C 编译器（编译控制代码要用）。任选一个办法：\n  1. 下载带编译器的完整版压缩包；\n  2. 装 gcc（例如 w64devkit 或 MSYS2 的 MinGW-w64），把它的 bin 目录加进 PATH；\n  3. 用 --cc 指定 gcc 的路径，或设环境变量 OHMSEEK_CC。",
        "no C compiler found (needed to compile the control code). Any of these works:\n  1. download the full archive, which includes a compiler;\n  2. install gcc (for example w64devkit or MinGW-w64 from MSYS2) and add its bin folder to PATH;\n  3. give the gcc path with --cc, or set the OHMSEEK_CC environment variable."
    ))
}

/// 程序旁边 compiler 目录里的随包编译器（只有 Windows 完整版有）
fn bundled_sfx() -> Option<PathBuf> {
    if !cfg!(windows) {
        return None;
    }
    let dir = std::env::current_exe().ok()?.parent()?.to_path_buf();
    [dir.join("compiler").join(DEVKIT_SFX), dir.join(DEVKIT_SFX)].into_iter().find(|p| p.is_file())
}

fn public_dir() -> PathBuf {
    std::env::var_os("PUBLIC").map(PathBuf::from).unwrap_or_else(|| PathBuf::from(r"C:\Users\Public"))
}

/// 编一个最小的动态库，看编译器能不能用
fn probe(gcc: &Path) -> bool {
    let Ok(d) = WorkDir::new() else { return false };
    if std::fs::write(d.0.join("p.c"), "int ohmseek_probe(void) { return 1; }\n").is_err() {
        return false;
    }
    let mut cmd = Command::new(gcc);
    cmd.current_dir(&d.0).args(["-shared", "p.c", "-o", "p.dll"]);
    no_window(&mut cmd);
    cmd.output().is_ok_and(|o| o.status.success()) && d.0.join("p.dll").is_file()
}

/// 随包编译器：解压过（有完成标记，或能编译）就直接用；没有或解压到一半就重来。
/// 先解压到 `w64devkit-2.11.part-<进程号>`，验过再改名，中途断了不会留下一个看着完整的目录。
fn devkit(sfx: &Path) -> Result<PathBuf, String> {
    let public = public_dir();
    let root = public.join(DEVKIT_DIR);
    let gcc_in = |r: &Path| r.join("w64devkit").join("bin").join("gcc.exe");
    let gcc = gcc_in(&root);
    if gcc.is_file() && root.join(MARK).is_file() {
        return Ok(gcc);
    }
    if gcc.is_file() && probe(&gcc) {
        let _ = std::fs::write(root.join(MARK), DEVKIT_SHA256);
        return Ok(gcc);
    }
    if !ascii(&root) {
        return Err(tr!("随包编译器要解压到纯英文路径，{} 不是；请用 --cc 指定别的 gcc", "the bundled compiler must be unpacked to an ASCII-only path, and {} is not; give another gcc with --cc", root.display()));
    }
    let bytes = std::fs::read(sfx).map_err(|e| tr!("读 {}：{e}", "cannot read {}: {e}", sfx.display()))?;
    let got = sha256_hex(&bytes);
    if got != DEVKIT_SHA256 {
        return Err(tr!("随包编译器 {} 校验不对（SHA256 {got}，应为 {DEVKIT_SHA256}），文件可能损坏，请重新下载", "the bundled compiler {} fails its check (SHA256 {got}, expected {DEVKIT_SHA256}); the file may be damaged, please download it again", sfx.display()));
    }
    // 以前中断留下的半截目录：一小时没动过的清掉
    if let Ok(rd) = std::fs::read_dir(&public) {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().into_owned();
            let old = e.metadata().and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).is_some_and(|a| a.as_secs() > 3600);
            if n.starts_with(&format!("{DEVKIT_DIR}.part-")) && old {
                let _ = std::fs::remove_dir_all(e.path());
            }
        }
    }
    let part = public.join(format!("{DEVKIT_DIR}.part-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&part);
    eprintln!("{}", tr!("第一次用：正在把随包的 C 编译器解压到 {}，大约一分钟……", "first use: unpacking the bundled C compiler to {}, about a minute...", root.display()));
    // 自解压包是图形界面程序，会弹进度窗口：藏起来，进度只在命令行提示
    let code = unpack_hidden(sfx, &part).map_err(|e| tr!("运行 {}：{e}", "cannot run {}: {e}", sfx.display()))?;
    let pg = gcc_in(&part);
    if code != 0 || !pg.is_file() || !probe(&pg) {
        let _ = std::fs::remove_dir_all(&part);
        return Err(tr!("随包编译器解压失败（{}，退出码 {code}）", "unpacking the bundled compiler failed ({}, exit code {code})", sfx.display()));
    }
    let _ = std::fs::write(part.join(MARK), DEVKIT_SHA256);
    if root.exists() {
        // 旧目录不完整：改名留着，不删别人的东西
        let aside = public.join(format!("{DEVKIT_DIR}.broken-{}", std::process::id()));
        if std::fs::rename(&root, &aside).is_ok() {
            eprintln!("{}", tr!("原来的 {} 不完整，已改名为 {}，确认没用可以删掉", "the old {} was incomplete and has been renamed to {}; delete it if you do not need it", root.display(), aside.display()));
        }
    }
    if std::fs::rename(&part, &root).is_err() {
        // 别的进程刚解压好：用它的
        let _ = std::fs::remove_dir_all(&part);
        if !(gcc.is_file() && root.join(MARK).is_file()) {
            return Err(tr!("随包编译器解压后改名到 {} 失败", "could not move the unpacked compiler to {}", root.display()));
        }
    }
    Ok(gcc)
}

/// 运行自解压包 `sfx -o<dir> -y`，窗口藏起来，等它结束，返回退出码
#[cfg(windows)]
fn unpack_hidden(sfx: &Path, dir: &Path) -> Result<u32, String> {
    use std::ffi::c_void;
    use std::os::windows::ffi::OsStrExt;
    #[repr(C)]
    #[allow(dead_code)]
    struct StartupInfo {
        cb: u32,
        reserved: *mut u16,
        desktop: *mut u16,
        title: *mut u16,
        x: u32,
        y: u32,
        xsize: u32,
        ysize: u32,
        xchars: u32,
        ychars: u32,
        fill: u32,
        flags: u32,
        show: u16,
        cb_reserved2: u16,
        reserved2: *mut u8,
        stdin: *mut c_void,
        stdout: *mut c_void,
        stderr: *mut c_void,
    }
    #[repr(C)]
    #[allow(dead_code)]
    struct ProcInfo {
        process: *mut c_void,
        thread: *mut c_void,
        pid: u32,
        tid: u32,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn CreateProcessW(app: *const u16, cmd: *mut u16, pa: *mut c_void, ta: *mut c_void, inherit: i32, flags: u32, env: *mut c_void, cwd: *const u16, si: *mut StartupInfo, pi: *mut ProcInfo) -> i32;
        fn WaitForSingleObject(h: *mut c_void, ms: u32) -> u32;
        fn GetExitCodeProcess(h: *mut c_void, code: *mut u32) -> i32;
        fn CloseHandle(h: *mut c_void) -> i32;
        fn GetLastError() -> u32;
    }
    let wide = |s: &std::ffi::OsStr| -> Vec<u16> { s.encode_wide().chain([0]).collect() };
    let app = wide(sfx.as_os_str());
    let line = format!("\"{}\" \"-o{}\" -y", sfx.display(), dir.display());
    let mut cmd = wide(std::ffi::OsStr::new(&line));
    let mut si: StartupInfo = unsafe { std::mem::zeroed() };
    si.cb = std::mem::size_of::<StartupInfo>() as u32;
    si.flags = 1; // STARTF_USESHOWWINDOW
    si.show = 0; // SW_HIDE
    let mut pi: ProcInfo = unsafe { std::mem::zeroed() };
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    let ok = unsafe { CreateProcessW(app.as_ptr(), cmd.as_mut_ptr(), std::ptr::null_mut(), std::ptr::null_mut(), 0, CREATE_NO_WINDOW, std::ptr::null_mut(), std::ptr::null(), &mut si, &mut pi) };
    if ok == 0 {
        return Err(format!("CreateProcess: {}", unsafe { GetLastError() }));
    }
    let mut code = 1u32;
    unsafe {
        WaitForSingleObject(pi.process, u32::MAX);
        GetExitCodeProcess(pi.process, &mut code);
        CloseHandle(pi.thread);
        CloseHandle(pi.process);
    }
    Ok(code)
}

#[cfg(not(windows))]
fn unpack_hidden(_sfx: &Path, _dir: &Path) -> Result<u32, String> {
    Err("the bundled compiler is Windows only".into())
}

// ---------------------------------------------------------------- 临时目录

/// 纯英文路径下的临时目录，离开作用域时整个删掉
struct WorkDir(PathBuf);

impl WorkDir {
    fn new() -> Result<WorkDir, String> {
        let t = std::env::temp_dir();
        let base = if ascii(&t) { t } else { public_dir().join("ohmseek-tmp") };
        if !ascii(&base) {
            return Err(tr!("找不到纯英文的临时目录（试过 {}），请把环境变量 TEMP 设到纯英文路径", "no ASCII-only temporary folder found (tried {}); set TEMP to an ASCII-only path", base.display()));
        }
        static SEQ: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let k = SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.subsec_nanos());
        let d = base.join(format!("ohmseek-{}-{k}-{nanos}", std::process::id()));
        std::fs::create_dir_all(&d).map_err(|e| tr!("建临时目录 {}：{e}", "cannot create the temporary folder {}: {e}", d.display()))?;
        Ok(WorkDir(d))
    }
}

impl Drop for WorkDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

// ---------------------------------------------------------------- 动态库

#[cfg(windows)]
mod sys {
    use std::ffi::c_void;
    #[link(name = "kernel32")]
    extern "system" {
        fn LoadLibraryW(name: *const u16) -> *mut c_void;
        fn GetProcAddress(h: *mut c_void, name: *const u8) -> *mut c_void;
        fn FreeLibrary(h: *mut c_void) -> i32;
        fn GetLastError() -> u32;
    }
    pub fn open(p: &std::path::Path) -> Result<*mut c_void, String> {
        use std::os::windows::ffi::OsStrExt;
        let w: Vec<u16> = p.as_os_str().encode_wide().chain([0]).collect();
        let h = unsafe { LoadLibraryW(w.as_ptr()) };
        if h.is_null() { Err(format!("LoadLibrary {}: {}", p.display(), unsafe { GetLastError() })) } else { Ok(h) }
    }
    pub fn sym(h: *mut c_void, name: &str) -> *mut c_void {
        let c: Vec<u8> = name.bytes().chain([0]).collect();
        unsafe { GetProcAddress(h, c.as_ptr()) }
    }
    pub fn close(h: *mut c_void) {
        unsafe { FreeLibrary(h) };
    }
}

#[cfg(not(windows))]
mod sys {
    use std::ffi::{c_char, c_int, c_void, CStr};
    #[cfg_attr(target_os = "linux", link(name = "dl"))]
    extern "C" {
        fn dlopen(file: *const c_char, mode: c_int) -> *mut c_void;
        fn dlsym(h: *mut c_void, name: *const c_char) -> *mut c_void;
        fn dlclose(h: *mut c_void) -> c_int;
        fn dlerror() -> *const c_char;
    }
    pub fn open(p: &std::path::Path) -> Result<*mut c_void, String> {
        use std::os::unix::ffi::OsStrExt;
        let c: Vec<u8> = p.as_os_str().as_bytes().iter().copied().chain([0]).collect();
        let h = unsafe { dlopen(c.as_ptr() as *const c_char, 2) }; // RTLD_NOW
        if h.is_null() {
            let e = unsafe { dlerror() };
            Err(if e.is_null() { "dlopen".into() } else { unsafe { CStr::from_ptr(e) }.to_string_lossy().into_owned() })
        } else {
            Ok(h)
        }
    }
    pub fn sym(h: *mut c_void, name: &str) -> *mut c_void {
        let c: Vec<u8> = name.bytes().chain([0]).collect();
        unsafe { dlsym(h, c.as_ptr() as *const c_char) }
    }
    pub fn close(h: *mut c_void) {
        unsafe { dlclose(h) };
    }
}

struct Lib(*mut c_void);

impl Drop for Lib {
    fn drop(&mut self) {
        sys::close(self.0);
    }
}

#[repr(C)]
struct RawVar {
    name: *const c_char,
    unit: *const c_char,
    f: *const f32,
    d: *const f64,
}

/// 登记表里的一个变量
pub struct CVar {
    pub name: String,
    pub unit: String,
    f: *const f32,
    d: *const f64,
}

impl CVar {
    /// 当前值；float 变量另给原样的 f32，写 CSV 时按 f32 的最短写法
    pub fn get(&self) -> (f64, Option<f32>) {
        unsafe {
            if self.f.is_null() { (*self.d, None) } else { (*self.f as f64, Some(*self.f)) }
        }
    }
}

type ApiFn = unsafe extern "C" fn() -> i32;
type FsFn = unsafe extern "C" fn() -> f64;
type InitFn = unsafe extern "C" fn();
/// 第 1 版第二个参数是 double[2]，第 2 版是 ohmseek_pwm，都是一个指针
type StepFn = unsafe extern "C" fn(*const f64, *mut c_void);
type NamesFn = unsafe extern "C" fn() -> *const c_char;
type VarsFn = unsafe extern "C" fn(*mut i32) -> *const RawVar;

/// 编好、载入的控制代码。字段顺序有讲究：先卸动态库，再删临时目录。
pub struct CtlLib {
    lib: Lib,
    _dir: WorkDir,
    init: InitFn,
    step: StepFn,
    /// 控制频率 Hz；第 2 版可以是 0 = 每个 PWM 周期算一次
    pub fs: f64,
    /// 第 2 版：要读的探针、要驱动的门极（第 1 版为空）
    pub inputs: Vec<String>,
    pub gates: Vec<String>,
    pub vars: Vec<CVar>,
    /// 编译器的警告（原样）
    pub warnings: String,
    /// 用的哪个编译器
    pub compiler: String,
}

/// 登记表名字：字母或下划线开头，字母 / 数字 / 下划线，最长 63
pub fn valid_name(n: &str) -> bool {
    let b = n.as_bytes();
    !b.is_empty() && b.len() <= 63 && (b[0].is_ascii_alphabetic() || b[0] == b'_') && b.iter().all(|c| c.is_ascii_alphanumeric() || *c == b'_')
}

impl CtlLib {
    /// 编译载入控制代码：`file` 为 None 时用 `builtin`（源码, 文件名）。返回（库，显示名，源码文本）；编译器的警告打到 stderr
    pub fn load(c: &Circuit, file: Option<&str>, builtin: (&[u8], &str), cc: Option<&str>, api: i32) -> Result<(CtlLib, String, String), String> {
        let (bytes, shown, dir) = match file {
            Some(f) => {
                let b = std::fs::read(f).map_err(|e| tr!("读 {f}：{e}", "cannot read {f}: {e}"))?;
                // 编译在临时目录里进行，用户目录要给绝对路径（只写文件名时就是当前目录）
                let dir = std::env::current_dir().ok().and_then(|d| Some(d.join(Path::new(f).parent()?)));
                (b, f, dir)
            }
            None => (builtin.0.to_vec(), builtin.1, None),
        };
        // 电路探针已经占用的列名（采样输入都是探针）
        let taken: Vec<&str> = c.probes.iter().map(|p| p.name.as_str()).collect();
        let lib = CtlLib::build(&bytes, shown, dir.as_deref(), cc, &taken, api)?;
        if !lib.warnings.is_empty() {
            eprintln!("{}", tr!("C 编译器的警告（不影响运行）：\n{}", "C compiler warnings (the run continues):\n{}", lib.warnings));
        }
        Ok((lib, crate::html::file_name(shown), String::from_utf8_lossy(&bytes).into_owned()))
    }

    /// 登记表的（名字，单位），给网页用
    pub fn var_units(&self) -> Vec<(String, String)> {
        self.vars.iter().map(|v| (v.name.clone(), v.unit.clone())).collect()
    }

    /// 编译并载入。`src` 是源文件原样的字节，`shown` 是报错里显示的文件名，`user_dir` 让用户自己的头文件也找得到；
    /// `taken` 是已经被占用的列名（输入量、电路探针），登记表不能和它们重名；`api` 是本程序要的接口版本（1 或 2）。
    pub fn build(src: &[u8], shown: &str, user_dir: Option<&Path>, cc: Option<&str>, taken: &[&str], api: i32) -> Result<CtlLib, String> {
        let comp = find_compiler(cc)?;
        let dir = WorkDir::new()?;
        std::fs::write(dir.0.join(SRC), src).map_err(|e| tr!("写 {}：{e}", "cannot write {}: {e}", dir.0.display()))?;
        std::fs::write(dir.0.join("ohmseek_ctl.h"), HEADER).map_err(|e| tr!("写 {}：{e}", "cannot write {}: {e}", dir.0.display()))?;
        let out = dir.0.join(if cfg!(windows) { "ctl.dll" } else { "ctl.so" });
        let mut cmd = Command::new(&comp.exe);
        cmd.current_dir(&dir.0).args(CFLAGS).arg("-shared");
        if !cfg!(windows) {
            cmd.arg("-fPIC");
        }
        if let Some(d) = user_dir {
            cmd.arg("-iquote").arg(d);
        }
        cmd.arg(SRC).arg("-o").arg(&out);
        if !cfg!(windows) {
            cmd.arg("-lm");
        }
        if let Some(bin) = comp.exe.parent().filter(|p| !p.as_os_str().is_empty()) {
            let path = std::env::var_os("PATH").unwrap_or_default();
            let joined = std::env::join_paths(std::iter::once(bin.to_path_buf()).chain(std::env::split_paths(&path))).unwrap_or(path);
            cmd.env("PATH", joined);
        }
        no_window(&mut cmd);
        let cname = comp.exe.display().to_string();
        let o = cmd.output().map_err(|e| tr!("运行 C 编译器 {cname}：{e}", "cannot run the C compiler {cname}: {e}"))?;
        let msg = String::from_utf8_lossy(&o.stderr).replace(SRC, shown).trim_end().to_string();
        if !o.status.success() || !out.is_file() {
            return Err(tr!("C 控制代码编译没通过（编译器 {cname}），编译器的原话：\n{msg}", "the C control code did not compile (compiler {cname}); the compiler says:\n{msg}"));
        }
        let lib = Lib(sys::open(&out).map_err(|e| tr!("载入编译好的控制代码失败：{e}", "cannot load the compiled control code: {e}"))?);
        let get = |n: &str| {
            let p = sys::sym(lib.0, n);
            if p.is_null() { Err(tr!("控制代码里没有 {n}（见 ohmseek_ctl.h）", "the control code does not define {n} (see ohmseek_ctl.h)")) } else { Ok(p) }
        };
        // 函数指针来自刚编好的库，签名由 ohmseek_ctl.h 约定。先查版本：版本不同，后面的函数和签名也不同
        let v = unsafe { std::mem::transmute::<*mut c_void, ApiFn>(get("ohmseek_ctl_api")?)() };
        if v != api {
            let hint = match v {
                1 => tr!("；第 1 版的控制代码用 totem_pfc 跑", "; run version 1 control code with totem_pfc"),
                2 => tr!("；第 2 版的控制代码用 ohmseek --ctl 跑", "; run version 2 control code with ohmseek --ctl"),
                _ => String::new(),
            };
            return Err(tr!("控制代码按接口第 {v} 版写，这个程序用第 {api} 版，见 ohmseek_ctl.h{hint}", "the control code was written for interface version {v}, this program uses version {api}; see ohmseek_ctl.h{hint}"));
        }
        let names = |f: &str, max: usize| -> Result<Vec<String>, String> {
            let p = unsafe { std::mem::transmute::<*mut c_void, NamesFn>(get(f)?)() };
            let s = if p.is_null() { String::new() } else { unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned() };
            let v: Vec<String> = s.split_whitespace().map(String::from).collect();
            if v.is_empty() || v.len() > max {
                let n = v.len();
                return Err(tr!("{f}() 要给出 1 到 {max} 个名字，用空格分开；现在是 {n} 个", "{f}() must return 1 to {max} names separated by spaces; it returned {n}"));
            }
            if let Some(d) = v.iter().enumerate().find(|(i, x)| v[..*i].contains(x)).map(|(_, x)| x) {
                return Err(tr!("{f}() 里 {d} 写了两次", "{f}() lists {d} twice"));
            }
            Ok(v)
        };
        let (inputs, gates) = if api == 2 { (names("ohmseek_ctl_inputs", MAX_INPUTS)?, names("ohmseek_ctl_gates", MAX_GATES)?) } else { (vec![], vec![]) };
        let (fs, init, step, vars) = (get("ohmseek_ctl_fs")?, get("ohmseek_ctl_init")?, get("ohmseek_ctl_step")?, get("ohmseek_ctl_vars")?);
        let (fs, init, step, vars) = unsafe {
            (
                std::mem::transmute::<*mut c_void, FsFn>(fs),
                std::mem::transmute::<*mut c_void, InitFn>(init),
                std::mem::transmute::<*mut c_void, StepFn>(step),
                std::mem::transmute::<*mut c_void, VarsFn>(vars),
            )
        };
        let fs = unsafe { fs() };
        if !(fs.is_finite() && (fs > 0.0 || (api == 2 && fs == 0.0)) && fs <= 10e6) {
            return Err(tr!("ohmseek_ctl_fs() 给出的控制频率 {fs} Hz 不合理（要在 0 到 10 MHz 之间）", "ohmseek_ctl_fs() returned an unreasonable control frequency {fs} Hz (must be between 0 and 10 MHz)"));
        }
        let mut n = -1i32;
        let table = unsafe { vars(&mut n) };
        if !(0..=4096).contains(&n) || (n > 0 && table.is_null()) {
            return Err(tr!("ohmseek_ctl_vars() 给出的登记表长度 {n} 不对", "ohmseek_ctl_vars() returned a bad table length {n}"));
        }
        let mut out_vars: Vec<CVar> = vec![];
        for i in 0..n as usize {
            let r = unsafe { &*table.add(i) };
            let k = i + 1;
            let s = |p: *const c_char| if p.is_null() { None } else { Some(unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned()) };
            let name = s(r.name).ok_or_else(|| tr!("登记表第 {k} 项没有名字", "entry {k} of the variable table has no name"))?;
            let unit = s(r.unit).unwrap_or_default();
            if !valid_name(&name) {
                return Err(tr!("登记表第 {k} 项的名字 \"{name}\" 不合法：只能用英文字母、数字、下划线，不能以数字开头，最长 63 个字符", "entry {k} of the variable table: \"{name}\" is not a valid name (letters, digits and underscore only, not starting with a digit, at most 63 characters)"));
            }
            if RESERVED.contains(&name.as_str()) || taken.contains(&name.as_str()) {
                return Err(tr!("登记表第 {k} 项的名字 \"{name}\" 已被占用（保留名 {} 或已有的列 {}），换个名字", "entry {k} of the variable table: the name \"{name}\" is already taken (reserved {} or existing column {}); use another name", RESERVED.join(" "), taken.join(" ")));
            }
            if let Some(j) = out_vars.iter().position(|v| v.name == name) {
                let j = j + 1;
                return Err(tr!("登记表第 {j} 项和第 {k} 项重名：\"{name}\"", "entries {j} and {k} of the variable table have the same name \"{name}\""));
            }
            if unit.chars().any(|c| c.is_control() || c == ',' || c == '"') {
                return Err(tr!("登记表第 {k} 项（{name}）的单位里不能有逗号、引号或控制字符", "entry {k} of the variable table ({name}): the unit must not contain commas, quotes or control characters"));
            }
            if r.f.is_null() == r.d.is_null() {
                return Err(tr!("登记表第 {k} 项（{name}）要用 OHMSEEK_FLOAT 或 OHMSEEK_DOUBLE 给出一个变量地址", "entry {k} of the variable table ({name}) must give one variable address with OHMSEEK_FLOAT or OHMSEEK_DOUBLE"));
            }
            out_vars.push(CVar { name, unit, f: r.f, d: r.d });
        }
        Ok(CtlLib { lib, _dir: dir, init, step, fs, inputs, gates, vars: out_vars, warnings: msg, compiler: format!("{cname} ({})", comp.how) })
    }

    pub fn init(&self) {
        unsafe { (self.init)() }
    }

    /// 一个控制周期：`inp` 3 个输入，`out` 2 个输出（接口第 1 版）
    pub fn step(&self, inp: &[f64; 3], out: &mut [f64; 2]) {
        let _ = &self.lib;
        unsafe { (self.step)(inp.as_ptr(), out.as_mut_ptr() as *mut c_void) }
    }

    /// 一次控制计算（接口第 2 版）：`inp` 按 `inputs` 的顺序
    pub fn step_pwm(&self, inp: &[f64], out: &mut Pwm) {
        assert_eq!(inp.len(), self.inputs.len());
        unsafe { (self.step)(inp.as_ptr(), out as *mut Pwm as *mut c_void) }
    }
}

// ---------------------------------------------------------------- SHA-256（校验随包编译器）

pub fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bits.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([chunk[4 * i], chunk[4 * i + 1], chunk[4 * i + 2], chunk[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut v = h;
        for i in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for (a, b) in h.iter_mut().zip(v) {
            *a = a.wrapping_add(b);
        }
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn sha256_known() {
        assert_eq!(super::sha256_hex(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(super::sha256_hex(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        assert_eq!(super::sha256_hex(&[b'a'; 1000]), "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
    }

    #[test]
    fn names() {
        for (n, ok) in [("iref", true), ("_x1", true), ("1x", false), ("a-b", false), ("", false), ("中文", false), (&"a".repeat(64) as &str, false)] {
            assert_eq!(super::valid_name(n), ok, "{n}");
        }
    }
}
