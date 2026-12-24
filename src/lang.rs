// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 提示语言：中文或英文。每条提示用 `tr!(中文, 英文, 参数…)` 写成一对，编译时两边都按 `format!` 检查。
//!
//! 库默认英文；命令行程序在 `main` 里调 [`init`]，按这个顺序定：`--lang zh|en` > 环境变量 `OHMSEEK_LANG` > 系统语言。

use std::sync::atomic::{AtomicBool, Ordering};

static ZH: AtomicBool = AtomicBool::new(false);

/// 当前是不是中文
pub fn is_zh() -> bool {
    ZH.load(Ordering::Relaxed)
}

pub fn set_zh(on: bool) {
    ZH.store(on, Ordering::Relaxed);
}

/// 二选一（不带参数的短词）
pub fn pick(zh: &'static str, en: &'static str) -> &'static str {
    if is_zh() { zh } else { en }
}

/// 按当前语言拼一条提示，返回 `String`
#[macro_export]
macro_rules! tr {
    ($zh:literal, $en:literal $(, $a:expr)* $(,)?) => {
        if $crate::lang::is_zh() { format!($zh $(, $a)*) } else { format!($en $(, $a)*) }
    };
}

/// 两种语言都要（网页里可以切换语言）：`[中文, 英文]`
macro_rules! both {
    ($zh:literal, $en:literal $(, $a:expr)* $(,)?) => {
        [format!($zh $(, $a)*), format!($en $(, $a)*)]
    };
}

/// `zh`、`zh_CN.UTF-8`、`zh-Hans` … 都算中文
fn zh_tag(s: &str) -> bool {
    s.get(..2).is_some_and(|p| p.eq_ignore_ascii_case("zh"))
}

#[cfg(windows)]
fn system_zh() -> bool {
    #[link(name = "kernel32")]
    extern "system" {
        fn GetUserDefaultUILanguage() -> u16;
    }
    // 低 10 位是主语言，0x04 = 中文
    unsafe { GetUserDefaultUILanguage() & 0x3ff == 0x04 }
}

#[cfg(not(windows))]
fn system_zh() -> bool {
    ["LC_ALL", "LC_MESSAGES", "LANG"].iter().filter_map(|k| std::env::var(k).ok()).find(|v| !v.is_empty()).is_some_and(|v| zh_tag(&v))
}

/// 命令行开头调一次：定语言，返回去掉 `--lang` 的参数（不含程序名）
pub fn init(args: impl IntoIterator<Item = String>) -> Result<Vec<String>, String> {
    set_zh(match std::env::var("OHMSEEK_LANG") {
        Ok(v) if !v.is_empty() => zh_tag(&v),
        _ => system_zh(),
    });
    let mut rest = vec![];
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        if a != "--lang" {
            rest.push(a);
            continue;
        }
        match it.next().as_deref() {
            Some("zh") => set_zh(true),
            Some("en") => set_zh(false),
            _ => return Err(tr!("--lang 只认 zh 或 en", "--lang must be zh or en")),
        }
    }
    Ok(rest)
}

#[cfg(test)]
mod tests {
    #[test]
    fn language_tags() {
        for (s, want) in [("zh", true), ("zh_CN.UTF-8", true), ("ZH-Hans", true), ("en_US", false), ("C", false), ("", false), ("中文", false)] {
            assert_eq!(super::zh_tag(s), want, "{s}");
        }
    }
}
