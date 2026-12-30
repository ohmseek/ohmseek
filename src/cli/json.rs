// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 够用就好的 JSON：写字符串，按键名取字符串。

/// 带引号、转义好的 JSON 字符串
pub fn quote(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// 取第一个 `"key": "…"` 的值。字符串内部的引号都带反斜杠，不会错认成键
pub fn get(text: &str, key: &str) -> Option<String> {
    let k = format!("\"{key}\"");
    let mut from = 0;
    while let Some(i) = text[from..].find(&k) {
        let at = from + i;
        from = at + k.len();
        if let Some(v) = text[from..].trim_start().strip_prefix(':').and_then(|r| r.trim_start().strip_prefix('"')) {
            if !text[..at].ends_with('\\') {
                return unquote(v);
            }
        }
    }
    None
}

/// 从开引号后面读到闭引号
fn unquote(s: &str) -> Option<String> {
    let mut o = String::new();
    let mut it = s.chars();
    let mut high: Option<u32> = None;
    loop {
        match it.next()? {
            '"' => return Some(o),
            '\\' => match it.next()? {
                'n' => o.push('\n'),
                't' => o.push('\t'),
                'r' => o.push('\r'),
                'b' => o.push('\u{8}'),
                'f' => o.push('\u{c}'),
                'u' => {
                    let mut v = 0;
                    for _ in 0..4 {
                        v = v * 16 + it.next()?.to_digit(16)?;
                    }
                    match (high.take(), v) {
                        (_, 0xd800..=0xdbff) => high = Some(v),
                        (Some(h), 0xdc00..=0xdfff) => o.extend(char::from_u32(0x10000 + ((h - 0xd800) << 10) + (v - 0xdc00))),
                        _ => o.push(char::from_u32(v).unwrap_or('\u{fffd}')),
                    }
                }
                c => o.push(c),
            },
            c => o.push(c),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let s = "路径 C:\\a \"b\"\n\t末行\u{1}";
        assert_eq!(get(&format!("{{\"n\":1,\"k\" : {}}}", quote(s)), "k").unwrap(), s);
    }

    #[test]
    fn keys_inside_strings_do_not_match() {
        let t = r#"{"body":"说 \"tag_name\":\"v9.9.9\" 不算","tag_name":"v0.5.0","e":"\ud83d\ude00"}"#;
        assert_eq!(get(t, "tag_name").unwrap(), "v0.5.0");
        assert_eq!(get(t, "e").unwrap(), "😀");
        assert_eq!(get(t, "none"), None);
        assert_eq!(get("{\"k\":\"没完", "k"), None);
    }
}
