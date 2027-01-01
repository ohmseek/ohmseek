// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 把 CSV 和电路图数据塞进单文件网页（`viewer/wave.html`），双击就能看，不联网、不装东西。

const PAGE: &str = include_str!("../viewer/wave.html");
const SLOT: &str = "/*OHMSEEK_DATA*/null";

/// 随网页带上的源文件，显示在「控制算法」面板里
pub struct Source<'a> {
    pub name: &'a str,
    pub text: &'a str,
    /// true = 控制算法；一份都没有时，网页说明是开环
    pub control: bool,
    /// 控制量的采样表（CSV，每次控制计算一行）；空 = 主波形表本身就是
    pub samples: &'a str,
    /// C 代码登记表里的变量：（名字，单位），网页把它们当成可选的阶梯波形
    pub vars: &'a [(String, String)],
}

/// 路径 → 文件名（网页里不带本机目录）
pub fn file_name(path: &str) -> String {
    std::path::Path::new(path).file_name().map_or(path.to_string(), |n| n.to_string_lossy().into_owned())
}

/// 放大的一次开关：（[中文名, 英文名]，CSV，一开始显示的列）
pub type Zoom = ([String; 2], String, Vec<String>);

/// 生成网页正文。`csv` 第一列必须是时间（秒）；`circuit` 是 [`crate::layout::drawing`] 的 JSON，`title` = [中文, 英文]。
pub fn render(title: [&str; 2], csv: &str, circuit: &str, sources: &[Source], zoom: &[Zoom]) -> String {
    let mut js = String::with_capacity(csv.len() + csv.len() / 16);
    esc(&mut js, csv);
    let q = |s: &str| {
        let mut o = String::new();
        esc(&mut o, s);
        o
    };
    let t = title.map(q);
    let src: Vec<String> = sources
        .iter()
        .map(|s| {
            let v: Vec<String> = s.vars.iter().map(|(n, u)| format!("[\"{}\",\"{}\"]", q(n), q(u))).collect();
            format!("{{n:\"{}\",c:{},t:\"{}\",s:\"{}\",v:[{}]}}", q(s.name), s.control, q(s.text), q(s.samples), v.join(","))
        })
        .collect();
    let zm: Vec<String> = zoom
        .iter()
        .map(|(n, csv, show)| {
            let s: Vec<String> = show.iter().map(|s| format!("\"{}\"", q(s))).collect();
            format!("{{title:[\"{}\",\"{}\"],csv:\"{}\",show:[{}]}}", q(&n[0]), q(&n[1]), q(csv), s.join(","))
        })
        .collect();
    PAGE.replacen(SLOT, &format!("{{title:[\"{}\",\"{}\"],csv:\"{js}\",circuit:{},src:[{}],zoom:[{}]}}", t[0], t[1], circuit.replace('<', "\\u003c"), src.join(","), zm.join(",")), 1)
}

/// JS 字符串转义；`<` 也转掉，内容里出现 `</script>` 不会截断页面
fn esc(o: &mut String, s: &str) {
    for ch in s.chars() {
        match ch {
            '\\' => o.push_str("\\\\"),
            '"' => o.push_str("\\\""),
            '\n' => o.push_str("\\n"),
            '\r' => {}
            '<' => o.push_str("\\u003c"),
            '\u{2028}' => o.push_str("\\u2028"),
            '\u{2029}' => o.push_str("\\u2029"),
            c => o.push(c),
        }
    }
}

pub fn write(path: &str, title: [&str; 2], csv: &str, circuit: &str, sources: &[Source], zoom: &[Zoom]) -> Result<(), String> {
    std::fs::write(path, render(title, csv, circuit, sources, zoom)).map_err(|e| tr!("写 {path}：{e}", "cannot write {path}: {e}"))
}

#[cfg(test)]
mod tests {
    #[test]
    fn data_is_embedded_and_escaped() {
        assert_eq!(super::PAGE.matches(super::SLOT).count(), 1, "模板里数据占位必须正好一处");
        let h = super::render(["a\"</script>", "b"], "t_s,x\n0,1\n", "null", &[super::Source { name: "a.rs", text: "if x < 1 {}\n</script>", control: true, samples: "t_s,y\n", vars: &[("y".into(), "A".into())] }], &[(["一".into(), "1".into()], "t_s,z\n".into(), vec!["z".into()])]);
        assert!(h.contains(",\"b\"],csv:\"t_s,x\\n0,1\\n\"") && h.contains("a\\\"\\u003c/script>"));
        assert!(h.contains("src:[{n:\"a.rs\",c:true,t:\"if x \\u003c 1 {}\\n\\u003c/script>\",s:\"t_s,y\\n\",v:[[\"y\",\"A\"]]}]"));
        assert!(h.contains("zoom:[{title:[\"一\",\"1\"],csv:\"t_s,z\\n\",show:[\"z\"]}]"));
        assert!(!h.contains(super::SLOT));
    }
}
