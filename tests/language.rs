// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 提示语言：`--lang en` 的输出里不能混中文，`--lang zh` 要是中文；波形和退出码不受语言影响。

use std::process::{Command, Output};

fn cjk(s: &str) -> bool {
    s.chars().any(|c| matches!(c, '\u{3000}'..='\u{303f}' | '\u{4e00}'..='\u{9fff}' | '\u{ff00}'..='\u{ffef}'))
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

fn both(exe: &str, args: &[&str]) -> [Output; 2] {
    ["zh", "en"].map(|l| Command::new(exe).args(["--lang", l]).args(args).output().unwrap())
}

#[test]
fn messages_follow_language() {
    let dir = std::env::temp_dir().join(format!("ohmseek_lang_test_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = |n: &str, s: &str| {
        let p = dir.join(n);
        std::fs::write(&p, s).unwrap();
        p.to_string_lossy().into_owned()
    };
    let (ohmseek, ac, pfc) = (env!("CARGO_BIN_EXE_ohmseek"), env!("CARGO_BIN_EXE_ohmseek_ac"), env!("CARGO_BIN_EXE_totem_pfc"));
    let bad = [
        "R R1 a 0\n",
        "R R1 a 0 0\n",
        "R R1 a 0 1k x=1\n",
        "V V1 a 0 1\nR R1 a 0 1k\nR R1 a 0 1k\n",
        "V V1 a 0 1\nD D1 a 0 foo=1\n",
        "V V1 a 0 1\nV V2 a 0 2\nR R1 a 0 1\n",
        "S S1 a 0 gate=G\n",
        "GATE G period=0 on=0 off=0\n",
        "Q what\n",
        "V V1 a 0 1\nR R1 a 0 1k\n.ic i(R1)=1\n",
    ];
    for (i, net) in bad.iter().enumerate() {
        let f = file(&format!("bad{i}.cir"), net);
        let [zh, en] = both(ohmseek, &[&f]);
        assert!(zh.status.code() == Some(2) && en.status.code() == Some(2), "{net}");
        assert!(cjk(&text(&zh)), "{net}: {}", text(&zh));
        assert!(!cjk(&text(&en)) && text(&en).contains("error"), "{net}: {}", text(&en));
    }
    for exe in [ohmseek, ac] {
        let [zh, en] = both(exe, &[]);
        assert!(text(&zh).contains("用法") && text(&en).contains("usage") && !cjk(&text(&en)));
    }
    let bad_lang = Command::new(ohmseek).args(["--lang", "fr"]).output().unwrap();
    assert_eq!(bad_lang.status.code(), Some(2));

    // 正常跑：波形逐字节相同，只有提示不同
    let run = |l: &str| {
        let out = dir.join(format!("pfc_{l}.csv")).to_string_lossy().into_owned();
        let o = Command::new(pfc).args(["--tend", "0.12", "--out", &out, "--lang", l]).output().unwrap();
        assert!(o.status.success(), "{}", text(&o));
        (std::fs::read(&out).unwrap(), text(&o))
    };
    let ((a, zh), (b, en)) = (run("zh"), run("en"));
    assert!(a == b && cjk(&zh) && !cjk(&en), "{en}");
    let _ = std::fs::remove_dir_all(&dir);
}
