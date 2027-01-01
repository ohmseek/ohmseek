// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 宁波锐克尔电子有限公司

//! 边算边写的 CSV 文件，大小有上限（`--max-csv`）。
//!
//! 写到上限时把整份抽稀再接着写：每若干行一组，留下组里的第一行和每一列最大、最小的那几行，别的丢掉。
//! 留下的都是原来的行，一个字不改，所以尖峰的高度和时刻都准；但点少了，用它积分算平均、有效值就不准了。
//! 每满一次，后来的行也多抽一遍，整份文件疏密一致。

use std::fs::{File, OpenOptions};
use std::io::{BufRead, BufReader, BufWriter, Seek, SeekFrom, Write};

/// 默认上限（MB）
pub const MAX_MB: f64 = 200.0;

/// 命令行的 `--max-csv N`（MB），换成字节；0 = 不限，没写用默认值
pub fn cap_arg(args: &[String]) -> Result<Option<u64>, String> {
    let mb = match args.iter().position(|a| a == "--max-csv") {
        None => MAX_MB,
        Some(i) => args.get(i + 1).and_then(|s| s.parse::<f64>().ok()).filter(|v| v.is_finite() && *v >= 0.0).ok_or_else(|| tr!("--max-csv 后面要写文件大小的上限，单位 MB；0 = 不限", "--max-csv needs the largest file size in MB; 0 = no limit"))?,
    };
    Ok((mb > 0.0).then_some((mb * 1048576.0) as u64))
}

/// 一组里留下的行：第一行，和每一列（时间除外）最大、最小的行
fn pick(group: &mut Vec<String>) -> Vec<String> {
    let mut best: Vec<[(f64, usize); 2]> = vec![];
    let mut keep = vec![false; group.len()];
    if let Some(k) = keep.first_mut() {
        *k = true;
    }
    for (i, l) in group.iter().enumerate() {
        for (k, v) in l.split(',').skip(1).enumerate() {
            let v = v.parse().unwrap_or(0.0);
            match best.get_mut(k) {
                None => best.push([(v, i); 2]),
                Some([lo, hi]) => {
                    if v < lo.0 {
                        *lo = (v, i);
                    }
                    if v > hi.0 {
                        *hi = (v, i);
                    }
                }
            }
        }
    }
    best.iter().flatten().for_each(|b| keep[b.1] = true);
    group.drain(..).zip(keep).filter(|(_, k)| *k).map(|(l, _)| l).collect()
}

/// 写完的文件
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saved {
    /// 文件里有多少行
    pub rows: usize,
    /// 一共算出多少行；比 `rows` 多说明抽稀过
    pub all: usize,
}

pub struct Table {
    f: BufWriter<File>,
    path: String,
    cap: Option<u64>,
    /// 到上限时报错，不抽稀
    strict: bool,
    head: u64,
    bytes: u64,
    n: Saved,
    /// 一组多少行
    size: usize,
    /// 抽过几次就有几级，新的行依次过
    stages: Vec<Vec<String>>,
    /// 抽稀后最近算出的一行，结束时补上
    last: Option<String>,
}

impl Table {
    /// `head` 是表头，不带换行
    pub fn create(path: &str, head: &str, cap: Option<u64>) -> Result<Table, String> {
        let f = File::create(path).map_err(|e| tr!("写 {path}：{e}", "cannot write {path}: {e}"))?;
        let size = (3 * head.matches(',').count()).max(16);
        let mut t = Table { f: BufWriter::new(f), path: path.into(), cap, strict: false, head: head.len() as u64 + 1, bytes: 0, n: Saved { rows: 0, all: 0 }, size, stages: vec![], last: None };
        t.write(head)?;
        t.n.rows = 0;
        Ok(t)
    }

    /// 到上限时报错而不是抽稀（后面还要用到每一行）
    pub fn strict(mut self) -> Table {
        self.strict = true;
        self
    }

    pub fn path(&self) -> &str {
        &self.path
    }

    fn err(&self, e: std::io::Error) -> String {
        let path = &self.path;
        tr!("写 {path}：{e}", "cannot write {path}: {e}")
    }

    fn write(&mut self, l: &str) -> Result<(), String> {
        self.f.write_all(l.as_bytes()).and_then(|_| self.f.write_all(b"\n")).map_err(|e| self.err(e))?;
        self.bytes += l.len() as u64 + 1;
        self.n.rows += 1;
        Ok(())
    }

    /// 加一行，不带换行
    pub fn line(&mut self, l: &str) -> Result<(), String> {
        self.n.all += 1;
        if self.stages.is_empty() {
            self.write(l)?;
        } else {
            self.last = Some(l.into());
            self.feed(0, vec![l.into()])?;
        }
        if self.cap.is_some_and(|c| self.bytes > c) {
            self.thin()?;
        }
        Ok(())
    }

    /// 把行交给第 `k` 级，满一组就抽稀、交给下一级；过完所有级的写盘
    fn feed(&mut self, k: usize, lines: Vec<String>) -> Result<(), String> {
        if k == self.stages.len() {
            return lines.iter().try_for_each(|l| self.write(l));
        }
        for l in lines {
            self.stages[k].push(l);
            if self.stages[k].len() >= self.size {
                let out = pick(&mut self.stages[k]);
                self.feed(k + 1, out)?;
            }
        }
        Ok(())
    }

    /// 文件到上限：已经写的抽稀一遍（就地改写，写的位置总在读的位置前面，不另占磁盘）
    fn thin(&mut self) -> Result<(), String> {
        if self.strict {
            let (path, mb) = (&self.path, self.cap.unwrap_or(0) >> 20);
            return Err(tr!("{path} 到了 {mb} MB 的上限，仿真停下：--zoom 要用到每一行，不能抽稀。把 --trace 或 --record 写短些，或用 --max-csv 放宽（单位 MB，0 = 不限）", "{path} reached the limit of {mb} MB, simulation stopped: --zoom needs every row, so the file cannot be thinned out. Shorten --trace or --record, or raise --max-csv (in MB, 0 = no limit)"));
        }
        self.f.flush().map_err(|e| self.err(e))?;
        let run = |t: &mut Table| -> std::io::Result<()> {
            let mut r = BufReader::with_capacity(1 << 20, File::open(&t.path)?);
            r.seek(SeekFrom::Start(t.head))?;
            let mut w = BufWriter::new(OpenOptions::new().write(true).open(&t.path)?);
            w.seek(SeekFrom::Start(t.head))?;
            let (mut group, mut lines, mut more) = (vec![], r.lines(), true);
            (t.bytes, t.n.rows) = (t.head, 0);
            while more {
                match lines.next().transpose()? {
                    Some(l) => group.push(l),
                    None => more = false,
                }
                if !more || group.len() >= t.size {
                    for l in pick(&mut group) {
                        writeln!(w, "{l}")?;
                        t.bytes += l.len() as u64 + 1;
                        t.n.rows += 1;
                    }
                }
            }
            let f = w.into_inner().map_err(|e| e.into_error())?;
            f.set_len(t.bytes)?;
            t.f = BufWriter::new(f);
            Ok(())
        };
        run(self).map_err(|e| self.err(e))?;
        self.stages.push(vec![]);
        Ok(())
    }

    pub fn finish(mut self) -> Result<Saved, String> {
        for k in 0..self.stages.len() {
            let mut g = std::mem::take(&mut self.stages[k]);
            // 最后一行总要留
            let tail = if g.is_empty() { None } else { self.last.clone() };
            let mut out = pick(&mut g);
            if let Some(l) = tail.filter(|l| out.last() != Some(l)) {
                out.push(l);
            }
            // 直接交给后面几级；这一级已经空了
            self.feed(k + 1, out)?;
        }
        self.f.flush().map_err(|e| self.err(e))?;
        Ok(self.n)
    }
}

/// 抽稀过的话，给用户的提示
pub fn note(path: &str, n: Saved) -> Option<String> {
    let Saved { rows, all } = n;
    (all > rows).then(|| tr!("{path} 到了大小上限，{all} 行里留了 {rows} 行：尖峰都在，但用它算平均、有效值不准，要这些数请用 --stat。要全部波形加 --max-csv 0（单位 MB，0 = 不限）", "{path} reached its size limit, {rows} of {all} rows were kept: all peaks are there, but averages and RMS values computed from it are not accurate; use --stat for those. For every row add --max-csv 0 (in MB, 0 = no limit)"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make(name: &str, cap: Option<u64>, n: usize) -> (Vec<String>, Saved, u64) {
        let p = std::env::temp_dir().join(format!("ohmseek_table_{name}_{}.csv", std::process::id())).to_string_lossy().into_owned();
        let mut t = Table::create(&p, "t_s,a,b", cap).unwrap();
        for i in 0..n {
            // a 有一个尖峰，b 是锯齿
            t.line(&format!("{i},{},{}", if i == 7777 { 500.0 } else { (i % 10) as f64 }, (i % 1000) as f64 / 8.0)).unwrap();
        }
        let s = t.finish().unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        let len = text.len() as u64;
        let _ = std::fs::remove_file(&p);
        assert_eq!(text.lines().next(), Some("t_s,a,b"));
        (text.lines().skip(1).map(String::from).collect(), s, len)
    }

    /// 抽稀后：大小不超上限，行都是原来的、次序不乱、没有重复，头尾两行和尖峰都在
    #[test]
    fn thinned_keeps_peaks_ends_and_order() {
        let (full, s, _) = make("full", None, 100_000);
        assert_eq!(s, Saved { rows: 100_000, all: 100_000 });
        for cap in [20_000, 70_000, 400_000] {
            let (thin, s, len) = make(&format!("cap{cap}"), Some(cap), 100_000);
            assert!(s.all == 100_000 && s.rows == thin.len() && thin.len() < 100_000);
            assert!(len <= cap + 2000 && len > cap / 8, "{cap} {len}");
            let t: Vec<usize> = thin.iter().map(|l| l.split(',').next().unwrap().parse().unwrap()).collect();
            assert!(t.windows(2).all(|w| w[0] < w[1]), "{cap}");
            assert!(thin.iter().zip(&t).all(|(l, &i)| *l == full[i]));
            assert!(t[0] == 0 && *t.last().unwrap() == 99_999 && t.contains(&7777));
            assert!(note("x", s).is_some());
        }
        assert!(note("x", Saved { rows: 5, all: 5 }).is_none());
    }
}
