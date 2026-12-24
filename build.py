# SPDX-License-Identifier: AGPL-3.0-only
# Copyright (C) 2026 宁波锐克尔电子有限公司
"""Windows 编译入口：用 GNU 版 Rust 工具链，调用时去掉 PATH 里的旧 MinGW（老 gcc 缺 libsynchronization）。

    python -X utf8 build.py [test|build|run <bin> -- args...]

没有 VS 链接器（link.exe）的机器上 MSVC 版 Rust 链接不了，所以这里固定用 stable-x86_64-pc-windows-gnu
+ `-C link-self-contained=yes`。系统 PATH 不改，只改本次子进程的环境。有 MSVC 的机器直接 cargo 即可。

测试还要一个 C 编译器（PFC 例子的控制代码是 C）：先看环境变量 OHMSEEK_CC，没有就用
%PUBLIC%\\w64devkit-2.11 里解压过的 w64devkit，再没有就靠 PATH 里的 gcc / cc。
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOLCHAIN = "+stable-x86_64-pc-windows-gnu"


def env() -> dict:
    e = dict(os.environ)
    e["PATH"] = os.pathsep.join(p for p in e["PATH"].split(os.pathsep) if "mingw" not in p.lower())
    e["RUSTFLAGS"] = (e.get("RUSTFLAGS", "") + " -C link-self-contained=yes").strip()
    # 测试要编 C 控制代码：没指定编译器时，用解压过的 w64devkit（完整版第一次运行时解压到这里）
    devkit = Path(e.get("PUBLIC", r"C:\Users\Public")) / "w64devkit-2.11" / "w64devkit" / "bin" / "gcc.exe"
    if not e.get("OHMSEEK_CC") and devkit.is_file():
        e["OHMSEEK_CC"] = str(devkit)
    return e


def main() -> int:
    a = sys.argv[1:] or ["build"]
    cmd = a[0]
    if cmd == "test":
        args = ["cargo", TOOLCHAIN, "test", "--release"]
    elif cmd == "build":
        args = ["cargo", TOOLCHAIN, "build", "--release"]
    elif cmd == "run":
        args = ["cargo", TOOLCHAIN, "run", "--release", "--bin", a[1], *a[2:]]
    else:
        raise SystemExit(f"unknown command {cmd}")
    return subprocess.run(args, cwd=HERE, env=env()).returncode


if __name__ == "__main__":
    sys.exit(main())
