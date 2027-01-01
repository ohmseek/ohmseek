# SPDX-License-Identifier: AGPL-3.0-only
# Copyright (C) 2026 宁波锐克尔电子有限公司
"""打 Windows 发行包：先 cargo build --release，再跑这个。

    python -X utf8 package.py 输出目录 [--compiler 目录]

不给 --compiler 是精简包；给了就把那个目录原样放成 compiler/，是完整包。
包里的 MANIFEST.sha256 有两个用处：程序看到它才认为自己是发行包（才提示新版、才能 update）；
update 用它判断哪些文件用户改过。编译器不写进清单：update 只下精简包，不碰编译器。
换编译器版本时 update 换不了它，要在发行说明里写明请用户重新下完整包。
"""
import hashlib
import re
import subprocess
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROGRAMS = ["ohmseek", "ohmseek_ac", "totem_pfc"]
DOCS = ["README.md", "README.en.md", "AGENTS.md", "LICENSE", "docs/ac.md", "docs/privacy.md", "docs/spice.md", "examples"]


def package(out: Path, compiler: Path | None = None, release: Path = HERE / "target/release") -> Path:
    v = re.search(r'^version = "(.+)"', (HERE / "Cargo.toml").read_text("utf-8"), re.M)[1]
    name = f"ohmseek-{v}-windows-x64" + ("" if compiler else "-lite")
    listed = subprocess.run(["git", "-c", "core.quotepath=off", "ls-files", "--", *DOCS], cwd=HERE, check=True, capture_output=True, encoding="utf-8").stdout.split("\n")
    files = {f"{p}.exe": release / f"{p}.exe" for p in PROGRAMS} | {f: HERE / f for f in listed if f}
    missing = [d for d in DOCS if not any(f == d or f.startswith(d + "/") for f in files)]
    if missing:
        raise SystemExit(f"这些没有进 git：{missing}")
    manifest = "".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {f}\n" for f, p in sorted(files.items()))
    z = out / f"{name}.zip"
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as o:
        for f, p in files.items():
            o.write(p, f"{name}/{f}")
        o.writestr(f"{name}/MANIFEST.sha256", manifest)
        for p in sorted(compiler.rglob("*")) if compiler else []:
            if p.is_file():
                o.write(p, f"{name}/compiler/{p.relative_to(compiler).as_posix()}")
    print(f"{hashlib.sha256(z.read_bytes()).hexdigest()}  {z.name}")
    return z


if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) not in (1, 3) or (len(a) == 3 and a[1] != "--compiler"):
        raise SystemExit(__doc__)
    package(Path(a[0]), Path(a[2]) if len(a) == 3 else None)
