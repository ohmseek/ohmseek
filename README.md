# Ohmseek：让 AI 动手的电力电子仿真器

[English](README.en.md)

**仿真软件大多是给人坐在屏幕前点的；Ohmseek 是让 AI 动手的，仿真里跑的控制代码，就是要放进芯片的那份 C。**

写一个文本网表，一条命令出波形。用 Rust 写，不依赖第三方库。

## 为什么还要做一个仿真软件

很多仿真软件也能接 C 代码，但那是给人在界面里用的：代码一段段贴进去，改一处要点好几下。我们自己这么用过，不顺手，交给 AI 更难。

Ohmseek 从一开始就换了个做法：

- 电路是一个文本文件，控制算法是一个普通的 `.c` 文件，运行是一条命令，结果是 CSV 和网页。人能改，AI 也能改，改完用同一条命令再跑；
- 同一份 C 控制算法，仿真里跑的和放进 DSP 的是同一个文件，不用在仿真里另搭一遍。外设配置要自己写，执行时间要在真芯片上量；
- 一个工况一个进程，没有授权数量限制，可以同时跑很多个；
- 内核开源。AI 说「算好了」，你可以查它是怎么算的，也可以自己复算。

## 特点

- **快**：开关频率和工频放在一起仿也不慢。自带的图腾柱 PFC 双闭环例子（65 kHz，仿真 0.4 s）用时见下文。
- **准**：两次开关动作之间用精确解，不靠缩小步长换精度；二极管换流时刻在精确解上求根。
- **AI 直接能用**：网表是纯文本，运行是一条命令，结果是 CSV 和一个双击就能看的网页（电路图 + 波形）。随包的 [AGENTS.md](AGENTS.md) 是写给 AI 的说明，对它说一句话就能跑仿真。
- **能看单次开关**：网表里引用厂家的 SPICE 模型，`--zoom` 把一次开通、关断放大重算，给出波形和能量，见 [docs/spice.md](docs/spice.md)。
- **能测环路**：自带小信号扫频、环路增益和补偿器设计（`ohmseek_ac`）。

## 三分钟上手

**Windows 直接用**：到发行版页面（[GitHub](https://github.com/ohmseek/ohmseek/releases)，国内用 [Gitee](https://gitee.com/ohmseek/ohmseek/releases) 快一些）下载 `ohmseek-版本号-windows-x64.zip`，解压后进到有 `ohmseek.exe` 的那个目录，打开终端：

```
.\ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html
```

- 仓库首页「Download ZIP」或 `git clone` 得到的是源码，里面没有 `ohmseek.exe`，要到发行版页面下载，或者按下文自己编译；
- 在 PowerShell 里（Windows 11 的终端默认就是它）前面的 `.\` 不能省，否则会报「无法将 ohmseek 项识别为 cmdlet」。下文的 `ohmseek`、`totem_pfc`、`ohmseek_ac` 都一样，前面加 `.\`。

双击 `buck.html`，上面是仿真的电路图，下面是波形：

- 单击波形定时刻，电路图里红色的管子正在导通，旁边是此刻的电流；
- 横着拖放大时间，竖着拖放大幅值，双击恢复；
- 把信号从列表或电路图拖进波形区，可以叠在一起或单独一条；
- 「A/B 测量」拖两条线，读时间差和数值差；
- 「控制算法」显示这次仿真用的控制代码和网表，点波形上某一刻，代码行尾就显示各变量当时的值（会一起存进网页，发给别人前留意）；
- 工具栏最右边的按钮切换中英文，默认跟浏览器走。

### 让 AI 来跑

用任何能读文件、能运行命令的 AI 助手打开解压后的目录，把下面这段话改成你的电路发给它：

```
先读这个目录里的 AGENTS.md，然后用 Ohmseek 仿真一个同步 Buck：24 V 转 5 V、3 A，开关频率 300 kHz。
告诉我电感电流纹波和输出电压纹波，并给我波形网页的位置。我没说的参数你来选，选了什么要告诉我。
```

AI 写的网表和算出的数也要核对：网页里的电路图是按实际仿真的网表画的，先看图对不对。

**自己编译**：装 [Rust](https://www.rust-lang.org/)（stable），然后

```
cargo build --release
cargo test --release
```

程序在 `target/release/`。Windows 上没装 Visual Studio 链接器时，用 `python build.py build`（需要 `stable-x86_64-pc-windows-gnu` 工具链）。跑测试还要一个 C 编译器（gcc 或 cc，见下文「控制算法用 C 写」），例子的控制代码是 C。

## 例子

| 例子 | 内容 | 命令 |
|---|---|---|
| 同步 Buck | 12 V → 约 4.8 V，200 kHz，带死区 | `ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html` |
| 半桥 LLC | 400 V → 12 V / 240 W，100 kHz，二极管整流 | `ohmseek examples/llc_400v12v.cir --pss --record 3 --out llc.csv --html llc.html` |
| LLC 闭环 | 400 V → 12 V，C 代码调频稳压：软起动，12 ms 时负载从 10 A 跳到 20 A | `ohmseek examples/llc_closed.cir --ctl examples/llc_closed.c --tend 20m --out llc_c.csv --html llc_c.html` |
| 图腾柱 PFC | 230 Vac → 400 V / 1 kW，数字双闭环 | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --html pfc.html` |
| 图腾柱 PFC 的开关细节 | 同上，看峰值附近 100 µs 里每次开关动作 | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --trace 0.305 0.3051 --out pfc_sw.csv --html pfc_sw.html` |
| 单次开关损耗 | 400 V → 200 V / 2 kW 硬开关 Buck，用器件模型重算每次开通、关断 | `ohmseek examples/dcdc/buck_switching_loss.cir --pss --record 3 --zoom --out buck_switching_loss.csv --html buck_switching_loss.html` |
| 环路扫频 | 同步 Buck 的开环传函和环路增益 | 见 [docs/ac.md](docs/ac.md) |

另外还有 87 个常见电路，分直流变换、PFC、整流、逆变和模拟电路五类，六成是 C 代码闭环控制，都和手算公式核对过：见 [examples/README.md](examples/README.md)。

### 控制算法用 C 写

网表里把门极写成 `GATE 名字 ext`，再用 `--ctl` 给一份 C 代码，就由它来发波。每次运行都现编现载，改完 .c 用同一条命令重跑就生效，不用重新编译 Ohmseek：

```
ohmseek examples/llc_closed.cir --ctl examples/llc_closed.c --tend 20m --out llc_c.csv --html llc_c.html
```

- 只编译命令行上明确给出的文件，网表里不能指定；
- C 代码自己写明读哪些信号、驱动哪些门极，每次算出开关频率和每个门极的开通、关断时刻。调频（LLC）、调占空比（Buck、Boost）、移相全桥、交错并联都能写；接口说明和一个 Buck 双环例子见 [AGENTS.md](AGENTS.md)；
- 新值在下一个 PWM 周期开始时一起生效，和芯片里的影子寄存器一样。一次仿真里所有门极共用一个频率；
- 周期中间的动作用比较器做：盯着一个信号，一越过门槛就关管子、换管子，或立刻开始下一个周期，动作时刻是精确求出来的。峰值电流（带斜坡补偿）、滞环、恒定导通时间、临界导通都能写，写法见 [AGENTS.md](AGENTS.md)；
- 图腾柱 PFC 例子有自己的程序 `totem_pfc`，它的 C 代码用的是只适合这个电路的第 1 版接口。用它时 `--ctl builtin` 或不写 `--ctl`，用的是编在程序里的那份控制代码；网表旁边的同名 .c 改过却没写 `--ctl`，会停下来提示；
- 同一份 C 控制代码，仿真和 DSP 共用：算法部分是 C99、只用 32 位 float，不用 malloc、stdio、全局时间和操作系统，状态都在一个结构体里，入口只有初始化和每个控制周期调一次的计算。外设配置（ADC 采样时刻、PWM、死区、中断）要自己写，执行时间要在真芯片上量；
- 想在网页上看的变量，在文件末尾的登记表里加一行 `OHMSEEK_FLOAT(变量, "名字", "单位")`，就多一条可选波形和一列 CSV（排在原有列后面）。登记表只在仿真编译时生效（`#ifdef OHMSEEK_SIM`），DSP 上不占代码；
- 网页「控制算法」面板显示这次真正用的那份 .c；点代码里带下划线的变量名，把它加进或去掉波形；点波形名字，跳到算出它的那一行。C 变量只在控制时刻更新，画成阶梯；
- 编译不过时原样给出编译器的「文件:行号: 错误」，退出码非 0；警告照常显示，不拦。C 代码算出 NaN、无穷，或越界的频率、占空比，会直接报错停下。

**C 编译器**：完整版压缩包里带了 w64devkit（gcc），第一次运行时解压到 `%PUBLIC%\w64devkit-2.11`（约 750 MB，只解压一次；这个目录用纯英文路径，是因为编译器放在中文路径下链接会失败）。精简版不带，要自己装 gcc。查找顺序：`--cc 路径` → 环境变量 `OHMSEEK_CC` → 随包的 w64devkit → PATH 里的 `gcc` / `cc`。Linux、macOS 用系统的 `cc` 编成 .so（Linux 上每次更新都跑自动测试，macOS 还没有实测）。

**速度**：图腾柱 PFC 例子仿真 0.4 s（20 个工频周期、26000 个开关周期），在 i7-12700H 笔记本上仿真用时约 1.0~1.7 s，单线程；每次运行另有约 0.5 s 用来编译 C 控制代码。

## 网表长什么样

```
V  Vin  vin 0 12
GATE HS period=5u on=0.05u off=2.05u
GATE LS period=5u on=2.15u off=4.95u
M  Q1   vin sw gate=HS ron=10m vf=0.7 rd=5m coss=500p
M  Q2   sw 0   gate=LS ron=10m vf=0.7 rd=5m coss=500p
L  L1   sw vo  10u
R  ESR  vo c   10m
C  Co   c 0    100u
R  RL   vo 0   2.5
.probe iL = i(L1)
.period 5u
```

元件有 `V`（直流 / 交流源）、`R`、`C`、`L`（可带饱和曲线）、`D`（二极管）、`S`（开关）、`T`（晶闸管）、`M`（MOSFET：沟道 + 体二极管 + Coss，Coss 可随电压变化；也可以引用厂家 SPICE 模型）、`K`（理想多绕组变压器）、`E` / `G`（受控电压源 / 电流源，可限幅，能当运放）、`W`（无损传输线：特征阻抗加延时）、`GATE`（周期门极，或 `ext` 由控制器驱动）。数值后缀 `f p n u m k meg g`。完整语法见 [AGENTS.md](AGENTS.md)，写错会报行号和原因。

## 电路图从哪来

图由 Ohmseek 解析后的网表生成，不是另画的一张图，所以看到的就是实际仿真的电路。元件摆在哪、线怎么走，写在网表旁边的同名 `.layout` 文件里（纯文本，格式见源码 `src/layout.rs`）。没有这个文件也能看，元件会自动排开，用节点名表示连接。布局和网表对不上时以网表为准：对不上的线不画，并在图上提示。

## 命令行

```
ohmseek <网表> [--pss] [--warm N] [--record K] [--tend T] [--from T0] [--hmax H]
             [--out 文件.csv] [--html 文件.html] [--tol 1e-9] [--maxit 30] [--lang zh|en]
ohmseek <网表> --ctl 控制.c --tend T [--trace T0 T1] [--cc 编译器] [--out 文件.csv] [--html 文件.html]
```

- `--pss`：直接求周期稳态，再记录 K 个周期，不用等它慢慢跑稳；
- 不带 `--pss`：从初值瞬态跑到 `--tend`，只记录 `--from` 之后的部分；
- `--ctl`：由 C 控制代码发波，见上文「控制算法用 C 写」。CSV 每次控制计算一行；
- `--trace T0 T1`：另记一段时间里每次开关动作的高分辨率波形（门极、电感电流等），网页上 C 变量对齐到真实的采样时刻；
- `--keep "iL Vo"`：逐次开关动作的波形只记这几个信号（名字同 CSV 表头），别的不算也不存，长仿真和大电路的文件会小很多；仿真结果不变；
- `--zoom [管子]`：用厂家 SPICE 模型重算最后一次开通和关断，给出波形和能量，见 [docs/spice.md](docs/spice.md)；`ohmseek model 文件` 列出模型、算出导通电阻和 Coss；
- `--stat "iL Vo"`：直接给出这几个信号的最大、最小、平均、有效值，后面可以再写一段时间，例如 `--stat "iL" 1m 2m`；只要这些数就再加 `--no-csv`，不写波形文件；
- `ohmseek batch 清单.txt --out 结果.csv`：批量跑，清单一行一个工况，写 `ohmseek` 后面的参数；按剩余内存和核数自动定同时跑几个，`--stat` 的结果合成一张表；
- 一个波形文件最大 200 MB，到了就自动抽稀、尖峰都保留，并提示一句；`--max-csv` 改上限（单位 MB，0 = 不限）；
- 波形边算边写进 CSV，不占内存；CSV 超过 500 MB 就不做网页；
- 电脑内存紧张时，几个仿真自动排队，先开的先跑；内存是仿真自己占满的，或者硬盘快满了，就报错停下，已经算出的波形留在 CSV 里。想限制 Ohmseek 用多少内存，设环境变量 `OHMSEEK_MAX_MEM`（单位 MB）；想给别的程序多留些内存，设 `OHMSEEK_KEEP_FREE`（单位 MB）；
- 除了 CSV，还会写一个 `.meta.json`，里面有事件数、用时和收敛情况。没收敛时退出码是 2，不会当成正常结果；
- 提示默认跟系统语言走，`--lang en` 或环境变量 `OHMSEEK_LANG=en` 换成英文。

PFC 例子另有一个程序：

```
totem_pfc <网表> [--tend T] [--trace T0 T1] [--ctl 控制.c|builtin] [--cc 编译器] [--out 文件.csv] [--html 文件.html]
```

## 遇到问题、更新版本

```
.\ohmseek report      把上一次出错的情况发给开发者，不用注册
.\ohmseek update      更新到最新版
```

- `report` 先列出要发的内容，您按回车才发。网表和 C 代码默认不附；想知道修好没有，可以留个微信或邮箱。结果不对但没报错，用 `.\ohmseek report --say "哪里不对" --attach 网表.cir`。不想联网就加 `--text`，生成一段文字自己粘到微信群；
- `update` 只下约 3 MB 的程序和例子，不重下编译器。您改过的例子和自己的网表都不动；旧文件留一份，`.\ohmseek update --rollback` 退回；
- Windows 发行包每天联网查一次有没有新版本，只提示，不自动更新，不发送您的电路和代码。用 `.\ohmseek update --off` 关掉。0.4.3 和更早的版本没有这个功能，要手动下载一次新版；
- 联网时发什么、不发什么，见 [docs/privacy.md](docs/privacy.md)。

## 为什么快

两次开关动作之间，电路是线性的，状态有精确解 `x(t+h) = e^{A h} x(t)`，可以一步走到下一个事件。PWM 边沿时刻是已知的，直接排队；只有二极管导通和关断需要求根。开关组合的数量有限，每种组合的矩阵只算一次。时间用整数刻度，长时间仿真不累积误差。

## 现在做不到的

- 整机仿真里器件是理想开关加电阻、压降和 Coss，没有反向恢复和磁芯损耗；开关损耗要用 `--zoom` 加厂家模型，只算放大的那几次开关；
- 不能在图上编辑电路，改电路要改网表；自动排的图不好看，要好看得写 `.layout`；
- 接口还会变，升级前请看版本说明。

结果不能代替实物测试，尤其是涉及安全和高压的设计。

## 许可证

Copyright (C) 2026 宁波锐克尔电子有限公司

Ohmseek 引擎（`src/`、`viewer/` 等）按 [AGPL-3.0-only](LICENSE) 发布。大白话（以许可证原文为准）：

- 个人和公司都可以免费用，包括商业项目；你的电路、参数和仿真结果归你，不用公开；
- 改了 Ohmseek 再发给别人，或者改了以后放到网上给人用，要按 AGPL-3.0-only 提供源码；
- 想集成进闭源产品，请联系我们购买商业授权：<chenkenan@rkdianzi.com>。

例子控制代码 `examples/totem_pfc.c`、`examples/llc_closed.c` 和头文件 `examples/ohmseek_ctl.h` 按 [MIT](examples/LICENSE-MIT) 发布，和引擎的许可证分开：可以照着改、放进你自己的产品固件，不用公开你的固件源码，保留文件头的版权和许可声明即可。

完整版压缩包里随附的 w64devkit 编译器是第三方软件，按它自己的许可证分发，见压缩包里的 `compiler/` 目录。

「Ohmseek」名称和标识不在许可范围内。

## 关于开发方式

Ohmseek 的代码和文档在 AI 协助下完成，设计取舍和验收由人负责。正确性靠测试说话：解析解、独立实现的求解器和高精度计算的参照值都在测试里，`cargo test --release` 可以自己跑一遍。

发现结果不对，欢迎提 Issue，附上网表和你认为正确的结果。
