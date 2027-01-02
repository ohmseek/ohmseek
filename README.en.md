# Ohmseek: a power electronics simulator your AI assistant can drive

[中文](README.md)

**Most simulators are made for a person clicking at a screen. Ohmseek is made for an AI assistant to operate, and the control code it runs is the same C that goes into your chip.**

Write a text netlist, run one command, get waveforms. Written in Rust with no third-party dependencies.

## Why another simulator

Many simulators can run C code, but through an interface made for people: you paste code into dialogs, and every change takes several clicks. We have worked that way ourselves; it was awkward, and harder still to hand to an AI assistant.

Ohmseek starts from a different place:

- The circuit is a text file, the control algorithm is an ordinary `.c` file, running it is one command, and the results are a CSV and a web page. A person or an assistant can edit either file and run the same command again.
- The control algorithm you simulate and the one you put on the DSP are the same file; there is no second version to build in the simulator. You still write the peripheral setup, and execution time has to be measured on the real chip.
- One process per operating point and no license count, so you can run many at once.
- The engine is open source. When an assistant says the numbers are done, you can check how they were computed and compute them again.

## Features

- **Fast**: line frequency and switching frequency in the same run stay cheap.
- **Accurate**: the solution between two switching events is exact, so accuracy does not depend on a small time step. Diode commutation instants are solved on that exact solution.
- **Ready for AI assistants**: plain-text netlists in, one command to run, CSV and a self-contained HTML page (schematic plus waveforms) out. The bundled [AGENTS.md](AGENTS.md) tells an assistant how to use it, so a one-sentence request is enough to start a simulation.
- **Single switching events**: name a vendor SPICE model in the netlist, and `--zoom` recomputes a turn-on or turn-off in detail and gives its waveforms and energy.
- **Loop analysis**: small-signal sweeps, loop gain and compensator design are included (`ohmseek_ac`).

Command-line messages and the web page are in English or Chinese. Code comments and the detailed docs are currently in Chinese.

## Quick start

On Windows, download `ohmseek-<version>-windows-x64.zip` from the releases page ([GitHub](https://github.com/ohmseek/ohmseek/releases) or [Gitee](https://gitee.com/ohmseek/ohmseek/releases)), unpack it, open a terminal in the folder that contains `ohmseek.exe` and run:

```
.\ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html
```

- "Download ZIP" on the repository page and `git clone` give you the source code, which has no `ohmseek.exe`. Use the releases page, or build it yourself as described below.
- PowerShell, the default terminal on Windows 11, needs the leading `.\`. The same goes for every `ohmseek`, `totem_pfc` and `ohmseek_ac` command below.

Open `buck.html` in a browser. The schematic is on top and the waveforms are below. Click a waveform to set the time; conducting devices turn red. Drag sideways to zoom in time, drag vertically to zoom in amplitude, and drag signals from the list or the schematic onto the plot.

The page follows your browser language; the button on the right end of the toolbar switches it. Command-line messages follow the system language; use `--lang en` or set `OHMSEEK_LANG=en` to choose.

The schematic is generated from the parsed netlist, so it shows the circuit that was simulated. Placement and wire routes come from an optional `.layout` file next to the netlist; wires that disagree with the netlist are dropped and reported.

### Let your AI assistant run it

Open the unpacked folder with any assistant that can read files and run commands, and send it something like this:

```
Read AGENTS.md in this folder, then use Ohmseek to simulate a synchronous buck: 24 V to 5 V at 3 A, 300 kHz.
Tell me the inductor current ripple and the output voltage ripple, and where the waveform page is.
Choose the values I did not give, and tell me what you chose.
```

Check what the assistant did: the schematic on the page is drawn from the netlist that was simulated, so look at it first.

To build from source, install stable [Rust](https://www.rust-lang.org/) and run `cargo build --release`, then `cargo test --release`. The programs are written to `target/release/`. The tests also need a C compiler (gcc or cc), because the control code in the examples is C.

## Examples

| Example | What it is | Command |
|---|---|---|
| Synchronous buck | 12 V to about 4.8 V, 200 kHz, with dead time | `ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html` |
| Half-bridge LLC | 400 V to 12 V / 240 W, 100 kHz, diode rectifier | `ohmseek examples/llc_400v12v.cir --pss --record 3 --out llc.csv --html llc.html` |
| Closed-loop LLC | 400 V to 12 V, C code regulates by frequency: soft start, then a 10 A to 20 A load step at 12 ms | `ohmseek examples/llc_closed.cir --ctl examples/llc_closed.c --tend 20m --out llc_c.csv --html llc_c.html` |
| Totem-pole PFC | 230 Vac to 400 V / 1 kW, digital dual-loop control | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --html pfc.html` |
| Totem-pole PFC, switching detail | Every switching event in a 100 µs window near the peak | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --trace 0.305 0.3051 --out pfc_sw.csv --html pfc_sw.html` |
| Energy of one switching event | Hard-switched buck, 400 V to 200 V / 2 kW; each turn-on and turn-off recomputed with device models | `ohmseek examples/dcdc/buck_switching_loss.cir --pss --record 3 --zoom --out buck_switching_loss.csv --html buck_switching_loss.html` |
| Loop analysis | Buck plant and loop gain | see [docs/ac.md](docs/ac.md) |

Another 87 common circuits cover dc-dc converters, PFC, rectifiers, inverters and analog circuits. Three in five are closed-loop with C control code, and all are checked against hand formulas: see [examples/README.md](examples/README.md).

### Control code in C

Declare a gate as `GATE name ext` in the netlist, give a C file with `--ctl`, and that code drives the gate. It is compiled and loaded on every run, so after editing the .c file you run the same command again; Ohmseek itself does not need rebuilding:

```
ohmseek examples/llc_closed.cir --ctl examples/llc_closed.c --tend 20m --out llc_c.csv --html llc_c.html
```

- Only a file named on the command line is compiled; a netlist cannot name one.
- The C code names the signals it reads and the gates it drives, and sets the switching frequency and the on and off instants of every gate. That covers frequency control (LLC), duty control (buck, boost), phase-shifted full bridges and interleaved phases. [AGENTS.md](AGENTS.md) describes the interface and has a dual-loop buck example.
- New values take effect together at the start of the next PWM period, like the shadow registers in a chip. All gates in a run share one frequency.
- Actions inside a period are done by comparators: each watches one signal and, at the exact instant it crosses the threshold, turns a switch off, hands over to the other switch, or starts the next period. That covers peak-current (with slope compensation), hysteretic, constant on-time and critical-conduction control; see [AGENTS.md](AGENTS.md).
- The totem-pole PFC example has its own program, `totem_pfc`; its C code uses version 1 of the interface, which fits that circuit only. There, `--ctl builtin` or no `--ctl` uses the copy inside the program; if `--ctl` is missing and an edited .c file with the netlist's name sits next to it, the program stops and says so.
- The same C control code runs in the simulator and on a DSP: the algorithm part is C99 with 32-bit float only, no malloc, stdio, global time or OS, all state in one struct, and two entry points (init, and one call per control period). You still write the peripheral setup yourself (ADC sampling instant, PWM, dead time, interrupts), and execution time has to be measured on the real chip.
- To see a variable on the page, add one line `OHMSEEK_FLOAT(variable, "name", "unit")` to the table at the end of the file. It becomes a selectable waveform and a CSV column (after the existing columns). The table is only compiled for simulation (`#ifdef OHMSEEK_SIM`) and takes no code on the DSP.
- The Control button on the page shows the exact .c file used in the run, with the value of each marked variable at the selected time, plus the netlist; both are stored in the page, so keep that in mind before sharing it. Click an underlined variable name in the code to add or remove its waveform; click a waveform name to jump to the line that computes it. C variables change only at control instants and are drawn as steps.
- If the code does not compile, the compiler's "file:line: error" messages are shown unchanged and the exit code is non-zero. Warnings are shown but do not stop the run. NaN, infinity or an out-of-range frequency or duty cycle from the C code stops the run with an error.

**C compiler**: the full archive bundles w64devkit (gcc), unpacked on first use to `%PUBLIC%\w64devkit-2.11` (about 750 MB, once; the path is ASCII-only because the compiler fails to link from a non-ASCII path). The lite archive has no compiler; install gcc yourself. Search order: `--cc path`, then the `OHMSEEK_CC` environment variable, then the bundled w64devkit, then `gcc` / `cc` on PATH. On Linux and macOS the system `cc` builds a .so (tested automatically on Linux, not yet on macOS).

Options: `ohmseek <netlist> --ctl file.c --tend T [--trace T0 T1] [--cc compiler] [--out file.csv] [--html file.html]`; `totem_pfc` takes the same ones, plus `--ctl builtin`. `--trace T0 T1` also records every switching event in that window (gates, inductor current and so on); on the page the C variables line up with the real sampling instants. `--keep "iL Vo"` records only the named signals (written as in the CSV header) in the event-by-event waveforms, with or without `--ctl`; the results do not change and long runs give much smaller files. Waveforms go to the CSV file while the simulation runs, not into memory; above 500 MB of CSV no page is made. `--stat "iL Vo"` gives the minimum, maximum, mean and RMS values directly, optionally for a time window (`--stat "iL" 1m 2m`); add `--no-csv` if you need no waveform file. `ohmseek batch list.txt --out results.csv` runs a list of cases, one per line written as the arguments of `ohmseek`, as many at once as free memory and cores allow, and collects the `--stat` results in one table. A waveform file that reaches 200 MB is thinned out with all peaks kept, and a note says so; `--max-csv` changes the limit (in MB, 0 = none). When the computer runs low on memory, simulations take turns, first started first; if the simulations themselves use up the memory, or the disk is almost full, a run stops with an error and the waveforms computed so far stay in the CSV. To limit the memory Ohmseek may use, set the environment variable `OHMSEEK_MAX_MEM` (in MB); to keep more memory free for other programs, set `OHMSEEK_KEEP_FREE` (in MB).

**Speed**: the totem-pole PFC example simulates 0.4 s (20 line cycles, 26,000 switching cycles) in about 1.0 to 1.7 s on an i7-12700H laptop, single-threaded; each run also spends about 0.5 s compiling the C control code.

The full netlist syntax and the CSV format are described in [AGENTS.md](AGENTS.md).

## Problems and updates

```
.\ohmseek report      send the last error to the developers; no account needed
.\ohmseek update      update to the latest version
```

- `report` first shows what would be sent, and sends it only after you press Enter. The netlist and C code are not attached unless you say so. Leave an email address if you want to hear back. If a result looks wrong but there was no error, use `.\ohmseek report --say "what is wrong" --attach my.cir`. With `--text` it prints a text for you to send yourself, without using the network.
- `update` downloads only the programs and examples, about 3 MB, not the compiler. Examples you changed and your own netlists are left alone. The old files are kept, and `.\ohmseek update --rollback` restores them.
- The Windows package looks for a new version once a day. It only tells you about it, and does not send your circuits or code. Turn it off with `.\ohmseek update --off`. Versions up to 0.4.3 do not have this feature, so download the new version by hand once.
- [docs/privacy.md](docs/privacy.md) lists what is sent and what is not.

## Current limits

- In the converter simulation, devices are ideal switches with resistance, forward voltage and Coss, without reverse recovery or core loss. Switching loss needs `--zoom` and a vendor model, and covers only the events that are recomputed.
- The schematic is view-only; edit the netlist to change the circuit.
- Interfaces may still change between versions.

Simulation does not replace hardware testing, especially for safety-critical and high-voltage designs.

## License

Copyright (C) 2026 宁波锐克尔电子有限公司

The Ohmseek engine (`src/`, `viewer/` and so on) is released under [AGPL-3.0-only](LICENSE). In plain words (the license text prevails):

- Individuals and companies may use Ohmseek for free, including for commercial work. Your circuits, parameters and results remain yours.
- If you modify Ohmseek and distribute it, or let others use your modified version over a network, you must offer the source under AGPL-3.0-only.
- To include Ohmseek in a closed-source product, contact us for a commercial license: <chenkenan@rkdianzi.com>.

The example control code (`examples/totem_pfc.c`, `examples/llc_closed.c`) and the header `examples/ohmseek_ctl.h` are released under the [MIT license](examples/LICENSE-MIT), separately from the engine: you may adapt them and put them in your own product firmware without publishing your firmware source, as long as you keep the copyright and license notice in the file headers.

The w64devkit compiler bundled in the full archive is third-party software distributed under its own licenses; see the `compiler/` folder in that archive.

The Ohmseek name and logo are not covered by the license.

## How it was built

The code and docs were written with AI assistance; people made the design decisions and accepted the results. The test suite checks against analytic solutions, an independently written solver and high-precision reference values.
