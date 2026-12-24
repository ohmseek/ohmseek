# Ohmseek: a fast, scriptable power electronics simulator

[中文](README.md)

Write a text netlist, run one command, get waveforms. Written in Rust with no third-party dependencies.

- **Fast**: line frequency and switching frequency in the same run stay cheap.
- **Accurate**: the solution between two switching events is exact, so accuracy does not depend on a small time step. Diode commutation instants are solved on that exact solution.
- **Ready for AI assistants**: plain-text netlists in, one command to run, CSV and a self-contained HTML page (schematic plus waveforms) out. The bundled [AGENTS.md](AGENTS.md) tells an assistant how to use it, so a one-sentence request is enough to start a simulation.
- **Loop analysis**: small-signal sweeps, loop gain and compensator design are included (`ohmseek_ac`).

Command-line messages and the web page are in English or Chinese. Code comments and the detailed docs are currently in Chinese.

## Quick start

On Windows, download the archive from Releases, unpack it and run in that folder:

```
ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html
```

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

To build from source, install stable [Rust](https://www.rust-lang.org/) and run `cargo build --release`, then `cargo test --release`. The programs are written to `target/release/`. The tests also need a C compiler (gcc or cc), because the PFC example's control code is C.

## Examples

| Example | What it is | Command |
|---|---|---|
| Synchronous buck | 12 V to about 4.8 V, 200 kHz, with dead time | `ohmseek examples/buck_sync.cir --pss --record 3 --out buck.csv --html buck.html` |
| Half-bridge LLC | 400 V to 12 V / 240 W, 100 kHz, diode rectifier | `ohmseek examples/llc_400v12v.cir --pss --record 3 --out llc.csv --html llc.html` |
| Totem-pole PFC | 230 Vac to 400 V / 1 kW, digital dual-loop control | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --html pfc.html` |
| Totem-pole PFC, switching detail | Every switching event in a 100 µs window near the peak | `totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --trace 0.305 0.3051 --out pfc_sw.csv --html pfc_sw.html` |
| Loop analysis | Buck plant and loop gain | see [docs/ac.md](docs/ac.md) |

### Control code in C

The PFC control algorithm is C code: `examples/totem_pfc.c` plus the header `examples/ohmseek_ctl.h`, with comments in both languages. `totem_pfc` compiles and loads it on every run, so after editing this .c file you run the same command again; Ohmseek itself does not need rebuilding:

```
totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --html pfc.html
```

- `--ctl` says which control file to use. Only a file named on the command line is compiled; a netlist cannot name one. With `--ctl builtin`, or without `--ctl`, the copy inside the program is used; if `--ctl` is missing and an edited .c file with the netlist's name sits next to it, the program stops and says so instead of ignoring your changes.
- The interface currently drives one half bridge: three probes in, one duty cycle out. A buck or boost with a single half bridge works too ([AGENTS.md](AGENTS.md) has a buck example). Phase shift, LLC frequency control and several duty cycles are not supported yet; for now those circuits can only be simulated open loop with `ohmseek`.
- The same C control code runs in the simulator and on a DSP: the algorithm part is C99 with 32-bit float only, no malloc, stdio, global time or OS, all state in one struct, and two entry points (init, and one call per control period). You still write the peripheral setup yourself (ADC sampling instant, PWM, dead time, interrupts), and execution time has to be measured on the real chip.
- To see a variable on the page, add one line `OHMSEEK_FLOAT(variable, "name", "unit")` to the table at the end of the file. It becomes a selectable waveform and a CSV column (after the existing columns). The table is only compiled for simulation (`#ifdef OHMSEEK_SIM`) and takes no code on the DSP.
- The Control button on the page shows the exact .c file used in the run, with the value of each marked variable at the selected time, plus the netlist; both are stored in the page, so keep that in mind before sharing it. Click an underlined variable name in the code to add or remove its waveform; click a waveform name to jump to the line that computes it. C variables change only at control instants and are drawn as steps.
- If the code does not compile, the compiler's "file:line: error" messages are shown unchanged and the exit code is non-zero. Warnings are shown but do not stop the run. NaN, infinity or an out-of-range duty cycle from the C code stops the run with an error.

**C compiler**: the full archive bundles w64devkit (gcc), unpacked on first use to `%PUBLIC%\w64devkit-2.11` (about 750 MB, once; the path is ASCII-only because the compiler fails to link from a non-ASCII path). The lite archive has no compiler; install gcc yourself. Search order: `--cc path`, then the `OHMSEEK_CC` environment variable, then the bundled w64devkit, then `gcc` / `cc` on PATH. On Linux and macOS the system `cc` builds a .so (tested automatically on Linux, not yet on macOS).

`totem_pfc` options: `[--tend T] [--trace T0 T1] [--ctl file.c|builtin] [--cc compiler] [--out file.csv] [--html file.html]`. `--trace T0 T1` also records every switching event in that window (gates, inductor current and so on); on the page the C variables line up with the real sampling instants.

**Speed**: the totem-pole PFC example simulates 0.4 s (20 line cycles, 26,000 switching cycles) in about 1.0 to 1.7 s on an i7-12700H laptop, single-threaded; each run also spends about 0.5 s compiling the C control code.

The full netlist syntax and the CSV format are described in [AGENTS.md](AGENTS.md).

## Current limits

- Devices are ideal switches with resistance, forward voltage and a fixed Coss. There is no nonlinear Coss, reverse recovery or core saturation, and switching loss is not computed directly.
- The schematic is view-only; edit the netlist to change the circuit.
- Interfaces may still change between versions.

Simulation does not replace hardware testing, especially for safety-critical and high-voltage designs.

## License

Copyright (C) 2026 宁波锐克尔电子有限公司

The Ohmseek engine (`src/`, `viewer/` and so on) is released under [AGPL-3.0-only](LICENSE). In plain words (the license text prevails):

- Individuals and companies may use Ohmseek for free, including for commercial work. Your circuits, parameters and results remain yours.
- If you modify Ohmseek and distribute it, or let others use your modified version over a network, you must offer the source under AGPL-3.0-only.
- To include Ohmseek in a closed-source product, contact us for a commercial license: <chenkenan@rkdianzi.com>.

The example control code `examples/totem_pfc.c` and the header `examples/ohmseek_ctl.h` are released under the [MIT license](examples/LICENSE-MIT), separately from the engine: you may adapt them and put them in your own product firmware without publishing your firmware source, as long as you keep the copyright and license notice in the file headers.

The w64devkit compiler bundled in the full archive is third-party software distributed under its own licenses; see the `compiler/` folder in that archive.

The Ohmseek name and logo are not covered by the license.

## How it was built

The code and docs were written with AI assistance; people made the design decisions and accepted the results. The test suite checks against analytic solutions, an independently written solver and high-precision reference values.
