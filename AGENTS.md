# Ohmseek for AI agents

这份说明给 AI 看：任何能读文件、能运行命令的 AI 助手，读完就能写网表、跑仿真、读结果。人看的说明在 [README.md](README.md)。

Everything needed to go from a one-sentence request to a simulation result, for any assistant that can read files and run commands. No API, plugin or account is involved: write a text netlist, run one command, read a CSV.

The programs are `ohmseek` (circuits with fixed gate timing), `totem_pfc` (closed loop with control code in C) and `ohmseek_ac` (frequency response and compensator design, see [docs/ac.md](docs/ac.md), in Chinese). In the Windows archive they sit next to this file: run them from this folder, as `.\ohmseek.exe` in PowerShell. Built from source, they are in `target/release/`.

## Workflow

1. Turn the request into a netlist and save it as a new `.cir` file. If the user did not give a value (inductance, dead time, load), choose a reasonable one and tell them what you chose.
2. Run it with `--lang en` (or `zh`), `--out` and `--html`.
3. Check the exit code: 0 is a normal finish, 2 is an error or a steady state that did not converge. The reason is on stderr, with the line number for netlist errors. Do not report numbers from a run that returned 2.
4. Compute the requested numbers from the CSV, compare them with a hand estimate (duty ratio, volt-seconds, power balance), then report them. Give the user the path of the HTML page; it opens in a browser with a double click and shows the schematic and waveforms.

Spell options exactly as written here: an unknown option is ignored, not reported.

## `ohmseek`: a netlist in, waveforms out

```
ohmseek my.cir --pss --record 3 --out my.csv --html my.html --lang en
ohmseek my.cir --tend 2m --from 1.5m --out my.csv --html my.html --lang en
```

| Option | Meaning |
|---|---|
| `--pss` | Solve for the periodic steady state directly, then record. Use it for ripple, device stress and conduction loss |
| `--record K` | Periods to record after `--pss` (default 1) |
| `--warm N` | Transient periods before the steady-state solve (default 20) |
| `--tol`, `--maxit` | Steady-state tolerance (1e-9) and iteration limit (30) |
| `--tend T`, `--from T0` | Without `--pss`: transient from the initial values to T, recorded from T0 on |
| `--out`, `--html` | Output files (default `ohmseek_out.csv`, no page) |

### Netlist example: synchronous buck, 12 V to about 4.8 V

```netlist
* Synchronous buck, 200 kHz, 100 ns dead time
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
.probe Vo = v(vo)
.ic v(c)=4.8
.period 5u
```

### Netlist syntax

One element per line. The first word is the type and the second is the name, so an inductor is `L L1 a b 10u`, not `L1 a b 10u`.

| Line | Element |
|---|---|
| `V name + - value` | DC voltage source; `i(name)` is the current flowing out of the + terminal |
| `V name + - offset amp=325 f=50 ph=0` | Sine source, `ph` in degrees; `amp` is the peak value |
| `R name a b value` | Resistor, not 0 |
| `L name a b value ic=0` | Inductor; `ic` optional |
| `C name a b value ic=0` | Capacitor; `ic` optional and only allowed when one end is grounded |
| `D name anode cathode vf=0.7 ron=10m` | Diode: `vf` in series with `ron` when on, open when off |
| `S name a b gate=G ron=1m vf=0` | Bidirectional switch |
| `M name drain source gate=G ron=10m vf=0.7 rd=5m coss=200p single=0` | MOSFET: channel, body diode (`vf`, `rd`) and fixed `coss`. `single=1` turns the body diode off while the gate is on |
| `K name n1:n2:n3 a1 b1 a2 b2 a3 b3` | Ideal transformer, two nodes per winding, dotted end first. Magnetizing inductance is infinite: add an `L` across a winding, and another in series for leakage |
| `GATE name period=5u on=0 off=2u` | Periodic gate, conducting from `on` to `off`; both within 0 and `period`; `on` > `off` wraps around |
| `GATE name ext` | Gate driven by C control code (only with `totem_pfc`) |
| `.probe name = expr` | Named signal: a sum of `[number*]signal` terms, for example `i(Lr) - i(Lm)`, `v(a,b)`, `0.5*v(c)`. No products of signals |
| `.watch signal ...` | Insert exact samples where these signals cross zero |
| `.ic v(node)=5 i(L1)=2` | Initial values: node voltages and inductor currents only |
| `.period 10u` | Period used by `--pss` (default: that of the first gate) |

- Ground is `0` or `gnd`. Suffixes: `f p n u m k meg g`, any case. `m` is milli and `meg` is 1e6. Do not write units: `10u`, not `10uH`.
- No spaces around `=` in options (`ron=10m`). In `.probe` they are fine.
- Comments start with `*` or `#`, or follow `;` on a line.
- There is no `.subckt`, `.model`, `.param`, `.tran`, or coupled-inductor statement. Work out expressions yourself and write numbers.
- Give both switches of a half bridge a dead time, and give each a body diode (`M`) so the inductor current always has a path. Do not put voltage sources in parallel.

### Reading the results

CSV columns: `t_s`, `kind` (0 step, 1 just before an event, 2 just after it, 3 zero crossing), `ev`, `g(gate)` and `s(switch)` states, then every `v(node)`, every `i(element)` and the `.probe` names. A MOSFET gives `i(Q1.ch)`, `i(Q1.d)` and, when `coss` is set, `i(Q1.coss)`; a transformer winding is `i(T.1)`, `i(T.2)`.

- **Rows are not equally spaced**, and an event has two rows with the same time. Compute averages, RMS and power with a time-weighted (trapezoidal) integral, never with a plain mean of the rows.
- With `--pss`, `t_s` does not start at 0.
- `my.meta.json` is written next to `my.csv`. Check that `pss.converged` is `true`, and look at `stats.inductor_cuts`: above 0 means an inductor current had no path and was forced to zero, usually a mistake in the circuit.

## `totem_pfc`: closed loop with control code in C

The control code is an ordinary C file, compiled and run in the loop with the circuit; the algorithm part can go into a DSP project as is. The bundled example is a 1 kW totem-pole PFC with a voltage loop and a current loop:

```
totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --html pfc.html --lang en
```

| Option | Meaning |
|---|---|
| `--ctl file.c` | Control code to use, compiled on every run. **Always give it.** `--ctl builtin` uses the copy inside the program |
| `--tend T` | Length of the simulation (default 0.4) |
| `--trace T0 T1` | Also record every switching event in this window, to `<out>.trace.csv`. The page then shows this window |
| `--cc path` | C compiler. Otherwise: `OHMSEEK_CC`, the bundled one (full Windows archive; the first run unpacks it, which takes a while), then `gcc` / `cc` on PATH |

`<out>` has one row per control period: `t_s,vac,iL,Vbus`, then the variables in the C table. These rows are equally spaced.

To tune or change the control, copy `examples/totem_pfc.c`, edit the copy, and pass it with `--ctl`.

### What this interface can and cannot do

It drives **one half bridge with one duty cycle**. The netlist must contain `GATE HS ext`, `GATE LS ext` and three probes named `vac`, `iL` and `Vbus`. Every control period the C code gets `in[0..2]` = these three probes and returns `out[0]` = high-side duty (0 to 1) and `out[1]` (1 = both switches off). The duty takes effect one period later. The high-side pulse is centred in the period, the dead time is 100 ns, and sampling is at the start of the period, in the middle of the low-side pulse. All three are fixed.

A buck or boost with one half bridge fits: the probe names are fixed, but you decide what they measure. Phase shift, frequency control (LLC), several duty cycles or more inputs do **not** fit in this version; tell the user so instead of forcing it. Those circuits can still be simulated open loop with `ohmseek`.

The PF and THD line printed for runs of 0.1 s or more assumes a 50 Hz input; ignore it for DC-DC circuits.

### Example: buck, 12 V to 5 V, with a voltage loop and a current loop in C

`buck_c.cir`:

```netlist-ctl
* 12 V to 5 V buck, gates driven by C code
V  Vin  vin 0 12
GATE HS ext
GATE LS ext
M  Q1   vin sw gate=HS ron=10m vf=0.7 rd=5m single=1
M  Q2   sw 0   gate=LS ron=10m vf=0.7 rd=5m single=1
L  L1   sw vo  10u
R  ESR  vo c   10m
C  Co   c 0    100u
R  RL   vo 0   2.5
.probe vac  = v(vin)
.probe iL   = i(L1)
.probe Vbus = v(vo)
```

`buck_c.c`:

```c
#define FS   200000.0f                    /* control = switching frequency, Hz */
#define VREF 5.0f
#define PI_F 3.14159265f
#define KPI  (2.0f * PI_F * 10000.0f * 10e-6f)   /* current loop: 2 pi fc L */
#define KPV  (2.0f * PI_F * 2000.0f * 100e-6f)   /* voltage loop: 2 pi fc C */
#define KIV  (KPV * 2.0f * PI_F * 200.0f / FS)

typedef struct { float integ, iref, duty; } Ctl;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void ctl_step(Ctl *s, float vin, float il, float vo)
{
    float e = VREF - vo;
    s->integ = clampf(s->integ + KIV * e, 0.0f, 10.0f);
    s->iref = clampf(s->integ + KPV * e, 0.0f, 10.0f);
    s->duty = clampf((vo + KPI * (s->iref - il)) / vin, 0.03f, 0.95f);
}

#ifdef OHMSEEK_SIM
#define OHMSEEK_CTL_FOR 1
#include "ohmseek_ctl.h"
static Ctl s;
OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return FS; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { s.integ = s.iref = s.duty = 0.0f; }
OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, double *out)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    out[0] = s.duty;
    out[1] = 0;
}
static const ohmseek_var vars[] = {       /* extra CSV columns and waveforms */
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = 2; return vars; }
#endif
```

```
totem_pfc buck_c.cir --ctl buck_c.c --tend 5m --out buck_c.csv --html buck_c.html --lang en
```

`ohmseek_ctl.h` is supplied by the program; you do not need to copy it. `examples/ohmseek_ctl.h` is there to read.

## Many operating points

A run is one single-threaded process and there is no batch command. Write one netlist (or `.c` file) per operating point and start several processes at once, up to the number of CPU cores, each with its own `--out`:

```python
import subprocess
from concurrent.futures import ThreadPoolExecutor

base = open("my.cir", encoding="utf-8").read()
assert "RL   vo 0   2.5" in base

def run(r):
    name = f"load_{r}"
    with open(name + ".cir", "w", encoding="utf-8") as f:
        f.write(base.replace("RL   vo 0   2.5", f"RL   vo 0   {r}"))
    p = subprocess.run(["./ohmseek", name + ".cir", "--pss", "--out", name + ".csv", "--lang", "en"],
                       capture_output=True, text=True, encoding="utf-8")
    return name, p.returncode, p.stderr[-300:] if p.returncode else ""

with ThreadPoolExecutor(8) as pool:
    for r in pool.map(run, [1.25, 2.5, 5, 10]):
        print(r)
```

Leave the processes at normal priority: on CPUs with performance and efficiency cores, Windows may keep low-priority background processes on the slow cores.

## Limits to tell the user about

- Switches are ideal apart from resistance, forward voltage and a fixed Coss. There is no nonlinear Coss, reverse recovery or core saturation, and switching loss is not calculated. Conduction loss can be computed from the waveforms; do not present it as total efficiency.
- C code runs at its sampling instants with no execution time, interrupts or ADC quantization unless the code models them.
- Simulation does not replace measurement, least of all for safety-critical or high-voltage hardware.
- `--ctl` compiles and runs the C file as a normal program on this computer. Read a control file from someone else before running it.
