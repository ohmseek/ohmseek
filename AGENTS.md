# Ohmseek for AI agents

这份说明给 AI 看：任何能读文件、能运行命令的 AI 助手，读完就能写网表、跑仿真、读结果。人看的说明在 [README.md](README.md)。

Everything needed to go from a one-sentence request to a simulation result, for any assistant that can read files and run commands. No API, plugin or account is involved: write a text netlist, run one command, read a CSV.

The programs are `ohmseek` (any circuit, open loop or with control code in C), `totem_pfc` (the totem-pole PFC example) and `ohmseek_ac` (frequency response and compensator design, see [docs/ac.md](docs/ac.md), in Chinese). In the Windows archive they sit next to this file: run them from this folder, as `.\ohmseek.exe` in PowerShell. Built from source, they are in `target/release/`.

## Workflow

1. Turn the request into a netlist and save it as a new `.cir` file. If the user did not give a value (inductance, dead time, load), choose a reasonable one and tell them what you chose.
2. Run it with `--lang en` (or `zh`) and `--out`. Do not add `--html` unless the user asks to see the waveforms: the page is for people, holds a second copy of the CSV, and fills the disk when you run many cases.
3. Check the exit code: 0 is a normal finish, 2 is an error or a steady state that did not converge. The reason is on stderr, with the line number for netlist errors. Do not report numbers from a run that returned 2.
4. Take peak, mean and RMS values from `--stat`, which needs no waveform file, and anything else from the CSV. Compare the numbers with a hand estimate (duty ratio, volt-seconds, power balance), then report them. If the user wants to see the waveforms, run that one case again with `--html my.html` and give them the path; the page opens in a browser with a double click and shows the schematic and waveforms.

Spell options exactly as written here: an unknown option is ignored, not reported.

## `ohmseek`: a netlist in, waveforms out

```
ohmseek my.cir --pss --record 3 --out my.csv --lang en
ohmseek my.cir --tend 2m --from 1.5m --out my.csv --lang en
```

| Option | Meaning |
|---|---|
| `--pss` | Solve for the periodic steady state directly, then record. Use it for ripple, device stress and conduction loss |
| `--record K` | Periods to record after `--pss` (default 1) |
| `--warm N` | Transient periods before the steady-state solve (default 20) |
| `--tol`, `--maxit` | Steady-state tolerance (1e-9) and iteration limit (30) |
| `--tend T`, `--from T0` | Without `--pss`: transient from the initial values to T, recorded from T0 on |
| `--keep "iL Vo g(HS)"` | Record only these columns, written as in the CSV header; the rest are neither computed nor stored. The results do not change. Use it for long runs and circuits with many elements, where the full CSV is large. With `--ctl` it applies to `--trace` |
| `--stat "iL Vo"`, `--stat "iL" T0 T1` | Minimum, maximum (with their times), time-weighted mean and RMS of these signals, over the recorded time or from T0 to T1. May be repeated with other windows. Printed on standard output as a small CSV and written to the `stat` list of `meta.json`. With `--ctl` it covers the whole run and needs no `--trace` |
| `--no-csv` | Write no waveform file, only the `--stat` results. Use it for parameter sweeps |
| `--max-csv MB` | Largest size of each waveform file, default 200. A file that reaches it is thinned out and the run goes on, see "Memory and disk". `0` = no limit |
| `--zoom`, `--zoom Q1` | Recompute the last turn-on and turn-off of each transistor that has a `model=` (or of Q1 only) with its vendor SPICE model, see "Switching loss" below. Not together with `--keep` |
| `--out`, `--html` | Output files (default `ohmseek_out.csv`, no page). `--html` is only for a user who wants to look at the waveforms |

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
| `L name a b value sat=8:50u,12:5u ic=0` | Inductor that saturates: the incremental inductance is `value` up to 8 A, 50 uH above 8 A and 5 uH above 12 A, the same for negative current. Adds the signal `flux(name)`, the flux linkage in Wb |
| `C name a b value ic=0` | Capacitor; `ic` optional and only allowed when one end is grounded |
| `D name anode cathode vf=0.7 ron=10m` | Diode: `vf` in series with `ron` when on, open when off |
| `S name a b gate=G ron=1m vf=0` | Bidirectional switch |
| `T name anode cathode gate=G vf=1.2 ron=5m` | Thyristor: turns on when its gate is on and it is forward biased, then ignores the gate and turns off when its current reaches zero |
| `E name + - expr min=0 max=5` | Controlled voltage source: `v(+) - v(-)` equals the expression, written like a `.probe`; `min` and `max` optional. `i(name)` flows out of +. An op-amp is `E U1 out 0 1e5*v(p,n) min=0 max=5` |
| `G name a b expr min=0 max=5` | Controlled current source: the current from `a` through the source to `b` equals the expression |
| `M name drain source gate=G ron=10m vf=0.7 rd=5m coss=200p single=0` | MOSFET: channel, body diode (`vf`, `rd`) and fixed `coss`. `single=1` turns the body diode off while the gate is on. For an output capacitance that depends on the voltage, write `cossv=0:3n,10:1.5n,30:150p,100:40p,400:28p` (volts:farads) instead of `coss` |
| `M name drain source gate=G model=NAME von=12 voff=0 rg=10 rgoff=4 ld=4n` | The same MOSFET with `ron`, `vf`, `rd` and `cossv` computed from a vendor SPICE model; needs a `.lib` line. See "Switching loss" below |
| `.lib file.lib` | SPICE model file, path relative to the netlist; may be repeated |
| `K name n1:n2:n3 a1 b1 a2 b2 a3 b3` | Ideal transformer, two nodes per winding, dotted end first. Magnetizing inductance is infinite: add an `L` across a winding, and another in series for leakage |
| `W name a refa b refb z0=50 td=1n ic=0` | Lossless transmission line between port 1 (`a`, `refa`) and port 2 (`b`, `refb`), with `z0` in ohms and `td` the one-way delay; `ic` (optional) is the voltage on the line at t = 0. `i(name.1)` and `i(name.2)` flow into the line at `a` and `b`. For a trace over a ground plane write `W T1 a 0 b 0 z0=50 td=1n`; put lines in series or branch them for a real route |
| `GATE name period=5u on=0 off=2u` | Periodic gate, conducting from `on` to `off`; both within 0 and `period`; `on` > `off` wraps around |
| `GATE name ext` | Gate driven by C control code, see `--ctl` below |
| `.probe name = expr` | Named signal: a sum of `[number*]signal` terms, for example `i(Lr) - i(Lm)`, `v(a,b)`, `0.5*v(c)`. No products of signals |
| `.watch signal ...` | Insert exact samples where these signals cross zero |
| `.ic v(node)=5 i(L1)=2` | Initial values: node voltages and inductor currents only. If only one end of an ungrounded voltage source has a value, the other end follows from the source voltage at t = 0. Transformer ratios and voltage sources tie node voltages together: written values are kept and nodes without a value adjust, those without a capacitor first; a contradiction between written values is reported on stderr. Otherwise a node without a value starts at 0 V, so a capacitor with neither end grounded can start charged: give both ends, `.ic v(a)=48 v(b)=0`. A note on stderr names such capacitors |
| `.period 10u` | Period used by `--pss` (default: that of the first gate) |

- Ground is `0` or `gnd`. Suffixes: `f p n u m k meg g`, any case. `m` is milli and `meg` is 1e6. Do not write units: `10u`, not `10uH`.
- No spaces around `=` in options (`ron=10m`). In `.probe` they are fine.
- Comments start with `*` or `#`, or follow `;` on a line.
- There is no `.subckt`, `.model`, `.param`, `.tran`, or coupled-inductor statement in the netlist itself (a file named by `.lib` may contain them). Work out expressions yourself and write numbers.
- Give both switches of a half bridge a dead time, and give each a body diode (`M`) so the inductor current always has a path. Do not put voltage sources in parallel.
- Saturating core: put the saturating `L` across one winding of the `K` transformer as its magnetizing inductance. To follow a measured or data-sheet curve, pick points `(i_k, flux_k)` on it, with `i = H*le/N` and `flux = N*Ae*B`; the inductance after point k is `(flux_k+1 - flux_k)/(i_k+1 - i_k)`. Place points closer together around the knee; each one counts as two switches in the limit of 128. Flux density is `flux(name)/(N*Ae)`.
- Op-amps: the output follows the inputs without delay. With feedback through resistors and capacitors to the inverting input this is fine. A circuit with positive feedback has no unique answer; add a pole, for example `E X1 x 0 1e5*v(p,n)`, `R R1 x y 1k`, `C C1 y 0 16u`, `E U1 out 0 v(y) min=0 max=5`. For PWM and digital control use C code (`--ctl`) instead.
- An expression may not use the current of a `V` or of a `K` winding; put `E sense b a 0` in series; `i(sense)` is then the current from `a` to `b`.
- Thyristor bridges: in a six-pulse bridge the upper and the lower thyristor of a pair must be gated together, so use pulses wider than 60 degrees or double pulses; with single narrow pulses the current never starts. Put the line inductance in series with the source to get commutation overlap.

### Reading the results

CSV columns: `t_s`, `kind` (0 step, 1 just before an event, 2 just after it, 3 zero crossing), `ev`, `g(gate)` and `s(switch)` states, then every `v(node)`, every `i(element)` and the `.probe` names. A MOSFET gives `i(Q1.ch)`, `i(Q1.d)` and, when `coss` is set, `i(Q1.coss)`; a transformer winding is `i(T.1)`, `i(T.2)`.

- **Rows are not equally spaced**, and an event has two rows with the same time. Compute averages, RMS and power with a time-weighted (trapezoidal) integral, never with a plain mean of the rows.
- With `--pss`, `t_s` does not start at 0.
- `my.meta.json` is written next to `my.csv`. Check that `pss.converged` is `true`, and look at `stats.inductor_cuts`: above 0 means an inductor current had no path and was forced to zero, usually a mistake in the circuit.

## Switching loss with a vendor SPICE model

The whole converter still runs with ideal switches. `--zoom` then takes the voltages and currents just before a switching event, replaces the transistors with the vendor models and recomputes a few hundred nanoseconds. Models are not included: ask the user for the file, or for permission to download it from the manufacturer. `examples/models/demo.lib` holds invented parts for trying this out.

```
ohmseek model abc.lib --lang en
ohmseek model abc.lib ABC650 von=12 --lang en
ohmseek examples/dcdc/buck_switching_loss.cir --pss --record 3 --zoom --out sw.csv --lang en
```

The first command lists the models in a file, the second prints `ron`, `vf`, `rd` and the Coss table of one of them; compare these with the data sheet before using them.

- In the netlist: `.lib abc.lib`, and on the `M` line `model=` and `von=` (gate voltage when on, required). Optional: `voff=0`, `rg=10` external gate resistance, `rgoff=` (default `rg`), `ld=5n` stray inductance in series with this drain, `temp=25`, `id=` current at which `ron` and `vf` are taken, `pins=dgs` when the pins cannot be recognized (`k` Kelvin source, `t` temperature, `n` not connected). `rg` and `ld` strongly affect the result: ask the user, or say what you assumed.
- The record must contain the whole event: use `--record 3` with `--pss`; with `--ctl`, `--zoom` needs `--trace T0 T1`.
- Each event gives `sw.zoom.Q1.on.csv` or `sw.zoom.Q1.off.csv` with `v(Q1.ds)`, `v(Q1.gs)`, `i(Q1)` and the node voltages. `sw.meta.json` has a `zoom` list with `energy_j` for every transistor involved, `v_peak`, `i_peak` and `dvdt`.
- **Do not add the same transition twice.** In a half bridge, Q2 turning off and Q1 turning on are one transition, and each event already lists the energy of both transistors. Loss per period = all energies in the Q1 `on` event + all energies in the Q1 `off` event; multiply by the switching frequency. Conduction loss is not included.
- Turn-off energy includes the charge stored in Coss, and a negative energy is Coss giving energy back. Only the sum over a period is loss.
- Less accurate when the dead time is just too short to finish the commutation: the energy then depends strongly on the starting voltage. Run neighbouring operating points and report the trend.
- Separate diodes (`D`) stay ideal and have no reverse recovery; write the freewheeling device as an `M` with a `model=` if that matters. Bipolar transistors, IGBTs, voltage-controlled switches and encrypted models are not supported.
- `ohmseek spice file.cir --out x.csv` runs a plain SPICE netlist with `.tran` or `.dc` (experimental).

## Closed loop with control code in C

The control code is an ordinary C file, compiled and run in the loop with the circuit; the algorithm part can go into a DSP project as is. It works for any topology: the C file names the signals it reads and the gates it drives. The bundled example is a half-bridge LLC with soft start, a voltage loop that sets the frequency, and a load step at 12 ms:

```
ohmseek examples/llc_closed.cir --ctl examples/llc_closed.c --tend 20m --out llc_c.csv --lang en
```

| Option | Meaning |
|---|---|
| `--ctl file.c` | Control code, compiled on every run |
| `--tend T` | Length of the simulation, required. The run starts at 0; `--pss` and `--from` do not work with `--ctl` |
| `--trace T0 T1` | Also record every switching event in this window, to `<out>.trace.csv` (same columns as an open-loop CSV). The page then shows this window |
| `--cc path` | C compiler. Otherwise: `OHMSEEK_CC`, the bundled one (full Windows archive; the first run unpacks it, which takes a while), then `gcc` / `cc` on PATH |

`<out>` has one row per control step: `t_s`, the inputs, then the variables in the C table. For switching ripple or device currents use `--trace`; its rows are not equally spaced.

To write your own, start from the buck below or copy `examples/llc_closed.c`.

### The interface

The C file defines `OHMSEEK_CTL_FOR 2`, includes `ohmseek_ctl.h` (supplied by the program, no need to copy it) and implements:

| Function | Returns or does |
|---|---|
| `ohmseek_ctl_fs` | Control frequency in Hz, up to 10 MHz. `0` = once per PWM period, at its start |
| `ohmseek_ctl_inputs` | Names of the signals to read, separated by spaces: `.probe` names, `v(node)`, `i(element)` |
| `ohmseek_ctl_gates` | Names of the gates to drive (at most 128). It must list every `GATE name ext` in the netlist; other gates may have fixed timing, for example a load-step switch |
| `ohmseek_ctl_init` | Resets the state |
| `ohmseek_ctl_step(in, pwm)` | One control step. `in[]` and `pwm->gate[]` follow the order of the two lists |
| `ohmseek_ctl_vars` | Table of variables to add to the CSV and the page |

`pwm` is like the shadow registers of one PWM timer:

- `pwm->freq`: PWM frequency in Hz, common to all gates. Set it on every step or at least once.
- `pwm->gate[k].on`, `.off`: gate k conducts from `on` to `off`, as fractions of the period from 0 to 1. `on` > `off` wraps around the end of the period; equal values keep it off.
- `pwm->extra[k][0..2]`: up to three more pulses per period for gate k, written the same way. The gate conducts during all of them; pulses that overlap or touch are joined. Leave them alone if one pulse is enough.
- `ohmseek_leg(pwm, hi, lo, duty, phase, dead)` fills in a complementary pair: `gate[hi]` conducts for `duty` starting at `phase`, `gate[lo]` for the rest, and each turn-on is delayed by `dead` seconds. Set `pwm->freq` first.
- New values take effect together at the start of the next PWM period. The first PWM period has no pulses: the step at t = 0 only prepares the second one. An inductor with an initial current loses part of it through the diodes during that period, so a run that starts from an operating point begins with a small dip.
- `pwm->off = 1` turns every gate off at once; after it goes back to 0, pulses resume at the start of the next period.

| Topology | In `ohmseek_ctl_step` |
|---|---|
| Buck, boost, one PFC leg | `ohmseek_leg(pwm, 0, 1, duty, 0.5 - 0.5*duty, dead)`: the pulse is centred, so with `fs` 0 the current sampled at the start of the period is its average |
| LLC | `pwm->freq = f; ohmseek_leg(pwm, 0, 1, 0.5, 0.0, dead)` |
| Phase-shifted full bridge, dual active bridge | One call per leg with duty 0.5 and different `phase` |
| Two interleaved phases | `phase` differing by 0.5, each with its own duty |

Two things to get right in a closed loop:

- Sampling an output that still has switching ripple makes the reading beat slowly when the switching frequency changes. Put a small RC filter in the netlist and sample behind it, as `examples/llc_closed.cir` does.
- Check the whole run, not only its end: start-up overshoot, whether the loop had settled before the load step, and whether it is still oscillating afterwards. Tell the user the start-up peak along with the regulation numbers.

What it cannot do: gates with different PWM frequencies in one run, or control code that runs at a mid-period instant with `fs` 0 (use a fixed `fs`). Tell the user so instead of forcing it.

### Comparators: peak current, hysteresis, constant on-time, critical conduction

`pwm->cmp[0..7]` are comparators that watch a signal continuously, also between control steps. The instant of crossing is solved exactly. Write only the fields you need; the others are 0. Like the gates, they take effect at the start of the next PWM period.

| `action` | Effect |
|---|---|
| `OHMSEEK_CMP_OFF` | Watches while `gate` conducts; ends that pulse |
| `OHMSEEK_CMP_SWAP` | The same, and `other` turns on `dead` seconds later, then turns off at its programmed instant |
| `OHMSEEK_CMP_RESTART` | Watches after the pulse of `gate` in this period has ended; starts the next PWM period at once. If it never trips, the period ends as set by `pwm->freq`, which is then the lowest frequency |

- `in` is the index of the signal in `in[]`. It trips above the threshold, or below it with `below = 1`. The threshold is `level + slope * (seconds since gate last switched)`.
- `blank`: ignore the signal for this many seconds after `gate` switches. `delay`: seconds from trip to action.
- It trips whenever the signal is on that side, not only at a crossing. A switching spike needs `blank`.
- `pwm->last_period` holds the actual length of the period that just ended, in seconds; `1/last_period` is the switching frequency when it varies.

`gate[0]` is the high side and `gate[1]` the low side below; `in[0]` is the inductor current.

```
/* Peak current at 200 kHz with slope compensation. duty is the maximum duty: keep it below 1 so there is dead time */
pwm->freq = 200e3;
ohmseek_leg(pwm, 0, 1, 0.9, 0.0, 50e-9);
pwm->cmp[0] = (ohmseek_cmp){ .action = OHMSEEK_CMP_SWAP, .in = 0, .gate = 0, .other = 1,
                             .level = ipk, .slope = -se, .blank = 200e-9, .dead = 50e-9 };

/* Hysteresis between lo and hi: the comparator above with .level = hi, .slope = 0, and one that restarts at lo.
   pwm->freq is now only the lowest frequency, so choose it well below the expected one */
pwm->cmp[1] = (ohmseek_cmp){ .action = OHMSEEK_CMP_RESTART, .in = 0, .below = 1, .gate = 0, .level = lo };

/* Constant on-time ton: a new pulse when the signal falls to the valley. blank is the minimum off-time */
pwm->freq = 20e3;                                   /* lowest frequency */
ohmseek_leg(pwm, 0, 1, (ton + 50e-9) * pwm->freq, 0.0, 50e-9);
pwm->cmp[0] = (ohmseek_cmp){ .action = OHMSEEK_CMP_RESTART, .in = 0, .below = 1, .gate = 0,
                             .level = valley, .blank = 200e-9 };
```

Critical conduction is constant on-time with the inductor current as the signal and a small positive `level`, for example 10 mA: with a diode rectifier the current stops at 0 and never goes below it. To stop reverse current in a synchronous rectifier, use `OHMSEEK_CMP_OFF` on its gate with `below = 1` and `level = 0`.

Peak-current control above 50 % duty oscillates at half the switching frequency without slope compensation; half the downslope of the inductor current is the usual starting value.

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
.probe Vin = v(vin)
.probe iL  = i(L1)
.probe Vo  = v(vo)
.period 5u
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
#define OHMSEEK_CTL_FOR 2
#include "ohmseek_ctl.h"
static Ctl s;
OHMSEEK_EXPORT int ohmseek_ctl_api(void) { return OHMSEEK_CTL_FOR; }
OHMSEEK_EXPORT double ohmseek_ctl_fs(void) { return 0; }        /* 0 = once per PWM period */
OHMSEEK_EXPORT const char *ohmseek_ctl_inputs(void) { return "Vin iL Vo"; }
OHMSEEK_EXPORT const char *ohmseek_ctl_gates(void) { return "HS LS"; }
OHMSEEK_EXPORT void ohmseek_ctl_init(void) { s.integ = s.iref = s.duty = 0.0f; }
OHMSEEK_EXPORT void ohmseek_ctl_step(const double *in, ohmseek_pwm *pwm)
{
    ctl_step(&s, (float)in[0], (float)in[1], (float)in[2]);
    pwm->freq = FS;
    ohmseek_leg(pwm, 0, 1, s.duty, 0.5 - 0.5 * s.duty, 100e-9);  /* centred pulse, 100 ns dead time */
}
static const ohmseek_var vars[] = {       /* extra CSV columns and waveforms */
    OHMSEEK_FLOAT(s.iref, "iref", "A"),
    OHMSEEK_FLOAT(s.duty, "duty", ""),
};
OHMSEEK_EXPORT const ohmseek_var *ohmseek_ctl_vars(int *n) { *n = 2; return vars; }
#endif
```

```
ohmseek buck_c.cir --ctl buck_c.c --tend 5m --out buck_c.csv --lang en
```

## `totem_pfc`: the totem-pole PFC example

A 1 kW totem-pole PFC with a voltage loop and a current loop. Its C file uses version 1 of the interface, which is fixed to this circuit (inputs `vac`, `iL`, `Vbus`; one duty cycle for gates `HS` and `LS`), so it has its own program:

```
totem_pfc examples/totem_pfc.cir --ctl examples/totem_pfc.c --tend 0.4 --out pfc.csv --lang en
```

It takes the same `--trace` and `--cc`. **Always give `--ctl`**; `--ctl builtin` uses the copy inside the program. To tune the control, copy `examples/totem_pfc.c`, edit the copy and pass it with `--ctl`. The PF and THD line at the end assumes a 50 Hz input. For any other circuit use `ohmseek --ctl`.

## Many operating points

A run is one single-threaded process. Write one netlist (or `.c` file) per operating point, put the command lines in a list and let `ohmseek batch` run them. Do not start dozens of processes yourself: together with your own scripts they can use up the memory of the computer.

`list.txt`, one case per line, written as the arguments of `ohmseek`; every line needs its own `--out`:

```
load_1.cir --pss --stat "iL Vo" --no-csv --out load_1.csv
load_2.cir --pss --stat "iL Vo" --no-csv --out load_2.csv
```

```
ohmseek batch list.txt --out results.csv --lang en
```

- The first case runs alone to measure its memory; then as many run at once as free memory and CPU cores allow. Cores are shared with other Ohmseek runs on the same computer, so two batches started separately do not overload it. `--jobs N` lowers the number.
- `results.csv` has one row per case and `--stat` signal: `line` (line number in the list), `exit`, `seconds`, `peak_mb`, then the `--stat` columns. Without `--out` it goes to standard output.
- A failed case does not stop the others; its reason is on stderr and the exit code is 2. Stopping the batch on Windows also stops the cases it started.

Low-priority background processes are fine: on CPUs with performance and efficiency cores, the programs ask Windows not to keep them on the slow cores.

## When Ohmseek itself fails, and updates

- If stderr says `Looks like a bug in Ohmseek?`, the solver gave up or the program crashed. First check the netlist: a missing capacitor, a node with nothing connected or a diode loop can cause the same message. If the netlist looks right, tell the user and offer to report it. Errors in the netlist or the C code are yours to fix, not to report.
- **Ask the user before sending anything.** `ohmseek report` run by a program only prints what would be sent. After the user agrees, run `ohmseek report --yes`. Add `--with-files` only if the user also agrees to send the netlist and C code, and `--contact` only with an address the user gave you for this. For a wrong result without an error message, use `ohmseek report --yes --say "what is wrong" --attach my.cir`. Give the user the number it prints, such as `R-0128`.
- If a line on stderr says a new version is available, tell the user. Run `ohmseek update` only after they agree. It replaces the programs and unchanged examples in this folder and keeps files the user edited; `ohmseek update --rollback` undoes it. Results may change between versions, so do not update in the middle of a comparison.
- These lines start with `[ohmseek]` and go to stderr. They are not part of the result.

## Memory and disk

- **Do not load large waveform files into a script.** A 1 GB CSV takes several GB in Python, and a few scripts doing that at once bring the computer down. Ask for the numbers with `--stat ... --no-csv`.
- Waveforms are written to the CSV while the simulation runs, so a long recording needs disk space, not memory. A circuit with dozens of switches can write over 1 GB per millisecond: record a short window with `--trace` or `--from`, or fewer columns with `--keep`.
- A waveform file that reaches 200 MB (`--max-csv`) is thinned out: in every group of rows, the first row and the rows with the largest and smallest value of each column are kept unchanged. Peaks and their times stay exact, but averages and RMS values computed from the file are not; use `--stat`. `meta.json` then has `"thinned":true`. With `--zoom` the run stops with an error instead.
- Above 500 MB of CSV no web page is made: the command reports an error, but the CSV is complete.
- When the memory of the computer runs low, the Ohmseek runs on it take turns: the one started first goes on, the others wait and say so on stderr. If Ohmseek itself is using the memory (over 1 GB in total), one run stops with an error and exit code 2: the one that uses more than half of it, otherwise the one started last. Low means less than 5 % free (at least 500 MB, at most 2 GB); `OHMSEEK_KEEP_FREE=8000` sets it in MB. A full disk also stops the run. The rows computed so far stay in the CSV. `OHMSEEK_MAX_MEM=4000` sets a limit in MB for one process.

## Limits to tell the user about

- In the converter simulation, switches are ideal apart from resistance, forward voltage and Coss; there is no reverse recovery or core loss. Switching loss is available only through `--zoom` with a vendor model, for the events it recomputes, and is as good as that model and the given `rg` and `ld`. Saturation is available for inductors (`sat=`), without hysteresis. Conduction loss can be computed from the waveforms; do not present it as total efficiency.
- At most 128 switches in one netlist: an `M` counts as two (channel and body diode), a `D`, an `S` or a `T` as one. Large multilevel converters run slowly, because every new combination of switch states needs its own matrices; use fewer cells per arm if possible.
- An open switch is a perfect open circuit. The one exception: when a switch state leaves part of the circuit connected to nothing, for example all four switches of a four-switch buck-boost off at zero current, every open switch gets 1 megohm in that state so the floating voltages are defined.
- Transmission lines (`W`) are lossless and uncoupled: no conductor or dielectric loss, no crosstalk. Delays are rounded to the time resolution of 0.9 fs. The two references of a line are not connected to each other, so each side needs its own path to ground. `--pss` and the frequency sweeps do not support lines yet: run `--tend` long enough and record the last part with `--from`. Start near the final voltage with `ic=` on the lines and capacitors, otherwise the first nanoseconds are a power-up transient. Reflections in a route of many short pieces make small steps, so such a run is slower.
- C code runs at its sampling instants with no execution time, interrupts or ADC quantization unless the code models them.
- Simulation does not replace measurement, least of all for safety-critical or high-voltage hardware.
- `--ctl` compiles and runs the C file as a normal program on this computer. Read a control file from someone else before running it.
