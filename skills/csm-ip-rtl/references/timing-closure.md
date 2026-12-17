# Timing closure on Agilex 5E −6 at 300 MHz

The device is the slowest Agilex 5 E speed grade, the premium development kit's
`-6`. At 300 MHz one register stage holds about 3 LUT levels, or one carry chain
plus a short route. Hyper-Retiming moves registers along paths, but never around
a loop.

## 1. Flow settings (`quartus/csm_flow.tcl`)

```
set_global_assignment -name FAMILY "Agilex 5"
set_global_assignment -name DEVICE A5ED065BB32AE6S
set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"
set_global_assignment -name SEED $seed                       ;# also in the -reuse path!
set_global_assignment -name SYNCHRONIZATION_REGISTER_CHAIN_LENGTH 1
set_global_assignment -name HYPER_RETIMER_FAST_FORWARD ON
set_global_assignment -name SAFE_STATE_MACHINE OFF
set_instance_assignment -name VIRTUAL_PIN ON -to <every port except clk>
```

SDC: `create_clock -name clk -period 3.333 [get_ports clk]` plus
`derive_clock_uncertainty`. Nothing else, and no false path on the reset.

After every fit:
- `csm_top.fit.retime.rpt` → "Critical Chain Details": what limits retiming, and
  why ("Insufficient Registers" means a loop or a missing stage);
- `quartus_fit csm_top -c csm_top --fastforward` →
  `csm_top.fit.fastforward.rpt`: what more pipelining would gain;
- `quartus_sta -t csm_timing_report.tcl`: the worst 400 paths, the worst path of
  each failing endpoint, minimum pulse width.

Record the chain in `progress.md`.

## 2. Run history: what each step was worth

| Run | Fmax | What changed |
|---|---|---|
| 1–2 | — | RAMs inferred as registers (552 k registers, 100 % ALMs) |
| 3 | 141 MHz | `ramstyle` forced; minimum pulse width failed on 2-stage DSPs and the dual-read ROM |
| 4 | 199 | all DSPs ≥ 3 stages, 2 trig ROM copies, grid address and write registers, command queue, register snapshot, 2-stage validator, readback and lane mux |
| 5 | 217 | internal reset pipeline, no SDC exception, synchronizer chain 1 (unblocks Hyper-Retiming) |
| 7 | 252 | hazard check one clock ahead, registered busy signals, readback stage, store write register |
| 8 | 282 | 18 fixes from a multi-agent path analysis: epoch-wrap flag, rounding registers, trig route register, earlier ÷5, deeper soft multipliers, per-slot pose enables, angular capture stage |
| 10 | 283 | SAFE_STATE_MACHINE OFF (safe-FSM logic blocked retiming) |
| 13 | 280 | loop-carried counter compares replaced by registered one-ahead flags; Fast Forward named "retiming dependency loops" |
| 16 | 285 | grid overlap test without subtraction |
| 18 | 290.2 | geometry registers free-running from the snapshot (frozen as a backup) |
| 23 | 289 | deeper off·inv multiplier in the offset generator |
| 26 | 293.9 | 3 write-register stages, 2-stage validator |
| 27 | 295.2 | registered STATUS, local reset copy in the register bank |
| 29 | 299.0 (seed 2) / 285.9 (seed 1) | registered cycle-counter enables, free-running copies of the result and counter words for readback |

From run 8 on, gains came one control path at a time, about 1–3 MHz each, while
placement noise was ±7–14 MHz. That is why every candidate needs two seeds.

## 3. Rules, with the reason for each

1. **DSP stages ≥ 3.** Two-stage DSPs fail minimum pulse width at about 200 MHz.
2. **No dual-read M20K.** Reading one M20K twice per clock is limited to about
   280 MHz.
3. **Cascades:** register the address in front, and add output registers.
4. **Retiming blockers:** a reset false path, synchronizer-chain detection and
   safe FSM encoding all freeze registers.
5. **Loops cannot be retimed.** FSM state → next state, counters, accumulators
   and handshake loops get exactly one clock. Remove the arithmetic from the loop
   with registered "one ahead" flags, or precompute the value in the previous
   state. Example: the reducer's 56-bit tie sums were computed in the state
   before their load.
6. **Free-running registers** have no enable mux and no reset, so the retimer
   can move them.
7. **Registered handshakes** between units cost a few clocks per phase and
   remove cross-unit paths.
8. **Readback:** source the readback mux from register copies, never directly
   from the FSM-enabled result registers, and build it in ≥ 3 stages.
9. **Reset fan-out:** copy the reset locally in big blocks.

## 4. Where the first implementation stopped, and what to do instead

At 299.0 MHz, the remaining critical chains all started at the match controller's
5-bit state register:
- state → decode → enable of wide 64-bit registers (results, cycle counters);
- state → handshake into grid_mem `wc_ready`;
- the position-table decode in the ANG state.

Each fix moved the limit to the next path of the same kind. Design it out from the
start:
- Make the match controller a small sequencer that issues **registered one-hot
  phase flags**. Units and registers use the flags, never the encoded state.
- Split it into sub-FSMs: validator and geometry, BUILD sequencer, search
  sequencer, result writer.
- Have each result register load from a registered strobe; a free-running copy
  of it feeds the readback.
- Give 64-bit counters a registered enable, and consider splitting the
  increment into two 32-bit halves with a registered carry.

## 5. Process

- **Seeds:** run seed 1 (full flow) and seed 2 (`--reuse`, seed actually
  applied). Identical results to the picosecond mean the seed was not applied.
- **Backups:** freeze a copy at each milestone, for example `csm_rtl_290mhz/`
  with a BACKUP.md. Re-run the regression and Quartus there to prove it is the
  same design: identical cycle totals and Fmax.
- **Memory:** run Quartus runs one after another. Never run them alongside
  Verilator builds on ≤ 16 GB.
- **After every RTL change:** full regression first, then Quartus, then record
  both in `progress.md`.
- **"Closed" means:** setup slack ≥ 0 at 3.333 ns, hold ≥ 0 and minimum pulse
  width ≥ 0, on all corners, on the reported seed.
