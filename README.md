# Model Predictive Control Strategies for Fourth-Order Power Converters

This repository holds the design, simulation and embedded implementation of **offset-free Model Predictive Control (MPC)** for a **SEPIC** (Single-Ended Primary-Inductor Converter). The SEPIC is a fourth-order converter: it has two inductors and two capacitors. The project covers the full chain, from the switched-circuit model to a controller running every switching period on a TI C2000 DSP.

What the work focuses on:

- **Damping the internal mode.** A fourth-order converter has an internal (iL1 − iL2) resonance. In the nominal model, a single output-voltage PI loop cannot damp it well. The real board turned out to be more damped (see the results below). The MPC cost includes an explicit penalty on this mode.
- **No coupling-capacitor sensor.** Measuring the voltage on Cs is a floating measurement, so vCs is not sensed. A Kalman filter estimates it, together with three disturbances (vL1, iCs and the load current).
- **Offset-free tracking.** A disturbance model plus a target calculation give zero steady-state error on vo after load and input-voltage steps.
- **Real-time on a DSP.** The filter and controller run every switching period on a TMS320F28379D at fsw = 100 kHz, with an ISR time of about 5.9 µs.

---

## Converter

| Parameter | Value |
|---|---|
| Input / output voltage | 12 V → 20 V |
| Output power | 10 W (R = 40 Ω) |
| Switching frequency | 100 kHz (Ts = 10 µs) |
| L1 / L2 | 300 µH / 500 µH (T68-26A toroids) |
| Cs / Co | 5.2 µF / 15.625 µF |
| Nominal duty | ≈ 0.625 |
| Switch / diode | IRFZ44N / SR520 Schottky |
| Gate driver | TC4422 |
| Current sensing | 2 × INA240 (iL1, iL2), bidirectional, 1 V/A |

The design model in `MPC_vcs.m` uses L1/L2 = 320/460 µH (LCR meter), Cs = 4.7 µF and Co = 20 µF; scope ripple slopes on the board give L1 ≈ 300 µH and L2 ≈ 500 µH.

The PCB is designed in KiCad: [`designs/sepic/pcb/sepic`](designs/sepic/pcb/sepic). The bill of materials is in [`designs/sepic/bom_sepic.ods`](designs/sepic/bom_sepic.ods).

Measured output voltage in open loop at the operating point (20.0 V mean, about 400 mV peak to peak at 100 kHz):

<p align="center"><img src="tests/Vo.PNG" width="600" alt="Measured output voltage ripple"></p>

---

## Control design

All derivations, design decisions and the reasons behind them are in
[`sims/sepic/matlab/documentation/MPC_vcs_model.pdf`](sims/sepic/matlab/documentation/MPC_vcs_model.pdf).
The design steps in order:

1. **Model.** Switched sub-circuit models, then averaging, then linearisation at the operating point, then ZOH discretisation at Ts. This is followed by controllability and observability checks with vCs left out of the measurements.
2. **Kalman filter.** A 7-state filter in predictor form: 4 plant states and 3 disturbances. The measurement noise Rn is measured on the board ([`meas_noise.m`](sims/sepic/matlab/meas_noise.m)). The process noise Qn is tuned on closed-loop margins rather than on estimation error alone (Ms ≈ 1.4–1.9).
3. **MPC.** The weights come from Bryson's rule plus a separate internal-mode penalty `Q_damp`. With the Riccati terminal cost, the unconstrained gain (Np = Nu = 30 in `MPC_vcs.m`) equals the infinite-horizon LQR gain (difference ~4e-14). Without active constraints, the online law is one row: dd = Kz·x̂.
4. **Offset-free layer.** A disturbance model and a target calculation give zero vo offset.
5. **Baselines.** A vo-only PI, retuned with the one-period computation delay modelled, on the same Simscape switched plant.

Simulated comparison on the switched Simscape model ([`MPC_simulation.slx`](sims/sepic/matlab/MPC_simulation.slx)): start-up, a Vin step of +2 V at 20 ms, and a load step of 40 → 30 Ω at 40 ms.

<p align="center"><img src="sims/sepic/matlab/documentation/figures/pi_vs_mpc.png" width="750" alt="MPC vs PI, simulated"></p>

| Disturbance (simulated) | MPC peak / settling | PI peak / settling |
|---|---|---|
| Vin +2 V | −1.00 V / 0.61 ms | +5.17 V / 4.78 ms |
| Load 40 → 30 Ω | −1.06 V / 0.96 ms | −1.08 V / 1.85 ms |

These numbers assume a measured Vin. The board has no Vin sensor. Without one, the Vin +2 V step gives about +1.54 V / 0.58 ms in simulation.

Three start-up strategies from 0 V were compared ([`MPC_startup.slx`](sims/sepic/matlab/MPC_startup.slx), [`startup_compare.m`](sims/sepic/matlab/startup_compare.m)). Starting the MPC directly from zero pushes iL1 close to the 1.35 A range of the ADC. The hardware therefore uses an open-loop duty ramp, then a manual MPC switch-on above 12 V.

<p align="center"><img src="sims/sepic/matlab/documentation/figures/startup_modes.png" width="750" alt="Start-up strategies"></p>

---

## Embedded implementation

- **Target:** LAUNCHXL-F28379D on CCS 20.4, using plain driverlib (no SysConfig).
- **Timing:** EPWM1 runs up-down at 100 kHz. The ADC is triggered at the middle of the off-time (CTR = PRD), and the CMPA shadow register loads at the next PRD. The ISR runs the Kalman filter and the MPC every period, built at `-O2`.
- **Generated code:** [`export_kalman_params.m`](sims/sepic/matlab/export_kalman_params.m) writes [`mpc_params.h`](micro/sepic_duty/mpc_params.h) with the filter and controller as straight-line C, with literal constants and zero terms removed.
- **Protection:** the controller trips if iL1 > 1.30 A or vo > 26 V for 2 samples, or if the Kalman filter resets. A trip forces the gate low through the EPWM trip zone (OST). The MPC can only be switched on when vo > 12 V.
- **PI baseline in the same firmware:** the same sampling, delay, duty limits and trips as the MPC. You can switch between the two controllers without a bump in the duty (`on` ↔ `pi`), so A/B tests can run back to back.
- **Duty dither:** the PWM has only 500 steps, and the duty for 20 V falls between two of them. The firmware carries each period's rounding error into the next period (`dith`, on by default). Without this, the PI hunts between two counts, which excites the 0.93 kHz resonance (see the results below).
- **Serial interface (115200 baud) and GUI:**
  - Commands: set the duty manually, turn the MPC or PI on or off, view the filter state (`k`).
  - Captures: `x` captures 20 ms, `xs` runs a duty step, and `xt` runs a triggered capture that keeps 5 ms before and 15 ms after a current jump. Use `xt` for load and Vin steps.
  - Tools: [`sepic_capture.py`](micro/tools/sepic_capture.py) and [`sepic_gui.py`](micro/tools/sepic_gui.py) save the captures. [`kf_replay.m`](sims/sepic/matlab/kf_replay.m) replays them through the model, and checks that the firmware computes the same values as MATLAB.

The bench procedure and the full results log are in [`tests/mpc_bench_tests.md`](tests/mpc_bench_tests.md).

---

## Experimental results (board, Vin = 12 V, vo = 20 V)

Three controllers were compared on the same board and firmware, with one current-sensor zero for all runs: the MPC, the PI without dither, and the PI with dither. The test conditions were:
- **Switch-on:** from open loop at about 17 V, with a 40 Ω load.
- **Steady state:** 20 V, 40 Ω.
- **Load step:** 50 → 40 Ω, recorded with a triggered capture.

<p align="center"><img src="micro/data/plots/2026-12-08_final_mpc_vs_pi_vs_pidith.png" width="850" alt="MPC vs PI vs PI+dither on the board"></p>

| | MPC | PI (no dither) | PI + dither |
|---|---|---|---|
| Switch-on 17 → 19.8 V | **0.52 ms** | 4.3 ms | 4.6 ms |
| Switch-on iL1 peak | 1.00 A | 0.87 A | 0.86 A |
| Steady vo std (0.2 ms mean) | 29 mV | 136 mV | **13.5 mV** |
| Steady 900 Hz line on vo | 16 mV | 195 mV | **9 mV** |
| Load step 50 → 40 Ω: vo dip | −0.45 … −0.55 V | −0.20 V | −0.24 V |
| Load step: back within 50 mV | 1.5–1.7 ms | 1.2 ms | 2.0 ms |
| Offset after the step | 0 | 0 | 0 |

What the board shows:

- **Start-up and reference tracking:** the MPC is about 8× faster than the PI, with no overshoot.
- **Offset-free control works on hardware.** vo returns to 20.000 V after every step. The load-current disturbance estimate moves by +0.129 A, against a measured ΔiL2 of +0.134 A, and vCs is never measured.
- **PI limit cycle:** the ~900 Hz oscillation of the PI is a **duty-quantisation limit cycle**, not instability. The linear model with the board's quantiser reproduces it, and the duty dither removes it (vo std drops from 136 to 13.5 mV).
- **Load steps:** the dithered PI is as good as or better than the MPC. The real board is about 6× more damped than the model, so a vo-only PI behaves much better than in simulation. The MPC's larger dip has a known cause: its current feedback first pushes the duty the wrong way, until the load-current estimate converges after about 1 ms.

<p align="center"><img src="micro/data/plots/2026-12-08_load_step_mpc_vs_pi.png" width="650" alt="Load step 50 to 40 ohm on the board"></p>

The inductor currents for the same runs (steady state and load step): [`2026-12-08_final_currents.png`](micro/data/plots/2026-12-08_final_currents.png). Without dither the PI's iL1 swings ±45 mA at 900 Hz; MPC and dithered PI are flat, and only the MPC reaches the new load level without current overshoot.

Vin step 12 → 14 V, measured on the scope (CH1 = vo at 200 mV/div, CH2 = Vin at 5 V/div). With the MPC, no change in vo is visible at the step. With the PI, vo rises by about 0.5 V and takes about 150 ms to recover. This PI ran **without** dither, so the step still has to be repeated against the dithered PI.

| MPC | PI (no dither) |
|---|---|
| <img src="tests/STEp2V.PNG" width="400" alt="Vin step with MPC"> | <img src="tests/PI.PNG" width="400" alt="Vin step with PI"> |

### Model vs board

[`sepic_lab.m`](sims/sepic/matlab/sepic_lab.m) (analysis only) fits the parasitic resistances to the board's open-loop duty step and runs both controllers, **as designed**, on the design model and on the fitted plant.

- The design model gets the operating point (duty within 0.5 %), the inductances (first-period current slopes within a few mA) and the resonance (930 vs ~900 Hz) right, and it reproduces the MPC switch-on closely (0.59 vs 0.53 ms).
- Its main error is damping: the board's parasitic resistance is about **6.3×** the design value (and the DC gain ~17 % lower). That is consistent with the measured ~80 % efficiency; the resistive part is roughly 1.4 W of the ~2.4 W lost, the diode drop 0.35 W.
- **The mismatch helps the PI and costs the MPC little:** PI Ms 1.52 → 1.16 and LC-mode damping ζ 0.02 → 0.12; MPC Ms 1.36 → 1.35, ζ 0.45 → 0.39. The PI cannot damp the LC modes itself and relies on the circuit's losses. In the sweep, the PI degrades as the parasitics shrink (a more efficient converter), while the MPC stays essentially unchanged.

<p align="center"><img src="sims/sepic/matlab/documentation/figures/sepic_lab_parasitic_sweep.png" width="650" alt="PI vs MPC robustness and damping vs parasitic resistance"></p>

**Conclusion so far.** On this lossy prototype, a carefully implemented PI (with dither) matches the MPC in steady state and on mild load steps. The MPC's measured advantages are switch-on speed, Vin-step rejection (scope), insensitivity to the PWM resolution and to the parasitics. Its damping advantage exists in the model but is largely masked by the board's own losses; the decisive board tests (Vin steps against the dithered PI, a ring-down test) are listed as future work.

---

## Repository layout

```
designs/sepic/         KiCad PCB, BOM, inductor design
datasheets/            Datasheets for the main components
sims/sepic/ltspice/    LTspice models (ideal, with parasitics, real components)
sims/sepic/matlab/     Modelling, MPC/Kalman design, Simulink models
  MPC_vcs.m              main design script (no vCs sensor)
  MPC_simulation.slx     switched plant, MPC vs PI
  MPC_startup.slx        start-up from 0 V
  export_kalman_params.m generates micro/sepic_duty/mpc_params.h
  kf_replay.m            replays board captures through the model
  sepic_lab.m            design model vs board: parasitic fit, PI vs MPC on both plants
  documentation/         LaTeX design notes (derivations and decisions)
  sepic_mpc_nonideal.m, sepic_hinf_nonideal.m   earlier vCs-measured MPC and H-inf designs
micro/                 F28379D firmware (sepic_duty = MPC + PI, sepic_adc = sensing)
  tools/                 capture script and GUI
  data/noise/            board captures (.mat + .csv)
  data/plots/            plots of the board captures
tests/                 Oscilloscope captures, bench procedure, test status and results log (mpc_bench_tests.md)
portfolio/             copies of the key figures, with captions (README.md)
```

---

## Status (paused, December 2026)

- [x] Model, Kalman filter, MPC with internal-mode penalty and terminal cost
- [x] Offset-free layer (disturbance model + target calculation)
- [x] Measured Rn, Qn tuned on loop margins
- [x] Switched-model simulation: MPC vs PI, start-up
- [x] Firmware: Kalman filter and MPC in the 100 kHz ISR, protection, capture tools (incl. triggered capture), GUI
- [x] MPC closed loop running on the board at the operating point; firmware filter verified against MATLAB on every capture
- [x] Board comparison MPC vs PI vs PI + dither: switch-on, steady state, load step 50 → 40 Ω
- [x] PI limit cycle explained (duty quantisation) and fixed (dither)
- [x] Model vs board assessment (`sepic_lab.m`): parasitics ~6× the design value; the mismatch favours the PI

The test-by-test status is at the top of the results log in [`tests/mpc_bench_tests.md`](tests/mpc_bench_tests.md).

## Future work

**Bench (next lab session)**
- Fix and check the vo divider wiring (it read ~12 % high for a few minutes on 2026-12-08), then re-zero the current sensors.
- Vin steps on the board (triggered capture) for the MPC and the dithered PI.
- A duty-kick ring-down test: a direct measurement of how fast each controller damps the LC modes.
- Load steps 40 → 50 Ω (drive the load MOSFET gate between 5 V and source), and the remaining procedure items (noise with the current build, mode-handling table).
- Calibrate the iL1 sensor (it reads ~10–15 % low against the supply) and measure the loss breakdown (DCR / AC resistance, shunts, diode drop, temperatures).

**Controller**
- Spike rejection in the Kalman filter (innovation gating): the vo spikes are the main source of the MPC's steady-state duty jitter.
- Faster load-current estimate (w_iload entry of Qn) to reduce the load-step dip, checking Ms.
- Redesign the filter and MPC on the identified (fitted) plant.
- Constraint handling in the optimisation (e.g. an iL1 limit during switch-on and Vin steps), beyond clipping the duty.
- Cascaded iL1 + vo PI baseline.
- Operation over a range of Vin and load; validate the vCs estimate against a measured vCs.

**Documentation**
- Update the LaTeX design notes with the hardware work (ISR timing bug, generated code, PI and dither, triggered capture, model vs board).
