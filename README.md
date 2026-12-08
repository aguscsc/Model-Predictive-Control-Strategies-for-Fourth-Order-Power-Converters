# Model Predictive Control Strategies for Fourth-Order Power Converters

This repository holds the design, simulation and embedded implementation of **offset-free Model Predictive Control (MPC)** for a **SEPIC** (Single-Ended Primary-Inductor Converter). The SEPIC is a fourth-order converter: it has two inductors and two capacitors. The project covers the full chain, from the switched-circuit model to a controller running every switching period on a TI C2000 DSP.

What the work focuses on:

- **Damping the internal mode.** A fourth-order converter has an internal (iL1 − iL2) resonance that a single output-voltage PI loop cannot damp well. The MPC cost includes an explicit penalty on this mode.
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
3. **MPC.** The weights come from Bryson's rule plus a separate internal-mode penalty `Q_damp`. A terminal cost from the Riccati equation lets a short horizon (Np = 10, Nu = 3) give the same gain as an infinite one.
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
- **Serial interface (115200 baud):** set the duty manually, turn the MPC on or off, view the filter state (`k`), and capture data (`x`, `xs` for a duty-step test). Captures are read with [`micro/tools/sepic_capture.py`](micro/tools/sepic_capture.py) and replayed against the model in [`kf_replay.m`](sims/sepic/matlab/kf_replay.m).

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
  documentation/         LaTeX design notes (derivations and decisions)
  sepic_mpc_nonideal.m, sepic_hinf_nonideal.m   earlier vCs-measured MPC and H-inf designs
micro/                 F28379D firmware (sepic_duty = MPC, sepic_adc = sensing) + capture tool
micro/data/            Captured board data
tests/                 Oscilloscope captures
```

---

## Status

- [x] Model, Kalman filter, MPC with internal-mode penalty and terminal cost
- [x] Offset-free layer (disturbance model + target calculation)
- [x] Measured Rn, Qn tuned on loop margins
- [x] Switched-model simulation: MPC vs PI, start-up
- [x] Firmware: Kalman filter and MPC in the 100 kHz ISR, protection, capture tools
- [x] MPC closed loop running on the board at the operating point (Dec 2026)
- [ ] Hardware transient tests: Vin and load steps, MPC vs PI
- [ ] Validate the vCs estimate against a measured vCs
- [ ] Constraint handling in the optimisation (iL1 limit), beyond clipping the duty
- [ ] Operation over a range of Vin and load
