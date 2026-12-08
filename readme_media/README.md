# README figures — SEPIC with offset-free MPC on a C2000 DSP

Copies of the figures used in the top-level README and for presentations (the originals stay where they are). SEPIC 12 V → 20 V, 10 W, 100 kHz;
offset-free MPC with a 7-state Kalman filter (no vCs sensor) running every PWM
period on a TI F28379D LaunchPad, compared with a PI.

| File | What it shows | Original |
|---|---|---|
| 03_sim_mpc_vs_pi.png | Simulink: MPC vs PI, start-up, Vin step, load step | `sims/sepic/matlab/documentation/figures/pi_vs_mpc.png` |
| 04_sim_startup_modes.png | Simulink: start-up strategies from 0 V | `sims/sepic/matlab/documentation/figures/startup_modes.png` |
| 05_board_mpc_vs_pi_vs_pidither.png | **Board:** switch-on, steady state and load step for MPC, PI and PI + duty dither | `micro/data/plots/2026-12-08_final_mpc_vs_pi_vs_pidith.png` |
| 06_board_currents_mpc_vs_pi.png | **Board:** iL1 and iL2, steady state and load step, all three controllers | `micro/data/plots/2026-12-08_final_currents.png` |
| 07_board_pi_dither_on_off.png | **Board:** PI duty-quantisation limit cycle (900 Hz) and its fix by error-feedback dither | `micro/data/plots/2026-12-08_pi_dither_on_off.png` |
| 08_board_mpc_load_step_kalman.png | **Board:** MPC load step 50 → 40 Ω caught by the triggered capture, with the Kalman disturbance estimates | `micro/data/plots/2026-12-08_161253_xt.png` |
| 09_board_mpc_switchon_repeatability.png | **Board:** several MPC switch-ons overlaid (first 2 ms): 17 → 20 V in ~0.5 ms, repeatable | `micro/data/plots/2026-12-07_switchon_first2ms.png` |
| 10_scope_mpc_vin_step.png | **Scope:** Vin 14 → 12 V with the MPC: no visible change on vo | `tests/-2V.PNG` |
| 11_scope_pi_vin_step.png | **Scope:** the same Vin step with the PI: vo dips ~1 V, ~150 ms recovery | `tests/PI_2VA.PNG` |
| 12_model_openloop_step_fit.png | Model vs board, open-loop duty step: design model and the model with parasitics fitted to the board | `sims/sepic/matlab/documentation/figures/sepic_lab_openloop_step.png` |
| 13_model_switchon_board_vs_model.png | Board switch-on vs the same controller simulated on the design and fitted models | `sims/sepic/matlab/documentation/figures/sepic_lab_switchon_board_vs_model.png` |
| 14_model_disturbance_steps.png | Simulated Vin and load steps, PI vs MPC, on the design and the fitted plant | `sims/sepic/matlab/documentation/figures/sepic_lab_disturbance_steps.png` |
| 15_model_parasitic_sweep.png | Robustness and damping vs parasitic resistance: the PI relies on the circuit's losses, the MPC does not | `sims/sepic/matlab/documentation/figures/sepic_lab_parasitic_sweep.png` |
| 16_board_load_step_vo.png | **Board:** vo, iL2 and duty through the load step 50 → 40 Ω for MPC and PI (with and without dither) | `micro/data/plots/2026-12-08_load_step_mpc_vs_pi.png` |

Notes
- 03 and 04 are from the Simulink model of 2026-11-30 (before the hardware work).
- 05/06/16: the load-step column mixes runs taken ~30 min apart; compare shapes, not absolute levels.
- 10/11: scope CH1 = vo (200 mV/div, DC, offset), CH2 = Vin (5 V/div). Bench supplies switch Vin over milliseconds.
- 12–15 come from `sims/sepic/matlab/sepic_lab.m` (analysis only).
