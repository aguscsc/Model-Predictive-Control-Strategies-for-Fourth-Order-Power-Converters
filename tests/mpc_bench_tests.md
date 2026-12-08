# SEPIC MPC — bench test procedure

Firmware: `micro/sepic_duty` (Kalman filter + offset-free MPC, 100 kHz).
Design: `sims/sepic/matlab/MPC_vcs.m` → `export_kalman_params.m` → `micro/sepic_duty/mpc_params.h`.
Analysis: `sims/sepic/matlab/kf_replay.m` (set `file = '...'` first, or it takes the newest capture).

Run the tests in order: each one assumes the previous ones passed.

---

## Safety rules (every session)

- **Power order:** LaunchPad (program loaded, duty 0) **first**, then Vin. Shutdown: `off` → duty down in steps → `0` → Vin off → LaunchPad. The gate has no pull-down.
- **Supply current limit about 1.5 A.** This backs up the firmware trips (iL1 > 1.30 A, vo > 26 V).
- **Load ≥ 30 Ω.** Below that, iL1 approaches the 1.35 A end of the sensor/ADC range and the trip fires.
- **Never run without the load connected**: vo rises far above 20 V.
- **Raise the duty in steps** (`30`, `50`, `64`), never 0 → 64 in one go.
- **`on` only at the operating point** (vo > 12 V; normally 64 %, vo ≈ 19–20 V).
- If a FAULT appears: write down the message (it has iL1 and vo at the trip), then fetch the recording if it happened after `on` (Test 4, step 4). Then `clr`.

## Tools

Serial terminal (close it before running the capture script; only one program can use the port):

```bash
/usr/bin/python3 -m serial.tools.miniterm /dev/serial/by-id/*XDS100*-if01-port0 115200
```

Capture (saves `.mat` + `.csv` to `micro/data/noise/`; ~10 s):

```bash
/usr/bin/python3 ~/github/Model-Predictive-Control-Strategies-for-Fourth-Order-Power-Converters/micro/tools/sepic_capture.py --vin 12 --load 40 --note "..."
```

Add `--step` for the duty-step capture. Always give `--vin`, `--load` and a `--note`.

**Triggered capture** (for load and Vin steps, which you cannot time by hand within 20 ms):

```bash
/usr/bin/python3 ~/github/Model-Predictive-Control-Strategies-for-Fourth-Order-Power-Converters/micro/tools/sepic_capture.py --trigger --vin 12 --load 50 --note "MPC load 50->40"
```

It sends `xt`: the board records continuously and, at the first iL1/iL2 jump above 40 mA (`--trigger 25` for 25 mA), keeps ~5 ms before and ~15 ms after it. Apply the perturbation any time after `trigger armed`; the script waits (up to 10 min, Ctrl+C cancels), then fetches and saves it (file ends in `_xt`). `kf_replay` section 6 gives the levels before/after, the vo peak deviation and the recovery time, and plots it against the time from the trigger. In a terminal: `xt` arms (`xt 25` for 25 mA), `xt` again cancels, and `x` fetches after `TRIGGERED`.

**Or the GUI**, which replaces both of the above (it uses the same commands and saves captures the same way):

```bash
/usr/bin/python3 ~/github/Model-Predictive-Control-Strategies-for-Fourth-Order-Power-Converters/micro/tools/sepic_gui.py
```

Port found by id; press Connect. Every command in these tests maps to a button: Ramp to / DUTY 0, MPC on, PI on, Off, Clear fault, Zero currents, Reset filter, Capture / Step capture / Fetch on/pi recording / Arm trigger (with auto-fetch, the triggered capture is fetched and plotted by itself; the dashed line marks the trigger). The Console tab accepts any command. Status and estimates are polled twice a second. Close the GUI (or miniterm) before opening the other.

---

## Test 0 — Build and start-up checks

**Goal:** the right firmware is running, at the right rate.

1. In CCS: Project → Properties → Build → C2000 Compiler → Optimization = **2** (configuration `CPU1_LAUNCHXL_RAM`).
2. If `mpc_params.h` was re-exported: **Project → Clean**, then Build, then Load. (An incremental build does not notice the new header.)
3. The banner must show the `params <date> Ms=…` stamp of the last export, plus the `MPC: 'on' …` line.
4. Scope: PWM on J4-40, timing pin on J4-38, 5 µs/div.
5. Vin on, duty 0, then `z` (zero the current sensors; **after every reset or reload**).
6. Raise to 64 %, wait 2 s, then `r`, wait 5 s, then `k`.

**Pass:**
- the timing pin pulses **once per PWM period** (100 kHz), high about 6 µs;
- `k` shows `ISR takes` ≈ 6 µs **and max < 8.0 µs**;
- `adcTimeouts=0 adcOverflows=0`.

**If it fails:** an ISR above 8 µs, or one pulse every 4 periods, means the optimization is off or the build is stale.

---

## Test 1 — Sensor noise (Rn)

**Goal:** measurement noise for `Rn` in `MPC_vcs.m`.

1. **Duty 0** (Vin on, after `z`): capture, `--note "noise duty 0"`.
2. **64 %**, manual: capture, `--note "noise 64 manual"`.
3. In MATLAB: `meas_noise` (it reads every `.mat` in `micro/data/noise`; move unrelated captures to a subfolder first, so they don't mix in).

**Expected:** about σ 4–5 mA (iL1), 2–3 mA (iL2) and 35–40 mV (vo) while switching. At duty 0, iL1 is quieter (≈ 1 mA): most of iL1's noise comes from the switching.

---

## Test 2 — Kalman filter, observe only

**Goal:** the filter agrees with the converter in steady state.

1. Manual 64 %, `r`, wait 2 s, `k` (3 times, a few seconds apart).
2. Capture, `--note "kalman observe 64"`, then `kf_replay`.

**Pass:**
- *1. firmware vs MATLAB*: all differences ≤ 1e-4 ("the firmware computes the same filter");
- *2. innovations*: |mean| ≪ std, std within ~±30 % of "expected", lag-1 correlation within ±0.2;
- *3. estimates*: ŵ small and steady (|ŵ_iload| < 0.05 A), v̂Cs ≈ Vin.

---

## Test 3 — Duty step, open loop (model validation)

**Goal:** the converter responds to a duty change like the model. This is the test that caught the 25 kHz ISR bug.

1. Manual 64 %, after `z`.
2. Capture with **`--step`**, `--note "step 64 to 62"`. The duty drops 2 % at 5 ms and comes back after the capture.
3. `kf_replay` → section *4. duty step*.

**Pass:**
- **first periods** (k1+1 … k1+4): iL1 about −20, −40, −63, −87 mA; iL2 about −13, −27, −38, −49 mA (±30 %);
- **k1+0 ≈ 0** (the duty change can't show up in the same period);
- **final ratios** measured/model ≈ 0.8–1.0;
- the plot: the same resonance timing as the model (first iL1 dip ~0.3 ms). The real board is more damped.

**Reference (2026-12-04):** −22 / −43 / −63 / −87 mA; ratios 0.83 / 0.81 / 0.86.

---

## Test 4 — MPC switch-on

**Goal:** the MPC takes over without a jump and regulates vo to 20 V.

1. Manual 64 %, then `r`, wait 5 s, then `k`: ISR max < 8 µs.
2. `on`. Expected: `MPC ON …` plus `(recording the first 20 ms …)`.
3. `k` three times: `mode=MPC`, applied duty a little above 64 % (the extra losses), filter values steady, resets=0.
4. Close miniterm and **fetch the recording**: a normal capture (no `--step`), `--note "MPC switch-on"`. The file name ends in `_on`.
5. `kf_replay` → section *5. MPC switch-on recording*.

**Pass:**
- no FAULT;
- duty in the first periods close to the manual duty: no jump to 0.75 or 0.05;
- vo settles at **20.00 V** (the capture mean);
- iL1 never near 1.3 A.

---

## Test 5 — Regulation in steady state (MPC on)

**Goal:** steady-state quality under MPC.

1. MPC on, wait 5 s, `r`, wait 5 s, then `k`.
2. Capture, `--note "MPC steady 40 ohm"`, then `kf_replay`.

**Record:**
- vo mean (target 20.00 V) and vo std;
- duty mean and std (jitter);
- innovations;
- ISR max.

**Pass:** |vo mean − 20| < 0.05 V; duty std < 0.003 (about 1.5 counts); innovations as in Test 2.

---

## Test 6 — Input-voltage change (no Vin sensor: the disturbance estimate must absorb it)

**Goal:** vo stays at 20 V when Vin changes.

1. **Manual reference first:** at 64 % manual, note vo, then change the supply 12 → 13 V slowly and note vo again (it rises by ~1.5–2 V), then go back to 12 V.
2. MPC on (Test 4 conditions). Note `k` (duty, ŵ_vL1).
3. Change the supply **slowly** 12 → 13 V. Wait, `k`, capture `--vin 13 --note "MPC Vin 13"`.
4. 13 → 11 V (slowly), wait, `k`, capture `--vin 11 --note "MPC Vin 11"`.
5. Back to 12 V.

**Pass:**
- vo stays at **20.00 V** at 11, 12 and 13 V;
- the duty drops at 13 V (≈ 0.60) and rises at 11 V (≈ 0.66–0.68);
- ŵ_vL1 changes roughly in proportion to Vin;
- no trip.

**Vin step on the board (triggered capture):** with the controller on, arm the trigger (`--trigger 25`: a Vin step changes iL1 by only ~0.1 A, and slowly if the supply ramps), then switch Vin 12 ↔ 14 V. If it does not fire, lower the level to 15–20 mA. `kf_replay` section 6: vo peak / recovery, and ŵ_vL1 moving.

**Optional — fast Vin step:** if the supply can switch output voltage quickly, scope vo (AC-coupled, 0.5 V/div, single trigger) during a 12 → 13 V step. Simulink without a Vin sensor predicts +1.5 V peak, back within 1 % in ~0.6 ms.

---

## Test 7 — Load step

**Goal:** offset-free rejection of a load change (the main MPC result).

Setup: 40 Ω load plus a switchable parallel resistor (e.g. 120 Ω, giving 40 → 30 Ω; keep the result ≥ 30 Ω). A switch or relay with low bounce is best.

1. **Manual reference:** at 64 % manual, note vo with 40 Ω, then with 30 Ω (vo drops and stays lower), then switch back.
2. MPC on, `r`, wait 5 s, then `k`: note ŵ_iload.
3. **Scope** vo (AC-coupled, 0.5 V/div, 0.5 ms/div, single trigger on the falling edge) and switch the load 40 → 30 Ω.
4. `k`: ŵ_iload should have moved by about +0.17 A. Capture `--load 30 --note "MPC after load step"`.
   - **Board view of the step:** arm the trigger first (`--trigger`, or Arm trigger in the GUI), then switch the load. The capture shows iL1, iL2, the duty and ŵ_iload through the step; `kf_replay` section 6 gives the vo dip and recovery time. Do both directions.
5. Scope again for 30 → 40 Ω, then `k`.

**Pass:**
- after each step vo returns to **20.00 V** (no offset);
- dip/overshoot about 1 V, back within 1 % in ~1–2 ms (Simulink: −1.06 V, 0.96 ms);
- ŵ_iload follows the load;
- no trip.

**Compare** with the manual reference: there, vo stays low after the step.

---

## Test 8 — PI baseline (comparison)

**Goal:** the same experiments as Tests 4–7 with the PI, so both controllers are compared under identical conditions: same firmware, sampling, one-period delay, duty limits, trips and load.

PI: `pidtune` on the plant with the one-period delay (100 Hz crossover, Ms 1.52), forward Euler, clamping anti-windup. `e = 20 V − vo`, `d = D0 + Kp·e + I`. The gains are generated into `mpc_params.h` together with the MPC.

1. **Switch-on:** manual 64 %, `r`, wait 5 s, `k`, then `pi`. Expected: `PI ON …` plus the recording message.
   - `k`: `mode=PI`, vo settling at 20.00 V (slower than the MPC).
   - Fetch the recording (normal capture, `--note "PI switch-on"`; the file ends in `_pi`), then `kf_replay`, section 5.
2. **Steady state:** as Test 5, with the PI.
3. **Vin change:** as Test 6, with the PI.
4. **Load step:** as Test 7, with the PI. Use **the same scope settings** as for the MPC, so the traces can be overlaid.
5. **A/B on the spot:** with one controller running, typing the other's command (`on` ↔ `pi`) switches directly (bumpless). This is useful for doing the load steps for both controllers back to back.
6. **Duty dither A/B (from 2026-12-08):** the PWM has 500 steps (0.2 % duty ≈ 0.18 V of vo), and the duty for 20 V lies between two of them. Without help the PI hunts between two counts and that square wave excites the 0.93 kHz resonance: a ~1 V p-p limit cycle (seen 2026-12-07). The firmware now carries the rounding error of the controller duty to the next period (`dith`, ON at reset; GUI button "Duty dither"). With PI on at the operating point:
   - `x` with dither ON, then `dith` (OFF), wait 1 s, `x`, then `dith` again (back ON). Note "dither on/off" in each capture's note.
   - **Pass:** with dither ON the 900 Hz oscillation is gone (vo std close to the MPC's, ~40–50 mV with the spikes); OFF it comes back. The MPC should look the same either way.
   - Simulation (linear model + the board's quantiser + measured noise): PI vo std 189 mV without, 8.6 mV with; MPC 9.8 / 10.0 mV.

**Expected (Simulink / linear model):**

| | MPC | PI |
|---|---|---|
| Vin +2 V step: peak / settle | +1.5 V / ~0.6 ms (no Vin sensor) | +5.2 V / ~5 ms |
| load 40 → 30 Ω: dip / settle | −1.06 V / ~1 ms | −1.08 V / ~2 ms |

The PI is slower and rings at the 0.93 kHz resonance, which a vo-only PI cannot damp. That difference is the thesis comparison.

---

## Test 9 — Mode handling

**Goal:** the operator commands behave as specified.

| Action | Expected |
|---|---|
| `on` at duty 0 or vo < 12 V | `refused: vo must be above 12 V …` |
| `on` while on | `MPC is already on` |
| `pi` while the PI is on | `PI is already on` |
| `pi` while the MPC is on (or `on` while the PI is on) | switches controller directly, no duty jump |
| `off` while either is on | `controller OFF, holding duty = …` (the duty does not jump) |
| typing `60` while either is on | `controller OFF (manual duty)`, duty 60 % |
| `z` while on | `only in manual mode at duty 0` |
| `xs` while on | refused (manual mode only) |

---

## Test status (2026-12-08)

| Test | Status | Evidence / what is missing |
|---|---|---|
| 0 Build and start-up | ✓ done | -O2 build, ISR 5.9–6.9 µs every period, max < 8 µs, 0 ADC errors in every capture since 2026-12-04 night (not logged as its own row) |
| 1 Sensor noise | ◐ partial | duty-0 noise only from the old -O off build (`190701`); redo duty 0 and 64 % with the current build, then `meas_noise` |
| 2 Kalman observe-only | ◐ partial | firmware = MATLAB replay (~6e-5) in every capture; innovations OK for iL1/iL2, vo 2× expected (spikes). No dedicated observe-only capture with the current build (manual `220120` could serve) |
| 3 Open-loop duty step | ✓ done | `204321_xs`: first periods −22/−43/−63/−87 mA vs model, ratios 0.81–0.86 |
| 4 MPC switch-on | ✓ done | 4 runs 12-07 + 3 runs 12-08: 0.5 ms to 19.8 V, iL1 peak ≤ 1.06 A, no fault |
| 5 MPC steady state | ◐ borderline | vo mean 20.00 V ✓; **duty std 0.0032 (1.6 counts) > 0.003 limit** (spikes kick the duty); vo innovations 2× expected (spikes). Spike rejection would fix both |
| 6 Vin change | ✗ not done on the board | slow 11/12/13 V steady test not done; fast 12 ↔ 14 V steps only on the scope (MPC no visible change, PI ~1 V dip). Missing: triggered board captures (`xt 25`), MPC and PI |
| 7 Load step | ◐ partial | MPC 50 → 40 Ω ×3 (−0.45…−0.55 V, 1.5–1.8 ms, offset-free, ŵ_iload tracks) ✓. Missing: 40 → 50 Ω (MOSFET turns off slowly: fix the gate drive), manual (open-loop) reference step |
| 8 PI baseline | ◐ partial | switch-on ✓, steady state ✓, load step 50 → 40 ✓ (with and without dither), dither A/B ✓. Missing: Vin step on the board, 40 → 50 Ω, on ↔ pi switching check |
| 9 Mode handling | ✗ not done as a test | refusals (ISR, vo < 12 V), FAULT and `clr` were seen during the sessions but the table was not run through and logged |

Next lab session, in order: fix and check the vo divider wiring; `z`; Test 1 (duty 0 and 64 %); Test 6 (MPC and PI, `xt 25`, 12 ↔ 14 V); Test 7/8 40 → 50 Ω (gate switched between 5 V and source); Test 9 table; optionally the duty-kick ring-down test.

## Results log

Fill one row per capture (date, file, conditions, key numbers, pass/fail).

| Date | Test | File | Vin / R / duty | Key numbers | Pass |
|---|---|---|---|---|---|
| 2026-12-04 | 3 | `2026-12-04_204321_d0p640_Vin12_R40_xs.mat` | 12 V / 40 Ω / 64→62 % | iL1 −22/−43/−63/−87 mA; ratios 0.83/0.81/0.86 | ✓ |
| 2026-12-04 | 4 | (recording not fetched) | 12 V / 40 Ω / 64 % | MPC on without trip | ✓ |
| 2026-12-07 | 4 | `2026-12-07_215657_d0p600_Vin12_R40_on.mat` | 12 V / **50 Ω** / 60 % → MPC | from 16.97 V: duty at 0.75 for 2 periods, dips to 0.52; vo at 20 V in ~0.5 ms, no overshoot; iL1 peak 0.91 A | ✓ |
| 2026-12-07 | 4 | `2026-12-07_220004_d0p638_Vin12_R40_on.mat` | 12 V / **50 Ω** / 63.8 % → MPC | switched on at the operating point: traces flat (bumpless) | ✓ |
| 2026-12-07 | 4 | `2026-12-07_220031_…_on.mat`, `2026-12-07_220106_…_on.mat` | 12 V / 40 Ω / 60 % → MPC | from 16.9 V: vo at 20 V in ~0.5 ms, no overshoot; iL1 peak 1.09 A (trip 1.30 A); the two runs repeat closely | ✓ |
| 2026-12-07 | 5 | same `_on` files, last 10 ms | 50 Ω and 40 Ω, MPC | vo mean 20.000 V at both loads, std 38–48 mV; duty 0.6388 (50 Ω) vs 0.6402 (40 Ω); ŵ_iload −0.118 → +0.014 A (Δ 0.132 A vs measured ΔiL2 0.137 A): offset-free | ✓ |
| 2026-12-07 | 8 | `2026-12-07_215737_d0p634_Vin12_R40_pi.mat` | 12 V / **50 Ω** / 63.4 % → PI | bumpless start (19.6 V), but a **900 Hz oscillation** builds from ~6 ms: vo ~1 V p-p, iL1 0.13 A p-p, duty only ±0.001; vo std 189 mV vs MPC ~45 mV | ✗ (to investigate) |
| 2026-12-07 | 6 | scope `tests/-2V.PNG`, `tests/STEp2V.PNG` | Vin 14 → 12 V (`-2V`), 12 → 14 V (`STEp2V`), 2 series supplies / 50 Ω / MPC | no visible vo change at the step (cursor Δ 24 mV, below the background ripple) | ✓ |
| 2026-12-07 | 6/8 | scope `tests/PI_2VA.PNG`, `tests/PI_2VT.PNG`, `tests/PI.PNG` | Vin 14 → 12 V (`PI_2VA/T`), 12 → 14 V (`PI`) / PI | 14 → 12 V: vo dips ~0.9–1.2 V ~20 ms after the step, recovers in ~100–150 ms; 12 → 14 V: vo rises ≥ 0.5 V (clipped), ~150 ms back; 900 Hz band visible after the step | — (baseline; MPC ≥ 10× smaller deviation) |
| 2026-12-07 | 7/8 | scope `tests/PIc.PNG`, `tests/PIC2.PNG` | load 50 ↔ 40 Ω (MOSFET) / PI | taken at 1 kSa/s: the 900 Hz oscillation aliases, vo shape not readable; CH2 (50 mV/div) unidentified. **Redo** at ≥ 50 kSa/s, and with MPC | redo |
| 2026-12-08 | 7 | `2026-12-08_161253_d0p632_Vin12_R40_xt.mat` (triggered) | 12 V / 50 → 40 Ω / MPC | first `xt` capture: firmware = MATLAB replay; vo dip −0.55 V, back within 50 mV in 1.5 ms, final 20.000 V (offset-free); ŵ_iload +0.129 A vs ΔiL2 +0.134 A. The duty first **drops** (−0.0024) for ~0.5 ms: the current feedback resists the current rise until ŵ_iload converges | ✓ |
| 2026-12-08 | 8 | `2026-12-08_163245_d0p600_Vin12_R40_pi.mat` | 12 V / 40 Ω / 60 % → PI, dither ON | bumpless; 19.8 V reached after 4.6 ms (MPC: 0.52 ms) | ✓ |
| 2026-12-08 | 8 | `2026-12-08_163245_…_pi.mat` vs `2026-12-08_163627_d0p600_Vin12_R40_pi.mat` (last 10 ms) | 12 V / 40 Ω / PI, dither ON vs OFF | ON: vo std 13.5 mV (0.2 ms mean), 900 Hz line 9 mV, iL1 5 mA p-p, CMPA 317/318 toggling every period. OFF: 136 mV, 187 mV, 91 mA p-p, CMPA 318/319 hunting at ~0.9 kHz. **Limit cycle = duty quantisation, fixed by the dither.** Plot `micro/data/plots/2026-12-08_pi_dither_on_off.png` | ✓ |
| 2026-12-08 | 7/8 | `2026-12-08_163312_d0p634_Vin12_R40_xt.mat` | 12 V / 50 → 40 Ω / PI, dither ON | vo dip −0.24 V, back within 50 mV in 2.0 ms, offset-free; duty creeps +0.0018 | ✓ |
| 2026-12-08 | 7/8 | `2026-12-08_164226_d0p632_Vin12_R40_xt.mat` | 12 V / 50 → 40 Ω / PI, dither OFF (`xt 80`-style arming) | limit cycle (~±0.1 V) before the step; dip ≈ −0.20 V, ~1.2 ms. After the step the needed duty happens to sit on a count (317) and the hunting stops: luck of the operating point, not a fix | — |
| 2026-12-08 | — | `2026-12-08_163639_d0p634_Vin12_R40_xt.mat` | 12 V / 50 Ω / PI, dither OFF | not a step: the limit cycle (±50 mA on iL1) fired the 40 mA trigger. Steady-state record: 889 Hz line 281 mV at 50 Ω | — |
| 2026-12-08 | — | `2026-12-08_165246_d0p608_Vin12_R40_xt.mat`, `2026-12-08_165641_d0p606_Vin12_R40_xt.mat` | 12 V / 50 → 40 Ω / MPC | **INVALID — discard.** The vo measurement read ~12 % high (real vo ≈ 17.8 V while the board read 20.0 V): duty 0.611, currents −0.15/−0.05 A, ŵ_vL1 +1.3 V, and Pout/Pin = 1.06 at 20 V (0.94 at 17.8 V). Cleared by itself by 17:02. Suspect an intermittent contact in the vo divider (194 Ω bottom resistor / its ground / J3-25). Plot `micro/data/plots/2026-12-08_vo_sensor_fault.png` | ✗ |
| 2026-12-08 | 7 | `2026-12-08_170235_d0p632_Vin12_R40_xt.mat` | 12 V / 50 → 40 Ω / MPC (zeroed, new firmware) | normal again: vo dip −0.45 V, back within 50 mV in 1.7 ms, offset-free (16:12 run: −0.55 V / 1.5 ms) | ✓ |
| 2026-11-23 | 1 | `2026-11-23_192659_d0p638.mat` | 12 V / 40 Ω / 63.8 % manual (pre-Kalman firmware) | first noise capture: iL1 4.1 mA, iL2 2.6 mA std; vo channel saturated in places (std meaningless) | — (history) |
| 2026-12-04 | 1 | `2026-12-04_190701_d0p000_Vin12_R40.mat` | 12 V / 40 Ω / duty 0 | sensor noise at 0 A: iL1 1.7 mA, iL2 2.3 mA, vo 19.6 mV std. **-O off build** (ISR every 4th period, ~7300 ADC errors): noise only | — (history) |
| 2026-12-04 | 2 | `2026-12-04_190845_d0p640_Vin12_R40.mat` | 12 V / 40 Ω / 64 % manual, Kalman observe-only | iL1 4.0 mA, iL2 2.9 mA, vo 30.6 mV std; same -O off build: **not valid for the filter check** | ✗ (25 kHz ISR) |
| 2026-12-04 | 3 | `2026-12-04_195701_d0p640_Vin12_R40.mat`, `2026-12-04_195925_d0p640_Vin12_R40_xs.mat` | 12 V / 40 Ω / 64 → 62 % | first step captures, **invalid**: the ISR ran at 25 kHz (-O off), so the step looked 4x too fast (root cause of the first MPC trips). Superseded by `204321_xs` | ✗ |
| 2026-12-07 | 3/5 | `2026-12-07_220120_d0p600_Vin12_R40.mat` | 12 V / 40 Ω / 60 % manual | open-loop reference: vo 16.96 V (no regulation), iL1 0.648 A, iL2 0.435 A; vo single-sample spikes up to ±1 V | — (reference) |
| 2026-12-08 | 4 | `2026-12-08_154924_d0p600_Vin12_R40_on.mat`, `2026-12-08_155318_…_on.mat`, `2026-12-08_160850_…_on.mat` | 12 V / 40 Ω / 60 % → MPC (zeroed) | three switch-ons: 19.8 V after 0.51 / 0.52 / 0.51 ms, iL1 peak 1.04 / 1.06 / 1.03 A (trip 1.30 A), final duty 0.634–0.635: **repeatable**. `155318` is the MPC column of the final comparison | ✓ |
| 2026-12-08 | 5 | `2026-12-08_155349_d0p638_Vin12_R40.mat` | 12 V / 40 Ω / MPC | steady state: vo 19.999 V, iL1 0.883 A, iL2 0.504 A, duty 0.6357; vo std 94 mV incl. single-sample spikes up to ±1.7 V that kick the duty for one period (spike rejection still open) | ✓ |
| 2026-12-08 | 7 | `2026-12-08_161843_d0p632_Vin12_R40_xt.mat` | 12 V / 50 → 40 Ω / MPC (not zeroed) | second MPC load step: dip −0.47 V, back within 50 mV in 1.8 ms, offset +1 mV (repeat of `161253`: −0.55 V / 1.5 ms; `170235`: −0.45 V / 1.7 ms) | ✓ |
| 2026-12-08 | 5 | `2026-12-08_161303_d0p636_Vin12_R40.mat` | 12 V / 40 Ω / MPC (not zeroed) | plain `x` 10 s after the first load step: steady at 40 Ω, vo 20.001 V, duty 0.6368 | ✓ |
| | | | | | |

**Scope pictures not in the rows above** (`tests/`): `C50/C80/C100.PNG` (iL1/iL2 INA outputs), `Vcs50/80/100.PNG`, `Vo.PNG`, `Vo50/Vo80.PNG` are steady-state ripple close-ups whose conditions (50/80/100) were not recorded; `Timmin6.PNG` is a timing-pin shot (PWM vs ISR pin). Kept for reference, not used in the analysis.

**Final comparison 2026-12-08** (plot `micro/data/plots/2026-12-08_final_mpc_vs_pi_vs_pidith.png`; all currents with one zero, iL1 offset 1.61203, iL2 −1.606927):

| | MPC | PI (no dither) | PI + dither |
|---|---|---|---|
| switch-on 17 → 19.8 V | **0.52 ms** | 4.3 ms | 4.6 ms |
| switch-on iL1 peak | 1.00 A | 0.87 A | 0.86 A |
| steady vo std (0.2 ms mean) | 29 mV | 136 mV | **13.5 mV** |
| steady 900 Hz line on vo | 16 mV | **195 mV** | 9 mV |
| steady iL1 p-p (0.2 ms mean) | 22 mA | 91 mA | **5 mA** |
| load step 50 → 40 Ω: vo dip | −0.45 V (−0.55 V at 16:12) | −0.20 V | −0.24 V |
| load step: back within 50 mV | 1.7 ms (1.5 ms) | 1.2 ms | 2.0 ms |
| offset after the step | 0 | 0 | 0 |
| files | `155318_on`, `170235_xt` | `163627_pi`, `164226_xt` | `163245_pi`, `163312_xt` |

Notes for 2026-12-08:
- Comparison plot of the three load steps: `micro/data/plots/2026-12-08_load_step_mpc_vs_pi.png`.
- **Load step 50 → 40 Ω is mostly passive** on this plant: the steady duty changes by only ~0.002, so a slow PI barely acts and the currents rise by themselves. The MPC's larger dip (−0.55 vs −0.24 V) comes from its current feedback pushing the duty the wrong way until ŵ_iload has converged (~1 ms); it then recovers faster (1.5 vs 2.0 ms). Knob: the w_iload entry of Qn in `MPC_vcs.m` (faster estimate, at a cost in Ms).
- 40 → 50 Ω never triggered: the MOSFET gate (supply switched off, 10 kΩ pull-down) most likely turns off over seconds; the trigger ignores changes slower than ~50 ms. Switch the gate between 5 V and source instead.
- With dither OFF, arm with ≥ 80 mA (`xt 80`): the limit cycle alone swings iL1 by ±50 mA.

Notes for 2026-12-07:
- The file names all say `R40` (the GUI's load field, not measured). The loads above come from the mean iL2 (= output current): 0.378 A → ~53 Ω (50 Ω + wiring), 0.515 A → ~39 Ω.
- None of the board captures contains a load edge (they were switched between captures). Next time: a 10–20 Hz square wave on the MOSFET gate, then several `x` captures (the first `x` after `on`/`pi` sends the held switch-on recording).
- Vin steps were 12 ↔ 14 V; load steps 50 ↔ 40 Ω.
- Bench supplies switch Vin over milliseconds, not instantly, so the deviations are smaller than the sharp-step predictions in the Test 8 table (MPC +1.5 V, PI +5.2 V); compare MPC and PI with each other, not with that table.
- Scope channels for the Vin pictures: CH1 = vo (200 mV/div, DC), CH2 = Vin (5 V/div). The scope reads vo ~0.1 V high (20.1 V vs the board's 20.000 V).
- **Unexplained:** spikes on vo and Vin *at the same instant*, every ~60–130 ms, with a slow sawtooth on vo between them. Likely the series supplies or ground/probe pickup, not the controller. Check with one supply only, same timebase, MPC on.
- Board plots: `micro/data/plots/2026-12-07_switchon_full.png`, `…_switchon_first2ms.png`.
- Load-test MOSFET (IRLZ44N): needs a 10 kΩ gate–source pull-down, otherwise the gate floats and the MOSFET stays on.

---

## Known limits / open items

- **iL1 range:** the sensor/ADC ends at +1.35 A, so the usable load is ≥ ~30 Ω.
- **The board's iL1 reads ~0.8 A at 64 % while the supply shows ~1.0 A:** unexplained (shunt value, or other loads on the supply).
- **vo has switching spikes** (~3 % of samples, up to 0.4 V). They nudge ŵ_iload slightly; spike rejection is not implemented yet.
- **`z` is lost at every reset:** auto-zero at boot is not implemented yet.
- **Very light loads** (≫ 100 Ω) can reach discontinuous conduction, where the model is invalid: untested.
- **A capture covers only 20 ms.** Use the triggered capture (`xt`, from 2026-12-08) for load and Vin steps; the scope still gives the longer view (e.g. the PI's ~150 ms recovery, which a 20 ms window cannot hold).
- **PI oscillates at ~900 Hz** (2026-12-07): **cause found 2026-12-08: duty quantisation limit cycle.** The PI's CMPA only took 319/320, toggling every ~0.56 ms (half the 900 Hz period); the linear model with the same quantiser reproduces it (vo std 189 mV, as on the board). Fix: error-feedback dither on the controller duty (`dith`). To verify on the board (Test 8 step 6).
- **Periodic spikes on vo and Vin together** (every ~60–130 ms) in the series-supply setup: source not identified yet.
