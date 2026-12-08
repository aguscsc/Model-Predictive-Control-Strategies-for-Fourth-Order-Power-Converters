 %% MPC for the NON-IDEAL SEPIC
% Same MPC structure as sepic_mpc_sim.m (dense QP, deviation coordinates,
% Bryson weights + internal-mode term, adaptive reference), but the
% prediction model and the plant include the converter parasitics.
%
% States:  x = [iL1; iL2; vCs; vCo]   (vCs, vCo = voltages on the ideal
%          capacitance, i.e. behind the ESR; vo is an output, not a state)
% Inputs:  u = [Vin; Vf]               (Vf enters as a constant source)
% Current directions follow the ideal model: iL1 into the switch node,
% iL2 from ground up through L2 into the diode node.
% CCM is assumed throughout (both in the model and in the plant).
%
% Offset-free MPC (use_offset_free = true):
% The prediction model works in coordinates relative to the Vin-scheduled
% reference, e = x - x_ref(Vin), ue = d - D_ref(Vin), and is augmented
% with a constant disturbance w (one component per state):
%     e(k+1) = Ad*e(k) + Bu*ue(k) + w,      w(k+1) = w(k)
% Because all four states are measured, w is estimated from the one-step
% prediction error, low-pass filtered. Everything the model gets wrong
% (load changes, parasitic mismatch, switching ripple, linearisation)
% ends up in w_hat. A target calculation then finds the steady state
% (es, us) that gives vo = Vo despite w_hat, and the QP regulates to it.
%
% Terminal cost (use_terminal_cost = true):
% The last predicted state is weighted with P = idare(Ad, Bu, Q, Rw), the
% infinite-horizon LQR cost-to-go, instead of Q. The finite horizon then
% behaves like an infinite one (unconstrained MPC == LQR when Nu = Np), so
% the tuning no longer depends on Np and Np/Nu can be shortened.
%
% Computation delay (ctrl_delay = 1):
% On the DSP the duty computed from the samples at k is loaded at k+1. The
% plant simulation applies that delay to every controller. The MPC
% compensates it by predicting x(k+1) with the model before solving.
%
% Tuning aids:
%  - Closed-loop pole report: while no constraint is active the MPC is the
%    linear law du = -K*dx (K = first row of H\Fgain), so the closed-loop
%    matrix (including the delay) gives frequency/damping of every mode,
%    labelled by mode shape.
%  - Weight sweep (run_sweep = true): internal-mode tolerance x duty
%    tolerance. Every point gets its closed-loop poles and the Vin-step +
%    load-step test; the best point is the lowest vo IAE among those whose
%    oscillatory modes all have zeta >= sweep.zeta_min.
%  - Horizon study (run_horizon = true): closed-loop damping over an
%    Np x Nu grid (with/without terminal cost), and a duty-saturating
%    stress step solved with quadprog for short horizons vs a long one.
%  - Baseline comparison (run_compare = true): the MPC against a vo-only PI
%    and a cascaded PI (inner iL1 loop, outer vo loop). Each PI is tuned
%    automatically to the highest crossover that still meets the phase- and
%    gain-margin limits in pi_opt, on the same plant, with the same delay,
%    feedforward and step test.
clear;
clc;

%% ===================== PARAMETERS (edit here) ==========================
% --- Operating point ---
P    = 10;          % W, nominal output power
Vo   = 20;          % V, output voltage reference
Vin  = 12;          % V, nominal input voltage
R    = Vo^2/P;      % ohm, load (40 ohm)

% --- Reactive components ---
L1 = 320e-6;        % H
L2 = 460e-6;        % H
Cs = 4.7e-6;        % F, coupling capacitor
Co = 20e-6;         % F, output capacitor

% --- Parasitics ---
rL1    = 0.8;      % ohm, L1 winding DCR (~1.48 m of 0.404 mm Cu)
rL2    = 0.25;      % ohm, L2 winding DCR
Rsh1   = 0.05;      % ohm, current-sense shunt in series with L1 (0 if none)
Rsh2   = 0.05;      % ohm, current-sense shunt in series with L2 (0 if none)
rCs    = 0.01;      % ohm, ESR of Cs
rCo    = 0.01;      % ohm, ESR of Co
Rds_on = 17.5e-3;   % ohm, MOSFET on-resistance (IRFZ44N)
Vf     = 0.7;       % V,   diode forward-voltage (threshold part)
Rd     = 0.03;      % ohm, diode dynamic resistance

% --- Sampling ---
Ts = 10e-6;         % s, control period = switching period
ctrl_delay = 1;     % 1 = duty computed at sample k is applied at k+1 (DSP), 0 = ideal

% --- MPC horizon ---
Np = 10;            % prediction horizon (samples)
Nu = 3;             % control horizon (Nu <= Np; moves after Nu are held)
                    % Chosen 2026-11-12 from the horizon study (run_horizon):
                    % with the terminal cost the unconstrained gain is within
                    % 0.4 % of the LQR (same damping, 0.361), so the weights
                    % tuned with Nu = Np keep their meaning. On the dmax
                    % stress step it stays within 0.13 V of Np = Nu = 100.
                    % 3 decision variables -> small box QP, feasible on the DSP.
                    % Alternatives: Np = Nu = 10 (closer to the long horizon,
                    % 10 variables), Np = 3 / Nu = 1 (QP = clamp, but a softer
                    % gain, so the weights would need re-tuning).
use_terminal_cost = true;   % true = P from idare on the last predicted state

% --- MPC weights (Bryson tolerances) ---
tol.diL1  = 0.10;   % fraction of nominal iL1
tol.diL2  = 0.10;   % fraction of nominal iL2
tol.dvCs  = 0.5;    % V
tol.dvo   = 0.05;   % V  (keep fixed: sets the overall scale of the cost)
tol.dmode = 0.0118; % A, tolerance on the internal-mode imbalance iL1 - iL2 (11.8 mA).
                    % From the dmode x dd sweep (2026-11-12): the lowest vo IAE
                    % with every oscillatory mode at zeta >= 0.3 (gets 0.36).
tol.w_mode = 1;     % 1 = internal-mode term on, 0 = off
tol.dd    = 0.2;    % duty-cycle deviation tolerance. Nearly irrelevant once the
                    % delay is modelled (0.01-0.2 changes results a few %); 0.2
                    % was the sweep's best.
tol.ddu   = Inf;    % duty-RATE tolerance per sample (Inf = off); penalizes
                    % (d(k) - d(k-1))^2. Tested 2026-11-12 (alpha = 0.05,
                    % dmode = 0.0118, dd = 0.2): every finite value made the
                    % Vin-step vo peak WORSE (0.43 V at Inf, 0.45 V at 0.05,
                    % 0.54 V at 0.01, 0.77 V at 0.002) and the load step too.
                    % It lowers duty activity (0.67 -> 0.38), so it can still
                    % help with noise on hardware.

% --- Offset-free (disturbance estimator + target calculation) ---
use_offset_free = true;   % false = plain MPC (offset under load changes)
beta_w          = 0.05;   % disturbance estimator filter coefficient per sample
                          % (time constant ~ Ts/beta_w; larger = faster, noisier)
use_vin_ff      = false;  % true = MPC prediction includes the measured Vin as a known
                          % disturbance, Bv*(vin_meas - vin_filt), held over the horizon.
                          % Tested 2026-11-12 (Vin 12->14 V step, averaged plant): it makes
                          % the Vin-step vo peak WORSE (0.74 V vs 0.43 V at alpha = 0.05)
                          % and triples duty activity. The target jumps at once and the
                          % MPC chases it, and the RHP zero kicks vo. The slow Vin filter
                          % works as a reference smoother, which is what helps.

% --- Constraints ---
dmin = 0.05;
dmax = 0.75;

% --- Reference generator ---
alpha      = 0.05;  % Vin low-pass filter coefficient (tau ~ Ts/alpha = 0.2 ms).
                    % 0.01 (1 ms) made the reference lag vCs ~ Vin; tested
                    % 0.01-1: 0.05 gives the MPC its smallest Vin-step peak
Vin_lut    = 8:0.05:16;  % Vin grid for the steady-state reference table

% --- Simulation ---
Tsim         = 10e-3;               % s
t_vin_step   = 3e-3;                % s, time of the Vin step
Vin_step     = 14;                  % V, Vin after the step
t_load_step  = 6e-3;                % s, time of the load step (Inf = no step)
R_step       = 30;                  % ohm, load after the step
x0_kick      = [0; 0; 0; 0];        % initial deviation from the operating point
use_mpc      = true;                % false = open loop (d held at nominal)
plant_model  = 'averaged';          % 'averaged' or 'switched' (on/off sub-intervals)
compare_ideal = false;              % Bode plot of ideal vs non-ideal d -> vo
vo_band      = 0.1;                 % V, settling band around Vo for the metrics

% --- Weight sweep: internal-mode tolerance x duty tolerance ---
% (iL1/iL2/vCs tolerances stay at the tol.* values: an earlier sweep showed
%  they barely change the result)
run_sweep        = false;           % true = run the sweep after the nominal sim
sweep.dmode      = logspace(-3, -0.5, 8);              % A, internal-mode tolerance
sweep.dd         = [0.01 0.02 0.03 0.05 0.08 0.12 0.2]; % duty tolerance
sweep.zeta_min   = 0.3;             % every oscillatory closed-loop mode must reach this
sweep.use_qp     = false;           % false = unconstrained law + clipping (fast)
                                    % true  = quadprog every sample (exact, slow)
sweep.plant      = 'averaged';      % plant used in the sweep
sweep.adopt_best = true;            % use the best feasible point in the comparison

% --- Baseline comparison: MPC vs vo-only PI vs cascaded PI ---
run_compare       = true;          % true = tune the PIs and run all controllers
pi_opt.pm_min     = 45;             % deg, minimum phase margin
pi_opt.gm_min_db  = 6;              % dB, minimum gain margin
pi_opt.zero_ratio = 5;              % PI zero placed at crossover / zero_ratio
pi_opt.fc_grid    = logspace(1, log10(2e4), 300);  % Hz, crossover candidates

% --- Horizon study (run_horizon = true) ---
% Part 1, linear: closed-loop poles for every (Np, Nu), with and without the
%   terminal cost. With the terminal cost and Nu = Np the unconstrained MPC
%   is exactly the LQR, so Np only matters through Nu < Np and constraints.
% Part 2, constrained: a step that drives the duty into dmax, solved with
%   quadprog, compared against a long-horizon reference and against the
%   plain LQR law with clipping (no QP at all).
run_horizon  = false;
hz.Np        = [1 2 3 5 10 20 50 100 300];  % linear part
hz.Nu        = [1 2 3 5 10];                % plus Nu = Np
hz.tc        = [1 0];                       % with / without terminal cost
hz.Np_qp     = [3 5 10 20 50];              % constrained part (quadprog)
hz.Nu_qp     = [1 2 3 5];                   % plus Nu = Np when Np <= 20
hz.ref_N     = 100;                         % long-horizon reference, Np = Nu
hz.Tsim      = 8e-3;                        % s
hz.t_vin     = 2e-3;   hz.Vin_step = 9.5;   % Vin 12 -> 9.5 V (D_ss 0.713)
hz.t_load    = 5e-3;   hz.R_step   = 25;    % load 40 -> 25 ohm (D_ss 0.736, dmax 0.75)

%% Pack parameters
par = struct('L1',L1,'L2',L2,'Cs',Cs,'Co',Co,'R',R, ...
             'rL1',rL1+Rsh1,'rL2',rL2+Rsh2,'rCs',rCs,'rCo',rCo, ...
             'Rds',Rds_on,'Vf',Vf,'Rd',Rd);
[A1, B1, C1, A2, B2, C2] = sepic_switched_matrices(par);

%% Non-ideal operating point: find D that gives vo = Vo at Vin
[D_nom, x_nom] = sepic_operating_point(A1,B1,C1,A2,B2,C2, Vin, Vf, Vo);
il1 = x_nom(1);  il2 = x_nom(2);  vcs = x_nom(3);  vco = x_nom(4);

D_ideal = Vo/(Vo + Vin);
Pin  = Vin*il1;
Pout = Vo^2/R;
fprintf('Operating point (non-ideal):\n');
fprintf('  D = %.4f (ideal %.4f)\n', D_nom, D_ideal);
fprintf('  iL1 = %.4f A, iL2 = %.4f A, vCs = %.3f V, vCo = %.3f V\n', il1, il2, vcs, vco);
fprintf('  efficiency = %.1f %%\n', 100*Pout/Pin);

%% Small-signal model around (D_nom, x_nom)
U_nom = [Vin; Vf];
A_hat = D_nom*A1 + (1-D_nom)*A2;
Bd_c  = (A1 - A2)*x_nom + (B1 - B2)*U_nom;   % d -> x
Bv_c  = D_nom*B1(:,1) + (1-D_nom)*B2(:,1);   % Vin -> x
B_hat = [Bd_c Bv_c];

C_vo  = D_nom*C1 + (1-D_nom)*C2;             % vo = C(d)*x
D_vo  = (C1 - C2)*x_nom;                     % d -> vo feedthrough (ESR term)

sys_x  = ss(A_hat, B_hat, eye(4), zeros(4,2));
sysd_z = c2d(sys_x, Ts, 'zoh');
[Ad, Bd] = ssdata(sysd_z);
Bu = Bd(:,1);      % duty cycle: decision variable
nx = size(Ad,1);

fprintf('\nOpen-loop modes (continuous):\n');
[V_ol, E_ol] = eig(A_hat);
print_modes(diag(E_ol), is_internal_mode(V_ol), 'open loop');

% Right-half-plane zero of d -> vo: sets the practical bandwidth limit
z_vd = tzero(ss(A_hat, Bd_c, C_vo, D_vo));
z_rhp = z_vd(real(z_vd) > 0);
if ~isempty(z_rhp)
    fprintf('RHP zero(s) of d -> vo: %s Hz  (keep the vo mode well below ~1/3 of this)\n', ...
            sprintf(' %.0f', abs(z_rhp)/(2*pi)));
end

%% Ideal vs non-ideal control-to-output comparison
if compare_ideal
    d_i = D_ideal;  Ii1 = P/Vin;  Ii2 = P/Vo;
    A_id = [0         0        -(1-d_i)/L1  -(1-d_i)/L1;
            0         0         d_i/L2      -(1-d_i)/L2;
            (1-d_i)/Cs -d_i/Cs  0            0;
            (1-d_i)/Co (1-d_i)/Co 0         -1/(R*Co)];
    B_id = [(Vin+Vo)/L1; (Vin+Vo)/L2; -(Ii1+Ii2)/Cs; -(Ii1+Ii2)/Co];
    G_id = ss(A_id, B_id, [0 0 0 1], 0);
    G_ni = ss(A_hat, Bd_c, C_vo, D_vo);
    figure;
    bode(G_id, G_ni); grid on;
    legend('Ideal', 'Non-ideal');
    title('Control-to-output  d \rightarrow v_o');
end

%% MPC (prediction matrices, weights, terminal cost, QP matrices)
[Q, Rw, Rd] = mpc_weights(tol, il1, il2);
ctrl = build_mpc(Ad, Bu, Q, Rw, Np, Nu, use_terminal_cost, Rd);
H = ctrl.H;  Fgain = ctrl.Fgain;  K = ctrl.K;   % kept in the workspace (Simulink, DSP export)

[~, p] = chol(H);
fprintf('\nMPC: Np = %d, Nu = %d, terminal cost = %d\n', Np, Nu, use_terminal_cost);
fprintf('H positive definite: %d | cond(H) = %.2e\n', p==0, cond(H));
fprintf('Unconstrained gain K = [%s], Ku = %.4g\n', sprintf(' %.4g', K), ctrl.Ku);
if use_terminal_cost
    [~, K_lqr] = idare(Ad, Bu, Q, Rw);
    fprintf('LQR gain     K_lqr = [%s]  (equal to K when Nu = Np and ddu = Inf)\n', sprintf(' %.4g', K_lqr));
end

lin = struct('Ad', Ad, 'Bu', Bu, 'Cvo', C_vo, 'Ts', Ts, 'delay', ctrl_delay);
fprintf('\nClosed-loop modes (unconstrained MPC, delay = %d):\n', ctrl_delay);
pa = pole_analysis(closed_loop_A(ctrl, lin), Ts);
print_modes(pa.s, pa.internal, 'closed loop');

%% Offset-free target calculation (offline)
% Solve for the steady state (es, us) of the model with disturbance w_hat
% that puts vo exactly on the reference:
%   [I - Ad, -Bu; C_vo, D_vo] * [es; us] = [w_hat; 0]
T_ss  = [eye(nx) - Ad, -Bu; C_vo, D_vo];
fprintf('Target-calculation matrix: cond = %.2e\n', cond(T_ss));
T_inv = inv(T_ss);
T_w   = T_inv(:, 1:nx);       % online: [es; us] = T_w * w_hat

%% Steady-state reference table vs Vin (non-ideal model, solved offline)
nL = numel(Vin_lut);
D_lut = zeros(1, nL);
X_lut = zeros(4, nL);
for n = 1:nL
    [D_lut(n), X_lut(:,n)] = sepic_operating_point(A1,B1,C1,A2,B2,C2, Vin_lut(n), Vf, Vo);
end

%% Closed-loop simulation (scenario shared with the sweep)
N = round(Tsim/Ts);
t = (0:N-1)*Ts;

sc = struct();
sc.Ts = Ts;  sc.N = N;  sc.t = t;  sc.Vo = Vo;  sc.Vin = Vin;  sc.Vf = Vf;
sc.vin_profile = Vin*ones(1,N);   sc.vin_profile(t >= t_vin_step)  = Vin_step;
sc.R_profile   = R*ones(1,N);     sc.R_profile(t >= t_load_step)   = R_step;
sc.t_events = [t_vin_step, t_load_step];
sc.t_events = sc.t_events(isfinite(sc.t_events) & sc.t_events < Tsim);
sc.x0 = x_nom + x0_kick;   sc.D_nom = D_nom;
sc.Vin_lut = Vin_lut;  sc.D_lut = D_lut;  sc.X_lut = X_lut;  sc.alpha = alpha;
sc.use_offset_free = use_offset_free;  sc.beta_w = beta_w;  sc.T_w = T_w;
sc.use_vin_ff = use_vin_ff;  sc.Bv = Bd(:,2);   % discrete Vin -> x column
sc.dmin = dmin;  sc.dmax = dmax;  sc.use_mpc = use_mpc;  sc.use_qp = true;
sc.plant_model = plant_model;  sc.par = par;  sc.vo_band = vo_band;
sc.delay = ctrl_delay;

out = simulate_closed_loop(ctrl, sc);
m   = step_metrics(out, sc);
fprintf('\nStep-test metrics (%s plant):\n', plant_model);
for e = 1:numel(sc.t_events)
    fprintf('  event at %.1f ms: peak |vo - Vo| = %.3f V, settling (+-%.2f V) = %.3f ms\n', ...
            1e3*sc.t_events(e), m.peak(e), vo_band, 1e3*m.ts(e));
end
fprintf('  IAE(vo) = %.3g V*s | RMS internal-mode error = %.3g A | duty activity = %.3g\n', ...
        m.iae, m.mode_rms, m.duty_tv);

%% Plots
names = {'i_{L1} (A)', 'i_{L2} (A)', 'v_{Cs} (V)', 'v_o (V)'};
figure;
for n = 1:3
    subplot(5,1,n);
    plot(t*1e3, out.x(n,:), t*1e3, out.xref(n,:), '--'); grid on;
    ylabel(names{n});
end
subplot(5,1,4);
plot(t*1e3, out.vo, t*1e3, Vo*ones(1,N), '--'); grid on;
ylabel(names{4});
subplot(5,1,5);
plot(t*1e3, out.d); grid on;
ylabel('d'); xlabel('t (ms)');
sgtitle(sprintf('Non-ideal SEPIC MPC (%s plant, offset-free = %d, terminal cost = %d)', ...
                plant_model, use_offset_free, use_terminal_cost));

if use_offset_free
    figure;
    plot(t*1e3, out.w); grid on;
    legend('w_{iL1}', 'w_{iL2}', 'w_{vCs}', 'w_{vCo}');
    xlabel('t (ms)'); ylabel('\hat{w} (per sample)');
    title('Estimated disturbance');
end

%% Weight sweep: internal-mode tolerance x duty tolerance, with a damping cutoff
if run_sweep
    [G_dm, G_dd] = ndgrid(sweep.dmode, sweep.dd);
    nS  = numel(G_dm);
    res = NaN(nS, 13);
    sc_sw = sc;  sc_sw.use_qp = sweep.use_qp;  sc_sw.plant_model = sweep.plant;  sc_sw.use_mpc = true;
    fprintf('\nSweep: %d points (%s plant, QP = %d, delay = %d)...\n', ...
            nS, sweep.plant, sweep.use_qp, ctrl_delay);
    for n = 1:nS
        tol_n = tol;  tol_n.dmode = G_dm(n);  tol_n.dd = G_dd(n);
        [Q_n, Rw_n, Rd_n] = mpc_weights(tol_n, il1, il2);
        ctrl_n = build_mpc(Ad, Bu, Q_n, Rw_n, Np, Nu, use_terminal_cost, Rd_n);
        pa_n   = pole_analysis(closed_loop_A(ctrl_n, lin), Ts);
        res(n, 1:5) = [G_dm(n) G_dd(n) pa_n.rho pa_n.zeta_int pa_n.zeta_osc];
        if pa_n.rho < 1
            o_n = simulate_closed_loop(ctrl_n, sc_sw);
            m_n = step_metrics(o_n, sc_sw);
            pk = [m_n.peak, NaN(1, 2)];  st = [m_n.ts, NaN(1, 2)];
            res(n, 6:13) = [pk(1) 1e3*st(1) pk(2) 1e3*st(2) m_n.iae m_n.mode_rms ...
                            m_n.ipk(1) m_n.ipk(2)];
        end
    end
    T_sweep = array2table(res, 'VariableNames', ...
        {'dmode','dd','max_abs_z','zeta_int','zeta_osc','peak_vin','ts_vin_ms', ...
         'peak_load','ts_load_ms','IAE','mode_rms','iL1_pk','iL2_pk'});
    T_sweep.feasible = T_sweep.max_abs_z < 1 & T_sweep.zeta_osc >= sweep.zeta_min ...
                     & isfinite(T_sweep.IAE);
    T_sweep = sortrows(T_sweep, {'feasible', 'IAE'}, {'descend', 'ascend'});
    disp(T_sweep);

    if any(T_sweep.feasible)
        best = T_sweep(1, :);
        fprintf('Best point with every oscillatory mode at zeta >= %.2f: dmode = %.4g A, dd = %.3g\n', ...
                sweep.zeta_min, best.dmode, best.dd);
        fprintf('  zeta_int = %.3f | Vin step: %.3f V, %.2f ms | load step: %.3f V, %.2f ms\n', ...
                best.zeta_int, best.peak_vin, best.ts_vin_ms, best.peak_load, best.ts_load_ms);
        if sweep.adopt_best
            tol.dmode = best.dmode;  tol.dd = best.dd;
            [Q, Rw, Rd] = mpc_weights(tol, il1, il2);
            ctrl = build_mpc(Ad, Bu, Q, Rw, Np, Nu, use_terminal_cost, Rd);
            H = ctrl.H;  Fgain = ctrl.Fgain;  K = ctrl.K;
            fprintf('  -> adopted for the comparison (and left in the workspace as H, Fgain, K)\n');
        end
    else
        fprintf('No point reaches zeta >= %.2f: widen sweep.dmode / sweep.dd or relax sweep.zeta_min\n', ...
                sweep.zeta_min);
    end

    figure;
    ok = T_sweep.feasible;
    scatter(T_sweep.dmode(~ok), T_sweep.dd(~ok), 50, 'k'); hold on;
    scatter(T_sweep.dmode(ok), T_sweep.dd(ok), 80, log10(T_sweep.IAE(ok)), 'filled');
    if any(ok)
        plot(T_sweep.dmode(1), T_sweep.dd(1), 'rp', 'MarkerSize', 18, 'LineWidth', 1.5);
    end
    for n = 1:height(T_sweep)
        text(T_sweep.dmode(n), T_sweep.dd(n), sprintf('  %.2f', T_sweep.zeta_osc(n)), 'FontSize', 7);
    end
    set(gca, 'XScale', 'log', 'YScale', 'log'); grid on;
    cb = colorbar;  cb.Label.String = 'log_{10} IAE(v_o)';
    xlabel('dmode (A)'); ylabel('dd (duty tolerance)');
    title(sprintf(['Sweep: filled = all modes \\zeta \\geq %.2f (colour = v_o IAE), ' ...
                   'hollow = rejected, label = min \\zeta, star = best'], sweep.zeta_min));
end

%% Baseline comparison: MPC vs vo-only PI vs cascaded PI (inner iL1, outer vo)
if run_compare
    z1 = tf(1, [1 0], Ts);                       % one-sample delay
    if ctrl_delay, dly = z1; else, dly = 1; end
    G_x  = ss(Ad, Bu, [1 0 0 0; C_vo], zeros(2,1), Ts) * dly;  % d -> [iL1; vo]
    G_vd = G_x(2,1);
    G_id = G_x(1,1);

    % vo-only PI
    piv = design_pi(G_vd, Ts, pi_opt, pi_opt.fc_grid);
    % cascaded PI: inner loop first, outer loop on the closed inner loop
    pii = design_pi(G_id, Ts, pi_opt, pi_opt.fc_grid);
    zz  = tf('z', Ts);
    C_i = pii.Kp + pii.Ki*Ts/(zz - 1);
    inner_cl = feedback(G_x*C_i, 1, 1, 1);       % i_ref -> [iL1; vo]
    pio = design_pi(inner_cl(2,1), Ts, pi_opt, pi_opt.fc_grid(pi_opt.fc_grid < pii.fc/3));

    ctrls = { ctrl, ...
              struct('type', 'pi_v',    'Kp', piv.Kp, 'Ki', piv.Ki), ...
              struct('type', 'pi_casc', 'Kpv', pio.Kp, 'Kiv', pio.Ki, 'Kpi', pii.Kp, 'Kii', pii.Ki) };
    labels = {'MPC', 'PI (v_o only)', 'Cascaded PI (i_{L1} + v_o)'};
    fprintf('\nBaseline PIs (PM >= %g deg, GM >= %g dB, zero at fc/%g, delay = %d):\n', ...
            pi_opt.pm_min, pi_opt.gm_min_db, pi_opt.zero_ratio, ctrl_delay);
    fprintf('  vo PI:            fc = %6.0f Hz, PM = %5.1f deg, GM = %5.1f dB, Kp = %.4g, Ki = %.4g\n', ...
            piv.fc, piv.pm, piv.gm_db, piv.Kp, piv.Ki);
    fprintf('  cascade, inner:   fc = %6.0f Hz, PM = %5.1f deg, GM = %5.1f dB, Kp = %.4g, Ki = %.4g\n', ...
            pii.fc, pii.pm, pii.gm_db, pii.Kp, pii.Ki);
    fprintf('  cascade, outer:   fc = %6.0f Hz, PM = %5.1f deg, GM = %5.1f dB, Kp = %.4g, Ki = %.4g\n', ...
            pio.fc, pio.pm, pio.gm_db, pio.Kp, pio.Ki);

    nC  = numel(ctrls);
    cmp = NaN(nC, 11);
    outs = cell(1, nC);
    for c = 1:nC
        pa_c = pole_analysis(closed_loop_A(ctrls{c}, lin), Ts);
        outs{c} = simulate_closed_loop(ctrls{c}, sc);
        m_c = step_metrics(outs{c}, sc);
        pk = [m_c.peak, NaN(1, 2)];  st = [m_c.ts, NaN(1, 2)];
        cmp(c, :) = [pa_c.zeta_int pa_c.zeta_osc pk(1) 1e3*st(1) pk(2) 1e3*st(2) ...
                     m_c.iae m_c.mode_rms m_c.ipk(1) m_c.ipk(2) m_c.duty_tv];
        fprintf('\n%s closed-loop modes:\n', strrep(strrep(labels{c}, '_{', ''), '}', ''));
        print_modes(pa_c.s, pa_c.internal, 'closed loop');
    end
    T_cmp = array2table(cmp, 'VariableNames', ...
        {'zeta_int','zeta_osc','peak_vin','ts_vin_ms','peak_load','ts_load_ms', ...
         'IAE','mode_rms','iL1_pk','iL2_pk','duty_tv'}, ...
        'RowNames', {'MPC', 'PI_vo', 'PI_cascade'});
    fprintf('\nComparison (%s plant, delay = %d, settling band +-%.2f V):\n', ...
            plant_model, ctrl_delay, vo_band);
    disp(T_cmp);

    figure;
    subplot(4,1,1); hold on; grid on;
    for c = 1:nC, plot(t*1e3, outs{c}.vo); end
    plot(t*1e3, Vo*ones(1,N), 'k--');  ylabel('v_o (V)');  legend(labels, 'Location', 'best');
    subplot(4,1,2); hold on; grid on;
    for c = 1:nC, plot(t*1e3, outs{c}.x(3,:)); end
    plot(t*1e3, outs{1}.xlut(3,:), 'k--');       % steady-state vCs for the filtered Vin
    ylabel('v_{Cs} (V)');
    subplot(4,1,3); hold on; grid on;
    for c = 1:nC, plot(t*1e3, outs{c}.x(1,:) - outs{c}.x(2,:)); end
    ylabel('i_{L1} - i_{L2} (A)');
    subplot(4,1,4); hold on; grid on;
    for c = 1:nC, plot(t*1e3, outs{c}.d); end
    ylabel('d'); xlabel('t (ms)');
    sgtitle(sprintf('MPC vs PI baselines (%s plant, delay = %d)', plant_model, ctrl_delay));
end

%% Horizon study: linear (poles over Np x Nu) + constrained stress test
if run_horizon
    [Q_h, Rw_h, Rd_h] = mpc_weights(tol, il1, il2);
    [~, K_lqr_h] = idare(Ad, Bu, Q_h, Rw_h);

    % --- Part 1: linear, every (terminal cost, Np, Nu) ---
    rows = zeros(0, 7);
    for tc = hz.tc
        for Np_h = hz.Np
            for Nu_h = unique([hz.Nu(hz.Nu <= Np_h), Np_h])
                c_h  = build_mpc(Ad, Bu, Q_h, Rw_h, Np_h, Nu_h, tc, Rd_h);
                pa_h = pole_analysis(closed_loop_A(c_h, lin), Ts);
                rows(end+1, :) = [tc Np_h Nu_h pa_h.rho pa_h.zeta_osc pa_h.zeta_int ...
                                  norm(c_h.K - K_lqr_h)/norm(K_lqr_h)]; 
            end
        end
    end
    T_hlin = array2table(rows, 'VariableNames', ...
        {'terminal','Np','Nu','max_abs_z','zeta_osc','zeta_int','K_err_vs_LQR'});
    fprintf('\nHorizon study, linear part (delay = %d, ddu = %g):\n', ctrl_delay, tol.ddu);
    disp(T_hlin);

    figure;
    for p_i = 1:2
        tc = hz.tc(min(p_i, numel(hz.tc)));
        subplot(1, 2, p_i); hold on; grid on;
        sel = T_hlin.terminal == tc & T_hlin.Nu == T_hlin.Np;
        plot(T_hlin.Np(sel), T_hlin.zeta_osc(sel), 'k-o', 'LineWidth', 1.5, 'DisplayName', 'N_u = N_p');
        for Nu_h = hz.Nu
            sel = T_hlin.terminal == tc & T_hlin.Nu == Nu_h & T_hlin.Np > Nu_h;
            if any(sel)
                plot(T_hlin.Np(sel), T_hlin.zeta_osc(sel), '-o', 'DisplayName', sprintf('N_u = %d', Nu_h));
            end
        end
        set(gca, 'XScale', 'log');  ylim([0 1]);
        xlabel('N_p (samples)'); ylabel('min \zeta of oscillatory modes');
        title(sprintf('terminal cost = %d', tc));  legend('Location', 'southwest');
    end
    sgtitle('Horizon study: closed-loop damping vs prediction / control horizon');

    % --- Part 2: constrained stress test with quadprog ---
    N_h = round(hz.Tsim/Ts);  t_h = (0:N_h-1)*Ts;
    sc_h = sc;  sc_h.use_qp = true;  sc_h.N = N_h;  sc_h.t = t_h;
    sc_h.vin_profile = Vin*ones(1, N_h);  sc_h.vin_profile(t_h >= hz.t_vin)  = hz.Vin_step;
    sc_h.R_profile   = R*ones(1, N_h);    sc_h.R_profile(t_h >= hz.t_load)   = hz.R_step;
    sc_h.t_events    = [hz.t_vin, hz.t_load];

    cfg = [hz.ref_N hz.ref_N];
    for Np_h = hz.Np_qp
        Nu_list = hz.Nu_qp(hz.Nu_qp <= Np_h);
        if Np_h <= 20, Nu_list = unique([Nu_list, Np_h]); end
        cfg = [cfg; [Np_h*ones(numel(Nu_list),1), Nu_list(:)]]; %#ok<AGROW>
    end
    nH = size(cfg, 1);
    names_h = cell(nH + 1, 1);
    res_h   = NaN(nH + 1, 11);
    outs_h  = cell(nH + 1, 1);
    fprintf('\nHorizon study, constrained part: %d runs with quadprog (%s plant)...\n', ...
            nH, plant_model);
    for n = 1:nH + 1
        if n <= nH
            c_h = build_mpc(Ad, Bu, Q_h, Rw_h, cfg(n,1), cfg(n,2), use_terminal_cost, Rd_h);
            sc_n = sc_h;
            names_h{n} = sprintf('Np=%d,Nu=%d', cfg(n,1), cfg(n,2));
        else                                   % no QP: LQR law + clipping
            c_h = build_mpc(Ad, Bu, Q_h, Rw_h, 1, 1, true, Rd_h);
            sc_n = sc_h;  sc_n.use_qp = false;
            names_h{n} = 'LQR+clip';
        end
        outs_h{n} = simulate_closed_loop(c_h, sc_n);
        m_h = step_metrics(outs_h{n}, sc_n);
        dev = max(abs(outs_h{n}.vo - outs_h{1}.vo));          % vs the long-horizon reference
        res_h(n, :) = [m_h.peak(1) 1e3*m_h.ts(1) m_h.peak(2) 1e3*m_h.ts(2) m_h.iae ...
                       mean(outs_h{n}.sat) dev 1e6*mean(outs_h{n}.qp_t, 'omitnan') ...
                       1e6*max(outs_h{n}.qp_t) cfg(min(n,nH),2)*(n<=nH) m_h.mode_rms];
    end
    T_hqp = array2table(res_h, 'RowNames', names_h, 'VariableNames', ...
        {'peak_vin','ts_vin_ms','peak_load','ts_load_ms','IAE','sat_frac', ...
         'max_dvo_vs_ref','qp_mean_us','qp_max_us','n_vars','mode_rms'});
    fprintf('Stress: Vin %g -> %g V at %g ms, load %g -> %g ohm at %g ms, dmax = %g\n', ...
            Vin, hz.Vin_step, 1e3*hz.t_vin, R, hz.R_step, 1e3*hz.t_load, dmax);
    fprintf('(qp times are quadprog on this PC: only the relative cost means anything)\n');
    disp(T_hqp);

    figure;
    show = unique([1, find(cfg(:,1) == min(hz.Np_qp) & cfg(:,2) == 1).', nH + 1]);
    subplot(2,1,1); hold on; grid on;
    for n = show, plot(t_h*1e3, outs_h{n}.vo, 'DisplayName', names_h{n}); end
    plot(t_h*1e3, Vo*ones(1, N_h), 'k--', 'HandleVisibility', 'off');
    ylabel('v_o (V)');  legend('Location', 'best');
    subplot(2,1,2); hold on; grid on;
    for n = show, plot(t_h*1e3, outs_h{n}.d, 'DisplayName', names_h{n}); end
    yline(dmax, 'k--', 'd_{max}', 'HandleVisibility', 'off');
    ylabel('d'); xlabel('t (ms)');
    sgtitle('Horizon study: constrained stress test');
end

%% ===================== Local functions ==================================
function [Q, Rw, Rd] = mpc_weights(tol, il1, il2)
% Bryson weights + internal-mode penalty on (iL1 - iL2), duty-deviation
% weight Rw and duty-rate weight Rd (tol.ddu = Inf -> Rd = 0, off).
    c_mode = [1 -1 0 0];
    Q  = diag(1 ./ [tol.diL1*il1, tol.diL2*il2, tol.dvCs, tol.dvo].^2) ...
       + tol.w_mode * (c_mode' * c_mode) / tol.dmode^2;
    Rw = 1 / tol.dd^2;
    Rd = 1 / tol.ddu^2;
end

function ctrl = build_mpc(Ad, Bu, Q, Rw, Np, Nu, use_terminal_cost, Rd)
% Dense condensed MPC:
%   min 0.5 U'HU + (Fgain*dx + Fu*u_last)'U
% U = future duty moves relative to the target, u_last = duty already
% committed (relative to the same target). The duty-rate term
%   Rd * sum_j (u_j - u_{j-1})^2,  u_0 - u_last for the first move,
% adds Rd*2*Dm'*Dm to H and the linear term Fu*u_last.
% Moves after Nu are held at u(Nu). Terminal weight P = idare(Ad,Bu,Q,Rw)
% if asked (with Rd > 0 this is a good approximation, no longer exact LQR).
    if nargin < 8, Rd = 0; end
    nx = size(Ad, 1);
    Apow = cell(Np+1, 1);
    Apow{1} = eye(nx);
    for n = 1:Np
        Apow{n+1} = Ad * Apow{n};
    end
    M = zeros(Np*nx, nx);
    S = zeros(Np*nx, Nu);
    for i = 1:Np
        rows = (i-1)*nx+1 : i*nx;
        M(rows, :) = Apow{i+1};
        for j = 1:i
            col = min(j, Nu);
            S(rows, col) = S(rows, col) + Apow{i-j+1} * Bu;
        end
    end
    if use_terminal_cost
        Pt = idare(Ad, Bu, Q, Rw);
    else
        Pt = Q;
    end
    Qbar = blkdiag(kron(eye(Np-1), Q), Pt);
    Rbar = kron(eye(Nu), Rw);
    Dm = eye(Nu) - diag(ones(Nu-1,1), -1);     % (Dm*U)_j = u_j - u_{j-1}, u_0 term separate
    e1 = [1; zeros(Nu-1, 1)];
    H = 2*(S'*Qbar*S + Rbar + Rd*(Dm'*Dm));
    H = (H + H')/2;
    Fgain = 2*S'*Qbar*M;
    Fu    = -2*Rd*Dm'*e1;            % linear term from (u_0 - u_last)^2
    Kall  = H \ Fgain;               % unconstrained: U = -Kall*dx - Kuall*u_last
    Kuall = H \ Fu;
    ctrl = struct('type', 'mpc', 'H', H, 'Fgain', Fgain, 'Fu', Fu, ...
                  'K', Kall(1,:), 'Ku', Kuall(1), 'Pt', Pt, ...
                  'Nu', Nu, 'Ad', Ad, 'Bu', Bu);
end

function Acl = closed_loop_A(c, lin)
% Linear closed-loop matrix (no saturation) for any controller, with the
% plant states x = [iL1; iL2; vCs; vCo] first so mode shapes can be read
% from rows 1-2 of the eigenvectors. With lin.delay = 1 an extra state q
% holds the duty that is applied during the current period.
%   mpc:     u = -K*x - Ku*u_last   (delay: x is first predicted one step,
%            Ad*x + Bu*q, and u_last = q; no delay: extra state p = last u)
%   pi_v:    e = -vo,  u = Kp*e + xi,  xi+ = xi + Ki*Ts*e
%   pi_casc: iref = Kpv*(-vo) + xiv,  ei = iref - iL1,  u = Kpi*ei + xii
    Ad = lin.Ad;  Bu = lin.Bu;  Cv = lin.Cvo;  Ts = lin.Ts;  d = lin.delay;
    nx = size(Ad, 1);  e1 = [1 zeros(1, nx-1)];
    switch c.type
        case 'mpc'
            K = c.K;  Ku = c.Ku;
            if d
                Acl = [Ad Bu; -K*Ad, -K*Bu - Ku];
            elseif Ku == 0
                Acl = Ad - Bu*K;
            else
                Acl = [Ad - Bu*K, -Bu*Ku; -K, -Ku];
            end
        case 'pi_v'
            if d
                Acl = [Ad, Bu, zeros(nx,1);
                       -c.Kp*Cv, 0, 1;
                       -c.Ki*Ts*Cv, 0, 1];
            else
                Acl = [Ad - Bu*c.Kp*Cv, Bu;
                       -c.Ki*Ts*Cv, 1];
            end
        case 'pi_casc'
            Ei = -c.Kpv*Cv - e1;                 % ei = Ei*x + xiv
            if d
                Acl = [Ad, Bu, zeros(nx,2);
                       c.Kpi*Ei, 0, c.Kpi, 1;
                       -c.Kiv*Ts*Cv, 0, 1, 0;
                       c.Kii*Ts*Ei, 0, c.Kii*Ts, 1];
            else
                Acl = [Ad + Bu*c.Kpi*Ei, Bu*c.Kpi, Bu;
                       -c.Kiv*Ts*Cv, 1, 0;
                       c.Kii*Ts*Ei, c.Kii*Ts, 1];
            end
        otherwise
            error('unknown controller type %s', c.type);
    end
end

function r = design_pi(G, Ts, opt, fc_grid)
% Highest-crossover PI that meets the margin limits. The PI zero sits at
% fc/zero_ratio and Kp sets |L| = 1 at fc. Discrete PI as implemented:
% u = Kp*e + xi, xi+ = xi + Ki*Ts*e  ->  C(z) = Kp + Ki*Ts/(z-1).
    z = tf('z', Ts);
    r = struct('fc', NaN, 'Kp', NaN, 'Ki', NaN, 'pm', NaN, 'gm_db', NaN);
    for fc = sort(fc_grid(:)).'
        wc = 2*pi*fc;  wi = wc/opt.zero_ratio;
        C0 = 1 + wi*Ts/(z - 1);
        Kp = 1/abs(evalfr(C0*G, exp(1j*wc*Ts)));
        mg = allmargin(Kp*C0*G);
        if ~mg.Stable, continue; end
        pm = min([mg.PhaseMargin, Inf]);
        gm = 20*log10(mg.GainMargin);  gm = gm(isfinite(gm));
        gm_min = min([abs(gm), Inf]);
        if pm >= opt.pm_min && gm_min >= opt.gm_min_db
            r = struct('fc', fc, 'Kp', Kp, 'Ki', Kp*wi, 'pm', pm, 'gm_db', gm_min);
        end
    end
    if isnan(r.fc)
        error('design_pi: no crossover in the grid meets PM >= %g deg and GM >= %g dB', ...
              opt.pm_min, opt.gm_min_db);
    end
end

function pa = pole_analysis(Acl, Ts)
% Closed-loop poles, continuous equivalent, damping, and a mode-shape
% label: internal mode = iL1 and iL2 move against each other.
% zeta_osc = lowest damping of any oscillatory pole (the tuning criterion).
    [V, E] = eig(Acl);
    z  = diag(E);
    pa.z    = z;
    pa.rho  = max(abs(z));
    zs      = z;  zs(abs(zs) < 1e-12) = 1e-12;     % pole at the origin: very fast, real
    pa.s    = log(zs) / Ts;
    pa.zeta = -real(pa.s) ./ abs(pa.s);
    pa.internal = is_internal_mode(V);
    osc = abs(imag(pa.s)) > 1e-6*abs(pa.s);
    pa.zeta_osc = min([pa.zeta(osc); Inf]);
    pa.zeta_int = min([pa.zeta(pa.internal); NaN]);
end

function tf = is_internal_mode(V)
% Eigenvector columns where iL1 and iL2 mostly move against each other
% (|diL1 - diL2| dominates |diL1 + diL2|).
% Under feedback the modes mix, so when no column passes that test the
% complex pair with the largest imbalance ratio is taken as the internal
% mode (real poles cannot ring, so they are never labelled).
    imbalance = abs(V(1,:) - V(2,:));
    sum_part  = abs(V(1,:) + V(2,:));
    ratio = imbalance ./ max(sum_part, eps);
    cplx = abs(imag(V(1,:))) + abs(imag(V(2,:))) > 0;
    tf = (ratio > 1 & cplx).';
    if ~any(tf) && any(cplx)
        r = ratio;  r(~cplx) = -Inf;
        tf = (abs(r - max(r)) <= 1e-9*max(r)).';
    end
end

function print_modes(s, internal, label)
% One line per real pole / complex pair: frequency, damping, label.
    if isempty(internal), internal = false(size(s)); end
    keep = imag(s) >= 0;
    s = s(keep);  internal = internal(keep);
    [~, idx] = sort(abs(s));
    for n = idx.'
        f    = abs(imag(s(n)))/(2*pi);
        zeta = -real(s(n))/abs(s(n));
        tag  = '';
        if internal(n), tag = '  <- internal mode (iL1 vs iL2)'; end
        if imag(s(n)) == 0
            fprintf('  %-11s real pole: tau = %8.3f ms%s\n', label, 1e3/abs(real(s(n))), tag);
        else
            fprintf('  %-11s f = %7.0f Hz, zeta = %.3f%s\n', label, f, zeta, tag);
        end
    end
end

function out = simulate_closed_loop(ctrl, sc)
% Large-signal closed loop on the non-ideal plant (averaged or switched).
% Every controller gets the same Vin-scheduled feedforward (D_ref, x_ref
% from the steady-state table, Vin filtered with alpha) and, with
% sc.delay = 1, the same one-period computation delay.
%   mpc:     optional offset-free estimator + target calculation, then
%            quadprog (sc.use_qp) or the unconstrained law with clipping.
%            With the delay, the state is first predicted one step ahead.
%   pi_v:    d = D_ref + Kp*(Vo - vo) + xi
%   pi_casc: iref = iL1_ref + Kpv*(Vo - vo) + xiv,
%            d    = D_ref  + Kpi*(iref - iL1) + xii
%   PI integrators are frozen while the duty saturates (anti-windup).
    N  = sc.N;  nx = 4;  Ts = sc.Ts;
    type = ctrl.type;
    if strcmp(type, 'mpc') && ~sc.use_mpc, type = 'open'; end
    is_mpc = strcmp(type, 'mpc');
    if is_mpc
        Ad = ctrl.Ad;  Bu = ctrl.Bu;  Nu = ctrl.Nu;
        if sc.use_qp
            options = optimoptions('quadprog', 'Display', 'off');
        end
    end
    par = sc.par;
    x        = sc.x0;
    vin_filt = sc.Vin;
    w_hat    = zeros(nx, 1);
    x_prev   = [];  d_prev = [];  vin_prev = [];   % last sample, duty applied after it, its Vin
    xi_v = 0;  xi_i = 0;               % PI integrators
    d_app  = sc.D_nom;                 % duty applied during the previous period
    d_pend = sc.D_nom;                 % duty already computed, waiting to be applied

    out.x = zeros(4, N);  out.xref = zeros(4, N);  out.w = zeros(4, N);
    out.vo = zeros(1, N);  out.d = zeros(1, N);  out.xlut = zeros(4, N);
    out.qp_t = NaN(1, N);  out.sat = false(1, N);   % QP solve time, duty at a limit

    for k = 1:N
        vin_meas = sc.vin_profile(k);

        % --- plant matrices (load may change) ---
        if k == 1 || sc.R_profile(k) ~= sc.R_profile(k-1)
            par.R = sc.R_profile(k);
            [A1p, B1p, C1p, A2p, B2p, C2p] = sepic_switched_matrices(par);
        end
        vo_meas = (d_app*C1p + (1-d_app)*C2p) * x;   % sampled vo (averaged output eq.)

        % --- adaptive reference from the non-ideal steady-state table ---
        vin_filt = sc.alpha*vin_meas + (1-sc.alpha)*vin_filt;
        D_ref_k  = interp1(sc.Vin_lut, sc.D_lut, vin_filt, 'linear', 'extrap');
        x_ref_k  = interp1(sc.Vin_lut, sc.X_lut.', vin_filt, 'linear', 'extrap').';
        x_tgt = x_ref_k;

        % --- duty for this period if the delay is on (computed last sample) ---
        if sc.delay, d_period = d_pend; end

        % --- controller ---
        switch type
            case 'mpc'
                % disturbance estimator (one-step prediction error, filtered).
                % Both samples are taken relative to the CURRENT reference, so
                % a moving reference (Vin change) is not mistaken for a
                % disturbance.
                % The measured-Vin term is removed first so w_hat only holds
                % what the model does not explain.
                if sc.use_offset_free && ~isempty(x_prev)
                    w_raw = (x - x_ref_k) - Ad*(x_prev - x_ref_k) - Bu*(d_prev - D_ref_k);
                    if sc.use_vin_ff
                        w_raw = w_raw - sc.Bv*(vin_prev - vin_filt);
                    end
                    w_hat = (1-sc.beta_w)*w_hat + sc.beta_w*w_raw;
                end
                % Known per-sample disturbance on the model around x_ref(vin_filt):
                % the estimated w_hat plus, with the Vin feedforward, the
                % measured part Bv*(vin_meas - vin_filt), held over the horizon.
                w_tot = zeros(nx, 1);
                if sc.use_offset_free, w_tot = w_tot + w_hat; end
                if sc.use_vin_ff,      w_tot = w_tot + sc.Bv*(vin_meas - vin_filt); end
                % target calculation: the steady state (es, us) that keeps vo
                % on the reference under w_tot. Regulating to it makes the
                % prediction e(k+1) = Ad*e + Bu*ue + w_tot exact in the
                % shifted coordinates.
                tgt = sc.T_w * w_tot;
                es  = tgt(1:nx);  us = tgt(nx+1);
                x_tgt = x_ref_k + es;
                d_tgt = D_ref_k + us;

                dx0 = x - x_tgt;
                if sc.delay                      % predict x(k+1): d_period is already fixed
                    dx0 = Ad*dx0 + Bu*(d_period - d_tgt);
                    u_last = d_period - d_tgt;   % duty the next move is measured against
                else
                    u_last = d_app - d_tgt;
                end
                lo = sc.dmin - d_tgt;  hi = sc.dmax - d_tgt;
                if sc.use_qp
                    f = ctrl.Fgain * dx0 + ctrl.Fu * u_last;
                    tq = tic;
                    [U_opt, ~, exitflag] = quadprog(ctrl.H, f, [], [], [], [], ...
                                                    lo*ones(Nu,1), hi*ones(Nu,1), [], options);
                    if exitflag <= 0
                        warning('QP failed at k = %d', k);
                        U_opt = 0;
                    end
                    out.qp_t(k) = toc(tq);
                    du = U_opt(1);
                else
                    du = min(max(-ctrl.K * dx0 - ctrl.Ku * u_last, lo), hi);
                end
                d_c = d_tgt + du;

            case 'pi_v'
                ev = sc.Vo - vo_meas;
                d_un = D_ref_k + ctrl.Kp*ev + xi_v;
                d_c  = min(max(d_un, sc.dmin), sc.dmax);
                if d_c == d_un, xi_v = xi_v + ctrl.Ki*Ts*ev; end

            case 'pi_casc'
                ev   = sc.Vo - vo_meas;
                iref = x_ref_k(1) + ctrl.Kpv*ev + xi_v;
                ei   = iref - x(1);
                d_un = D_ref_k + ctrl.Kpi*ei + xi_i;
                d_c  = min(max(d_un, sc.dmin), sc.dmax);
                if d_c == d_un
                    xi_v = xi_v + ctrl.Kiv*Ts*ev;
                    xi_i = xi_i + ctrl.Kii*Ts*ei;
                end

            case 'open'
                d_c = sc.D_nom;

            otherwise
                error('unknown controller type %s', type);
        end

        if sc.delay
            d_pend = d_c;                % loaded into the PWM at the next sample
        else
            d_period = d_c;
        end
        if is_mpc, x_prev = x;  d_prev = d_period;  vin_prev = vin_meas; end

        % --- log (vo uses the averaged output equation) ---
        out.x(:,k)    = x;
        out.xref(:,k) = x_tgt;
        out.xlut(:,k) = x_ref_k;
        out.w(:,k)    = w_hat;
        out.vo(k)     = (d_period*C1p + (1-d_period)*C2p) * x;
        out.d(k)      = d_period;
        out.sat(k)    = d_c <= sc.dmin + 1e-6 || d_c >= sc.dmax - 1e-6;

        % --- plant: advance one period with the large-signal non-ideal model ---
        u = [vin_meas; sc.Vf];
        switch sc.plant_model
            case 'averaged'
                x = lti_step(d_period*A1p + (1-d_period)*A2p, d_period*B1p + (1-d_period)*B2p, x, u, Ts);
            case 'switched'
                x = lti_step(A1p, B1p, x, u, d_period*Ts);       % switch on
                x = lti_step(A2p, B2p, x, u, (1-d_period)*Ts);   % switch off, diode on
            otherwise
                error('plant_model must be ''averaged'' or ''switched''');
        end
        d_app = d_period;
    end
end

function m = step_metrics(out, sc)
% Per event: peak |vo - Vo| and settling time into +-vo_band (Inf if it
% never settles before the next event). Whole run: IAE of vo, RMS of the
% internal-mode error (iL1-iL2 vs the controller target, which includes
% the offset-free correction, so a legitimate steady-state shift after the
% load step is not counted as ringing), duty activity sum|d(k) - d(k-1)|,
% peak iL1 and iL2.
    t = sc.t;  err = out.vo - sc.Vo;
    ev = [sc.t_events, t(end) + sc.Ts];
    ne = numel(sc.t_events);
    m.peak = zeros(1, ne);  m.ts = zeros(1, ne);
    for e = 1:ne
        win = (t >= ev(e)) & (t < ev(e+1));
        tw  = t(win);  ew = err(win);
        m.peak(e) = max(abs(ew));
        outside = find(abs(ew) > sc.vo_band, 1, 'last');
        if isempty(outside)
            m.ts(e) = 0;
        elseif outside == numel(ew)
            m.ts(e) = Inf;
        else
            m.ts(e) = tw(outside + 1) - ev(e);
        end
    end
    m.iae      = sum(abs(err)) * sc.Ts;
    mode_err   = (out.x(1,:) - out.x(2,:)) - (out.xref(1,:) - out.xref(2,:));
    m.mode_rms = sqrt(mean(mode_err.^2));
    m.duty_tv  = sum(abs(diff(out.d)));
    m.ipk      = max(out.x(1:2,:), [], 2).';   % peak iL1, iL2 over the run
end

function [A1, B1, C1, A2, B2, C2] = sepic_switched_matrices(p)
% State-space matrices of the two CCM sub-circuits, x' = A x + B [Vin; Vf],
% vo = C x.  1 = switch on / diode off, 2 = switch off / diode on.
    k  = p.R/(p.R + p.rCo);          % output ESR divider
    rx = k*p.rCo + p.Rd;             % resistance seen by (iL1+iL2) in the diode path

    A1 = [-(p.rL1+p.Rds)/p.L1,  -p.Rds/p.L1,                 0,       0;
          -p.Rds/p.L2,          -(p.rCs+p.rL2+p.Rds)/p.L2,   1/p.L2,  0;
           0,                   -1/p.Cs,                     0,       0;
           0,                    0,                          0,      -1/(p.Co*(p.R+p.rCo))];
    B1 = [1/p.L1 0; 0 0; 0 0; 0 0];
    C1 = [0 0 0 k];

    A2 = [-(p.rL1+p.rCs+rx)/p.L1,  -rx/p.L1,            -1/p.L1,  -k/p.L1;
          -rx/p.L2,                -(rx+p.rL2)/p.L2,     0,       -k/p.L2;
           1/p.Cs,                  0,                   0,        0;
           k/p.Co,                  k/p.Co,              0,       -1/(p.Co*(p.R+p.rCo))];
    B2 = [1/p.L1 -1/p.L1; 0 -1/p.L2; 0 0; 0 0];
    C2 = [k*p.rCo, k*p.rCo, 0, k];
end

function [D, x] = sepic_operating_point(A1,B1,C1,A2,B2,C2, Vin, Vf, Vo)
% Duty cycle and averaged steady state that give vo = Vo.
    u   = [Vin; Vf];
    xss = @(d) -(d*A1 + (1-d)*A2) \ ((d*B1 + (1-d)*B2)*u);
    vo  = @(d) (d*C1 + (1-d)*C2) * xss(d);
    % search below the peak of the (non-monotonic) non-ideal gain curve
    dgrid = linspace(0.01, 0.99, 500);
    vgrid = arrayfun(vo, dgrid);
    [vmax, imax] = max(vgrid);
    if vmax < Vo
        error('Vo = %.2f V unreachable at Vin = %.2f V (max %.2f V)', Vo, Vin, vmax);
    end
    D = fzero(@(d) vo(d) - Vo, [dgrid(1) dgrid(imax)]);
    x = xss(D);
end

function x = lti_step(A, B, x, u, h)
% Exact ZOH step of x' = A x + B u over time h.
    n  = size(A,1);
    E  = expm([A B; zeros(size(B,2), n + size(B,2))] * h);
    x  = E(1:n,1:n)*x + E(1:n,n+1:end)*u;
end
