%% sepic_lab.m -- design model vs the real board: did the model mismatch help the PI and hurt the MPC?
% Analysis only (nothing here is implemented on the board). It keeps the
% controllers EXACTLY as designed in MPC_vcs.m (Kalman + offset-free MPC, and
% the PI) and changes only the PLANT they run on:
%   - "design"  : the model of MPC_vcs.m (nominal parasitics)
%   - "fitted"  : the same circuit with the parasitic resistances fitted to the
%                 board (open-loop duty step 2026-12-04, xs capture)
%
% Sections
%   1. fit the parasitics to the board's open-loop duty step
%   2. the mismatch: open-loop step, DC gain, damping of the LC modes
%   3. closed loop on both plants: margins (Ms) and damping of the LC modes
%   4. closed loop on both plants: Vin step and load step (simulated)
%   5. board switch-on recordings vs both plants (closed loop, measured data)
%   6. sweep: how PI and MPC change as the parasitic resistance shrinks/grows
%   7. summary
%
% Linear, averaged model; ideal duty (no PWM quantisation) except in section 5,
% which reproduces the board's rounding (+ dither for the PI).
% Figures go to documentation/figures/sepic_lab_*.png
%
% Board data used (micro/data/noise):
%   2026-12-04_204321_d0p640_Vin12_R40_xs.mat   open-loop duty step 64 -> 62 %
%   2026-12-08_155318_d0p600_Vin12_R40_on.mat   MPC switch-on (zeroed sensors)
%   2026-12-08_163245_d0p600_Vin12_R40_pi.mat   PI + dither switch-on

MPC_vcs;  close all;  clc;
here   = fileparts(mfilename('fullpath'));
ddir   = fullfile(here, '..', '..', '..', 'micro', 'data', 'noise');
figdir = fullfile(here, 'documentation', 'figures');

Kz = [-mpc.K, T(5,1:3) + mpc.K*T(1:4,1:3)];   % MPC row: dd = Kz * x_hat (dVin = 0, as on the board)

% circuit values shared by every plant below (same as MPC_vcs.m)
par0 = struct('L1', L1, 'L2', L2, 'Cs', Cs, 'Co', Co, 'R', R, 'Vin', Vin, 'Vf', Vf, ...
              'rs', 1, 'gp', 0, 'Ts', Ts);
% rs : scale on the lossy parasitics (rL1, rL2, Rds_on, Rd); 1 = as designed
% gp : extra parallel conductance at the output (other losses), 0 = none
https://music.youtube.com/watch?v=J9XOQyvJj1Q&si=wV0gyBZZzoXqhqXA&drli=1
%% 1. fit the parasitics to the board's open-loop duty step
cs   = load(fullfile(ddir, '2026-12-04_204321_d0p640_Vin12_R40_xs.mat'));
chs  = cellstr(cs.ch);  ixs = @(n) find(strcmp(chs, n));
Ys   = [cs.value(:, ixs('iL1')), cs.value(:, ixs('iL2')), cs.value(:, ixs('vo'))];
k1   = find(diff(double(cs.cmpa)) ~= 0, 1) + 1;          % first period with the new duty
d0s  = double(cs.cmpa(k1-1)) / 500;   d1s = double(cs.cmpa(k1)) / 500;
Nst  = 501;
Ystep = Ys(k1:k1+Nst-1, :) - mean(Ys(k1-300:k1-1, :), 1);  % measured change after the step
scl  = [1e-3 1e-3 0.05];                                   % weights: 1 mA, 1 mA, 50 mV

stepcost = @(q) step_err(setfield(setfield(par0, 'rs', exp(q(1))), 'gp', exp(q(2))), d0s, d1s, Ystep, scl);
q    = fminsearch(stepcost, [0 -3], optimset('MaxFunEvals', 2000, 'TolX', 1e-4));
parF = par0;  parF.rs = exp(q(1));  parF.gp = exp(q(2));
fprintf('\n1. fit to the open-loop step (%.3f -> %.3f):\n', d0s, d1s);
if parF.gp > 1e-4
    fprintf('   parasitic resistances x%.2f, extra parallel load %.0f ohm\n', parF.rs, 1/parF.gp);
else
    fprintf('   parasitic resistances x%.2f (no extra parallel load needed)\n', parF.rs);
end
fprintf('   rms error (weighted): design %.2f, fitted %.2f\n', sqrt(stepcost([0 -30])), sqrt(stepcost(q)));

% the two plants, linearised at the board's operating duty (inputs: [dd, dVin, d_iload])
Pdes = sepic_plant(par0, D);          % design: exactly MPC_vcs.m's model
Pfit = sepic_plant(parF, d0s);        % fitted, at the duty of the step test
fprintf('   check: design plant vs MPC_vcs.m, max |A - Ad| = %.1e\n', max(abs(Pdes.A - Ad), [], 'all'));

%% 2. the mismatch itself
fprintf('\n2. mismatch (open loop):\n');
g0d = dcgain(Pdes(:, 1));  g0f = dcgain(Pfit(:, 1));
fprintf('   DC gain duty -> [iL1 iL2 vo]: design [%.2f A %.2f A %.1f V], fitted [%.2f A %.2f A %.1f V] per unit duty\n', g0d, g0f);
fprintf('   fitted / design: %.2f %.2f %.2f\n', g0f ./ g0d);
show_modes('   design', Pdes.A, Ts);  show_modes('   fitted', Pfit.A, Ts);

Yd = step_resp(Pdes, d1s - d0s, Nst);  Yf = step_resp(Pfit, d1s - d0s, Nst);
tt = (0:Nst-1) * Ts * 1e3;
figure('Name', 'open-loop step', 'Position', [60 60 900 650]);
lb = {'\Delta i_{L1} [mA]', '\Delta i_{L2} [mA]', '\Delta v_o [V]'};  sc3 = [1e3 1e3 1];
for i = 1:3
    subplot(3, 1, i);
    plot(tt, sc3(i)*movmean(Ystep(:,i), 5), 'k', tt, sc3(i)*Yd(:,i), 'b', tt, sc3(i)*Yf(:,i), 'r--', 'LineWidth', 1.1);
    grid on; ylabel(lb{i});
    if i == 1
        legend('board', 'design model', 'fitted model', 'Location', 'best');
        title(sprintf('open-loop duty step %.2f \\rightarrow %.2f: the board is more damped, ~17 %% less gain', d0s, d1s));
    end
end
xlabel('t after the step [ms]');
exportgraphics(gcf, fullfile(figdir, 'sepic_lab_openloop_step.png'), 'Resolution', 110);

%% 3. closed loop on both plants: margins and damping of the LC modes
fprintf('\n3. closed loop, controllers as designed (loop broken at the duty):\n');
fprintf('   %-8s %-5s %6s %22s %16s\n', 'plant', 'ctl', 'Ms', 'least-damped LC mode', 'decay to 5 %');
plants = {'design', Pdes; 'fitted', Pfit};
CL = struct();
for p = 1:2
    P = plants{p, 2};
    [Ms_pi, zpi, fpi, tpi] = loop_pi(Cpi, P, Ts);
    [Ms_m,  zm,  fm,  tm ] = loop_mpc(Ada, Bdda, Cda, Ddda, K, Kz, P, Ts);
    fprintf('   %-8s %-5s %6.2f %10.0f Hz zeta %.2f %11.2f ms\n', plants{p,1}, 'PI',  Ms_pi, fpi, zpi, tpi);
    fprintf('   %-8s %-5s %6.2f %10.0f Hz zeta %.2f %11.2f ms\n', plants{p,1}, 'MPC', Ms_m,  fm,  zm,  tm);
    CL.(plants{p,1}) = [Ms_pi zpi tpi; Ms_m zm tm];
end
fprintf('   Ms < 2 is the usual robustness target (GM > 2, PM > 29 deg)\n');

%% 4. closed loop on both plants: Vin step and load step (ideal duty)
dVin  = 2.0;      % V, Vin 12 -> 14
dLoad = 0.125;    % A, extra load current (~ 50 -> 40 ohm at 20 V)
Nsim  = 2000;  ts = (0:Nsim-1) * Ts * 1e3;
fprintf('\n4. disturbance steps (simulated, ideal duty):\n');
fprintf('   %-8s %-5s %-10s %12s %16s\n', 'plant', 'ctl', 'step', 'vo peak', 'back within 50 mV');
figure('Name', 'disturbance steps', 'Position', [80 40 1300 800]);
R4 = struct();
sp = 0;
for dist = ["Vin +2 V", "load +0.125 A"]
    for p = 1:2
        sp = sp + 1;  subplot(2, 2, sp);  hold on;  grid on;
        for ctl = ["PI", "MPC"]
            w = [0; 0];  if dist == "Vin +2 V", w(1) = dVin; else, w(2) = dLoad; end
            [vo_, ~] = sim_loop(plants{p,2}, ctl, w, Nsim, Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts);
            [pk, tset] = step_metrics(vo_, 0.05, Ts);
            fprintf('   %-8s %-5s %-14s %+8.3f V %12.2f ms\n', plants{p,1}, ctl, dist, pk, tset);
            R4.(matlab.lang.makeValidName(plants{p,1} + "_" + ctl + "_" + dist)) = [pk tset];
            plot(ts, vo_ + Vo, 'LineWidth', 1.2, 'DisplayName', char(ctl));
        end
        title(sprintf('%s, %s plant', dist, plants{p,1}));  ylabel('v_o [V]');  xlabel('t [ms]');
        xlim([0 10]);  legend('Location', 'best');
    end
end
exportgraphics(gcf, fullfile(figdir, 'sepic_lab_disturbance_steps.png'), 'Resolution', 110);

%% 5. board switch-on recordings vs the same controller on both plants
fprintf('\n5. switch-on, board vs model (same initial state, same duty rounding):\n');
caps = {'2026-12-08_155318_d0p600_Vin12_R40_on', 'MPC', false;
        '2026-12-08_163245_d0p600_Vin12_R40_pi', 'PI',  true};
% the PI capture was taken before 'z': re-zero both captures with the same
% current offsets (17:02 'z' on 2026-12-08) so the levels are comparable
OFFZ = [1.61203, -1.606927];
N5 = 1500;  t5 = (0:N5-1) * Ts * 1e3;
figure('Name', 'switch-on vs model', 'Position', [40 40 1300 850]);
for ci = 1:2
    c  = load(fullfile(ddir, [caps{ci,1} '.mat']));
    ch = cellstr(c.ch);  ix = @(n) find(strcmp(ch, n));
    g  = double(c.gain(:))';  r = double(c.raw(1:N5, :));
    Ym = [r(:, ix('iL1'))*g(ix('iL1')) - OFFZ(1), r(:, ix('iL2'))*g(ix('iL2')) - OFFZ(2), c.value(1:N5, ix('vo'))];
    dm = double(c.duty_applied(1:N5));
    for p = 1:2
        P  = plants{p, 2};
        x0 = (eye(4) - P.A) \ (P.B(:,1) * (dm(1) - D));   % plant at rest at the initial duty
        [Y, U] = sim_switchon(P, x0, caps{ci,2}, caps{ci,3}, dm(1), Ym(1,3), double(c.kx0(:)), N5, ...
                              Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts);
        Yn = Y - Y(end,:) + mean(Ym(end-300:end,:), 1);   % compare shapes: align the final levels
        E  = Yn - movmedian(Ym, 9);
        t198b = find(movmean(Ym(:,3), 20) > Vo - 0.2, 1) * Ts * 1e3;
        t198m = find(Yn(:,3) > Vo - 0.2, 1) * Ts * 1e3;
        fprintf('   %-4s on %-7s plant: rms error iL1 %5.1f mA, iL2 %5.1f mA, vo %4.0f mV | to 19.8 V: board %.2f ms, model %.2f ms\n', ...
                caps{ci,2}, plants{p,1}, 1e3*rms(E(:,1)), 1e3*rms(E(:,2)), 1e3*rms(E(:,3)), t198b, t198m);
        sty = {'b', 'r--'};
        for i = 1:3
            subplot(3, 2, 2*(i-1) + ci);  hold on;  grid on;
            if p == 1, plot(t5, movmedian(Ym(:,i), 9), 'k', 'LineWidth', 1.1, 'DisplayName', 'board'); end
            plot(t5, Yn(:,i), sty{p}, 'LineWidth', 1.1, 'DisplayName', [plants{p,1} ' model']);
        end
    end
    lbl = {'i_{L1} [A]', 'i_{L2} [A]', 'v_o [V]'};
    for i = 1:3
        subplot(3, 2, 2*(i-1) + ci);  ylabel(lbl{i});
        if i == 1, title(sprintf('%s switch-on: board vs design / fitted model', caps{ci,2})); legend('Location', 'best'); end
        if i == 3, xlabel('t [ms]'); end
    end
end
exportgraphics(gcf, fullfile(figdir, 'sepic_lab_switchon_board_vs_model.png'), 'Resolution', 110);

%% 6. sweep: parasitic resistance from 1/4 of the design to 10x
rsv = logspace(log10(0.25), log10(10), 25);
SW  = zeros(numel(rsv), 8);      % [Ms_pi zeta_pi Ms_mpc zeta_mpc pkVin_pi pkVin_mpc tsVin_pi tsVin_mpc]
for i = 1:numel(rsv)
    pr = par0;  pr.rs = rsv(i);
    P  = sepic_plant(pr, []);    % linearised where it gives 20 V
    [SW(i,1), SW(i,2)] = loop_pi(Cpi, P, Ts);
    [SW(i,3), SW(i,4)] = loop_mpc(Ada, Bdda, Cda, Ddda, K, Kz, P, Ts);
    vpi = sim_loop(P, "PI",  [dVin; 0], Nsim, Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts);
    vm  = sim_loop(P, "MPC", [dVin; 0], Nsim, Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts);
    [SW(i,5), SW(i,7)] = step_metrics(vpi, 0.05, Ts);
    [SW(i,6), SW(i,8)] = step_metrics(vm,  0.05, Ts);
end
figure('Name', 'parasitic sweep', 'Position', [100 60 1000 800]);
subplot(3, 1, 1);
semilogx(rsv, SW(:,1), 'r-o', rsv, SW(:,3), 'b-s'); grid on; hold on; yline(2, 'k:');
xline(1, 'k--', 'design');  xline(parF.rs, 'm--', 'board (fit)');
ylabel('M_s (robustness)'); legend('PI', 'MPC', 'Location', 'best');
title('controllers as designed, plant parasitics scaled (1 = design)');
subplot(3, 1, 2);
semilogx(rsv, SW(:,2), 'r-o', rsv, SW(:,4), 'b-s'); grid on; hold on;
xline(1, 'k--');  xline(parF.rs, 'm--');
ylabel('\zeta of the least-damped LC mode');
subplot(3, 1, 3);
semilogx(rsv, abs(SW(:,5)), 'r-o', rsv, abs(SW(:,6)), 'b-s'); grid on; hold on;
xline(1, 'k--');  xline(parF.rs, 'm--');
ylabel('|v_o peak| after Vin +2 V [V]'); xlabel('parasitic resistance scale (lower = more efficient converter)');
exportgraphics(gcf, fullfile(figdir, 'sepic_lab_parasitic_sweep.png'), 'Resolution', 110);

%% 7. summary
fprintf('\n7. summary\n');
fprintf('   The board''s parasitic resistance is ~%.1fx the design value (fit to the open-loop step).\n', parF.rs);
fprintf('   PI : Ms %.2f -> %.2f, LC-mode zeta %.2f -> %.2f, decay %.2f -> %.2f ms  (design -> fitted plant)\n', ...
        CL.design(1,1), CL.fitted(1,1), CL.design(1,2), CL.fitted(1,2), CL.design(1,3), CL.fitted(1,3));
fprintf('   MPC: Ms %.2f -> %.2f, LC-mode zeta %.2f -> %.2f, decay %.2f -> %.2f ms\n', ...
        CL.design(2,1), CL.fitted(2,1), CL.design(2,2), CL.fitted(2,2), CL.design(2,3), CL.fitted(2,3));
fprintf('   -> PI: the extra damping of the real circuit does the PI''s job for it (it cannot damp the\n');
fprintf('      LC modes itself): Ms and the LC-mode damping improve a lot on the real plant.\n');
if CL.fitted(2,2) < CL.design(2,2)
    fprintf('   -> MPC: barely affected; its least-damped LC mode loses some damping (zeta %.2f -> %.2f)\n', ...
            CL.design(2,2), CL.fitted(2,2));
else
    fprintf('   -> MPC: barely affected by the mismatch\n');
end
fprintf('      (where the mismatch shows on the board: nonzero disturbance estimates at the operating\n');
fprintf('      point and biased estimates during transients -- the offset-free part absorbs it).\n');
fprintf('   Figures: documentation/figures/sepic_lab_*.png\n');

%% ===================== local functions =====================
function P = sepic_plant(par, Dlin)
% averaged, linearised SEPIC (same equations as MPC_vcs.m), discrete (zoh)
% inputs [dd, dVin, d_iload], outputs [iL1, iL2, vo]; Dlin = [] -> duty giving 20 V
    rL1 = 0.08*par.rs;  rL2 = 0.35*par.rs;  Rsh1 = 0.05;  Rsh2 = 0.05;
    rCs = 0.01;  rCo = 0.01;  Rds_on = 17.5e-3*par.rs;  Rd = 0.03*par.rs;
    Re  = par.R;  if par.gp > 0, Re = 1/(1/par.R + par.gp); end
    L1 = par.L1;  L2 = par.L2;  Cs = par.Cs;  Co = par.Co;
    r1 = rL1 + Rsh1;  r2 = rL2 + Rsh2;  k = Re/(Re + rCo);  rx = k*rCo + Rd;
    A1 = [-(r1+Rds_on)/L1, -Rds_on/L1, 0, 0; -Rds_on/L2, -(rCs+r2+Rds_on)/L2, 1/L2, 0;
          0, -1/Cs, 0, 0; 0, 0, 0, -1/(Co*(Re+rCo))];
    B1 = [1/L1 0; 0 0; 0 0; 0 0];  C1 = [0 0 0 k];
    A2 = [-(r1+rCs+rx)/L1, -rx/L1, -1/L1, -k/L1; -rx/L2, -(rx+r2)/L2, 0, -k/L2;
          1/Cs, 0, 0, 0; k/Co, k/Co, 0, -1/(Co*(Re+rCo))];
    B2 = [1/L1 -1/L1; 0 -1/L2; 0 0; 0 0];  C2 = [k*rCo, k*rCo, 0, k];
    U  = [par.Vin; par.Vf];
    xss = @(d) -(d*A1 + (1-d)*A2) \ ((d*B1 + (1-d)*B2)*U);
    if isempty(Dlin)
        Dlin = fzero(@(d) (d*C1 + (1-d)*C2)*xss(d) - 20, [0.3 0.9]);
    end
    Xo = xss(Dlin);
    A  = Dlin*A1 + (1-Dlin)*A2;
    Bd = (A1 - A2)*Xo + (B1 - B2)*U;
    Bv = Dlin*B1(:,1) + (1-Dlin)*B2(:,1);
    Bl = [0; 0; 0; -1/Co];                              % extra load current out of Co
    Cy = [1 0 0 0; 0 1 0 0; Dlin*C1 + (1-Dlin)*C2];
    Dd = [0; 0; (C1 - C2)*Xo];
    P  = c2d(ss(A, [Bd Bv Bl], Cy, [Dd zeros(3,2)]), par.Ts, 'zoh');
end

function J = step_err(par, d0, d1, Ym, scl)
    P = sepic_plant(par, d0);
    Y = step_resp(P, d1 - d0, size(Ym, 1));
    E = (Y - Ym) ./ scl;  J = mean(E(:).^2);
end

function Y = step_resp(P, du, N)
    x = zeros(4,1);  Y = zeros(N, 3);
    for k = 1:N
        Y(k,:) = (P.C*x + P.D(:,1)*du)';
        x = P.A*x + P.B(:,1)*du;
    end
end

function show_modes(name, A, Ts)
    z = eig(A);  s = log(z)/Ts;  f = abs(imag(s))/2/pi;  zeta = -real(s)./abs(s);
    j = find(imag(s) > 0 & f > 300);
    for jj = j.'
        fprintf('%s: LC mode %5.0f Hz, zeta %.3f\n', name, f(jj), zeta(jj));
    end
end

function [Ms, zmin, fmin, tdec] = loop_pi(Cpi, P, Ts)
    L  = Cpi * tf(1, [1 0], Ts) * P(3, 1);            % one period of delay, as on the board
    Ms = norm(feedback(1, L), inf);
    [zmin, fmin, tdec] = lc_mode(pole(feedback(L, 1)), Ts);
end

function [Ms, zmin, fmin, tdec] = loop_mpc(Ada, Bdda, Cda, Ddda, K, Kz, P, Ts)
    Cc = ss(Ada - K*Cda + (Bdda - K*Ddda)*Kz, K, Kz, 0, Ts);   % y -> d (Kalman + MPC)
    L  = -Cc * P(:, 1);
    Ms = norm(feedback(1, L), inf);
    [zmin, fmin, tdec] = lc_mode(pole(feedback(L, 1)), Ts);
end

function [zmin, fmin, tdec] = lc_mode(z, Ts)
% least-damped oscillatory closed-loop pole above 300 Hz (the LC modes)
    s = log(z)/Ts;  f = abs(imag(s))/2/pi;  zeta = -real(s)./abs(s);
    j = find(f > 300);
    if isempty(j), zmin = 1; fmin = NaN; tdec = NaN; return; end
    [zmin, i] = min(zeta(j));  fmin = f(j(i));  tdec = 3/(-real(s(j(i))))*1e3;
end

function [vo, d] = sim_loop(P, ctl, w, N, Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts)
% closed loop from rest at the operating point; at k = 1 a step w = [dVin; d_iload]
% (the controllers do not measure Vin: dVin = 0 inside them, as on the board)
    x = zeros(4,1);  xh = zeros(7,1);  I = 0;  dd = 0;
    vo = zeros(N,1);  d = zeros(N,1);
    for k = 1:N
        y  = P.C*x + P.D(:,1)*dd;
        vo(k) = y(3);  d(k) = D + dd;
        if ctl == "PI"
            e = -y(3);  u = D + Cpi.Kp*e + I;
            if ~((u > mpc.dmax && e > 0) || (u < mpc.dmin && e < 0)), I = I + Cpi.Ki*Ts*e; end
        else
            xh = Ada*xh + Bdda*dd + K*(y - Cda*xh - Ddda*dd);
            u  = D + Kz*xh;
        end
        u  = min(max(u, mpc.dmin), mpc.dmax);
        x  = P.A*x + P.B*[dd; w];
        dd = u - D;
    end
end

function [Y, U] = sim_switchon(P, x0, ctl, dith, d_init, vo_init, kx0, N, Cpi, Ada, Bdda, Cda, Ddda, K, Kz, D, mpc, Vo, X, Ts)
% switch-on as on the board: plant at rest at d_init, controller starts from the
% board's own initial estimate (MPC) / bumpless integrator (PI); CMPA rounding (+dither)
    x = x0;  xh = kx0;  I = d_init - D - Cpi.Kp*(Vo - vo_init);  err = 0;  u = d_init;
    Y = zeros(N,3);  U = zeros(N,1);
    for k = 1:N
        dd = u - D;
        y  = P.C*x + P.D(:,1)*dd;
        Y(k,:) = (y + [X(1); X(2); X(4)])';  U(k) = u;
        if ctl == "MPC"
            xh = Ada*xh + Bdda*dd + K*(y - Cda*xh - Ddda*dd);
            v  = D + Kz*xh;
        else
            e = Vo - Y(k,3);  v = D + Cpi.Kp*e + I;
            if ~((v > mpc.dmax && e > 0) || (v < mpc.dmin && e < 0)), I = I + Cpi.Ki*Ts*e; end
        end
        v = min(max(v, mpc.dmin), mpc.dmax);
        if dith, q = round(v*500 + err); err = v*500 + err - q; else, q = round(v*500); end
        x = P.A*x + P.B(:,1)*dd;
        u = q/500;
    end
end

function [pk, tset] = step_metrics(vo, band, Ts)
% peak deviation from the start, time until it stays within +-band of the final value
    [~, i] = max(abs(vo));  pk = vo(i);
    fin = mean(vo(end-200:end));
    out = find(abs(vo - fin) > band, 1, 'last');
    if isempty(out), tset = 0; else, tset = out*Ts*1e3; end
end
