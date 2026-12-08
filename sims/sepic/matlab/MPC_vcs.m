%% MPC with kalman filter
clear;
clc;
%% ===================== PARAMETERS ==========================
% --- Operating point ---
Power  = 10;          % W, nominal output power
Vo   = 20;          % V, output voltage reference
Vin  = 12;          % V, nominal input voltage
R    = Vo^2/Power;      % ohm, load (40 ohm)

% --- Reactive components ---
L1 = 320e-6;        % H
L2 = 460e-6;        % H
Cs = 4.7e-6;        % F, coupling capacitor
Co = 20e-6;         % F, output capacitor

% --- Parasitics ---
rL1    = 0.08;      % ohm, L1 winding DCR 
rL2    = 0.35;      % ohm, L2 winding DCR
Rsh1   = 0.05;      % ohm, current-sense shunt in series with L1 (0 if none)
Rsh2   = 0.05;      % ohm, current-sense shunt in series with L2 (0 if none)
rCs    = 0.01;      % ohm, ESR of Cs
rCo    = 0.01;      % ohm, ESR of Co
Rds_on = 17.5e-3;   % ohm, MOSFET on-resistance (IRFZ44N)
Vf     = 0.7;       % V,   diode forward-voltage (threshold part)
Rd     = 0.03;      % ohm, diode dynamic resistance

%% ================ Small signal model ==============================
% states x = [iL1; iL2; vCs; vCo], inputs u = [Vin; Vf]
% sub-circuit 1 = switch on, 2 = switch off (diode on).  x' = A x + B u, vo = C x
Ts  = 10e-6;                    % s, switching / sampling period
r1  = rL1 + Rsh1;               % total series resistance of L1 branch
r2  = rL2 + Rsh2;               % total series resistance of L2 branch
k   = R/(R + rCo);              % output ESR divider
rx  = k*rCo + Rd;               % resistance seen by (iL1+iL2) in the diode path

A1 = [-(r1+Rds_on)/L1,  -Rds_on/L1,            0,     0;
      -Rds_on/L2,       -(rCs+r2+Rds_on)/L2,   1/L2,  0;
       0,               -1/Cs,                 0,     0;
       0,                0,                    0,    -1/(Co*(R+rCo))];
B1 = [1/L1 0; 0 0; 0 0; 0 0];
C1 = [0 0 0 k];

A2 = [-(r1+rCs+rx)/L1,  -rx/L1,        -1/L1,  -k/L1;
      -rx/L2,           -(rx+r2)/L2,    0,     -k/L2;
       1/Cs,             0,             0,      0;
       k/Co,             k/Co,          0,     -1/(Co*(R+rCo))];
B2 = [1/L1 -1/L1; 0 -1/L2; 0 0; 0 0];
C2 = [k*rCo, k*rCo, 0, k];

% operating point: duty D that gives vo = Vo
U   = [Vin; Vf];
xss = @(d) -(d*A1 + (1-d)*A2) \ ((d*B1 + (1-d)*B2)*U);
vof = @(d) (d*C1 + (1-d)*C2) * xss(d);
D   = fzero(@(d) vof(d) - Vo, [0.3 0.8]);
X   = xss(D);

% averaged + linearised model around (X, D)
%   dx' = A dx + Bd dd + Bv dVin
%   dy  = Cy dx + Dd dd          y = [iL1; iL2; vo]  (vCs NOT measured)
A  = D*A1 + (1-D)*A2;
Bd = (A1 - A2)*X + (B1 - B2)*U;          % duty input
Bv = D*B1(:,1) + (1-D)*B2(:,1);          % Vin input (known / measured)
Cy = [1 0 0 0;
      0 1 0 0;
      D*C1 + (1-D)*C2];
Dd = [0; 0; (C1 - C2)*X];                % ESR feedthrough of duty into vo

%sys_c = ss(A, [Bd Bv], Cy, [Dd zeros(3,1)]);
fprintf('D = %.4f   X = [%.3f A, %.3f A, %.3f V, %.3f V]\n', D, X);

%% ================ Augmented model ==========================
% unknown disturbances w = [vL1; iCs; iload] (continuous-time columns)
%   vL1   [V] : unknown voltage in the L1 loop  (Vin/rL1/Rds/Vf errors)
%   iCs   [A] : unknown current into Cs         (charge-balance errors)
%   iload [A] : extra load current at the output (load changes)
Bw = [1/L1   0      0;
      0      0      0;
      0      1/Cs   0;
      0      0     -1/Co];
nw = size(Bw,2);                         % number of disturbances (3)

% physical plant (4 states), used by the controller:
%   dx' = A dx + Bd dd + Bv dVin          (w acts on the plant through Bw, but is unknown)
sys_c = ss(A, [Bd Bv], Cy, [Dd zeros(3,1)]);

% augmented model for the Kalman filter: z = [dx; w], w modelled as constant (w' = 0)
%   [dx']   [A  Bw] [dx]   [Bd]        [Bv]
%   [w' ] = [0   0] [w ] + [0 ]*dd  +  [0 ]*dVin
%   dy    = [Cy  0] [dx; w] + Dd*dd
% Bw moves into the state matrix because w is now part of the state vector.
% continuous: w' = 0 -> zeros block;  after c2d it becomes eye(nw) (w(k+1) = w(k))
Aac  = [A,               Bw;
        zeros(nw,4),     zeros(nw,nw)];
Bac  = [Bd; zeros(nw,1)];                % duty
Bvac = [Bv; zeros(nw,1)];                % Vin
Cac  = [Cy, zeros(3,nw)];                % sensors do not see w directly
Dac  = [Dd, zeros(3,1)];                 % feedthrough of [dd, dVin]
sys_ca = ss(Aac, [Bac Bvac], Cac, Dac);  % 7 states, inputs [dd; dVin], outputs [iL1; iL2; vo]
%% ================ discrete via zoh ==========================
sys_da = c2d(sys_ca, Ts, 'zoh');
sys_d = c2d(sys_c, Ts, 'zoh');

% augmented
Ada  = sys_da.A;
Bdda = sys_da.B(:,1);      % duty
Bvda = sys_da.B(:,2);      % Vin
Cda  = sys_da.C;
Ddda = sys_da.D(:,1);

% normal
Ad  = sys_d.A;
Bdd = sys_d.B(:,1);      % duty
Bvd = sys_d.B(:,2);      % Vin
Cd  = sys_d.C;
Ddd = sys_d.D(:,1);

%% PI for later comparison
G  = sys_d(3,1);                      % duty -> vo, discrete (Ts already inside)
Gd = G*tf(1, [1 0], Ts);              % + one period of delay: sampled at mid on-time of k,
                                      %   applied at k+1 (same timing as the MPC and the DSP)
% retuned 2026-11-30: the old design (150 Hz on G, no delay) gave Ms 2.0 on the real loop.
% A vo-only PI cannot damp the 0.93 kHz resonance, so the GAIN margin limits it:
% 300-700 Hz is unstable. 100 Hz: GM 2.95, Ms 1.52, settles faster than 150 Hz.
[Cpi, info] = pidtune(Gd, 'PI', 2*pi*100, pidtuneOptions('PhaseMargin', 60));
Cpi_std = pidstd(Cpi);                % to read Kp and Ti instead of Kp and Ki
Lpi = Cpi*Gd;
fprintf('PI: Kp = %.3e  Ki = %.2f  Ti = %.3e s  PM = %.0f deg  Ms = %.2f\n', ...
        Cpi.Kp, Cpi.Ki, Cpi_std.Ti, info.PhaseMargin, norm(feedback(1, Lpi), inf));
%% ================ test observability & controllability ===========
nx = size(Ad,1);
rc   = rank(ctrb(Ad, Bdd));
ro   = rank(obsv(Ad, Cd));            % with iL1, iL2, vo
ro_v = rank(obsv(Ad, Cd(3,:)));       % with vo only
fprintf('controllable from d:        rank %d / %d\n', rc, nx);
fprintf('observable from iL1,iL2,vo: rank %d / %d\n', ro, nx);
fprintf('observable from vo only:    rank %d / %d\n', ro_v, nx);

% rank alone says yes/no; singular values say how well
fprintf('obsv singular values (iL1,iL2,vo): %s\n', mat2str(svd(obsv(Ad,Cd))', 3));

% detectability
Bwd = Ada(1:4,5:7);
detect = rank([eye(4)-Ad, -Bwd; Cd, zeros(3,3)]);
fprintf('detectability rank: %d\n', detect);
%% ================ apply kalman filter ============================
% predictor form: xh(k+1) = Ad xh + Bdd d + Bvd Vin + K (y - Cd xh - Ddd d)
nkf = size(Ada,1);
sig_i  = 10e-3;                    % A, current sensor noise std (placeholder)
sig_v  = 20e-3;                    % V, vo sensor noise std (placeholder)
Rn = diag([0.00434, 0.00217, 0.0366].^2);   % measurement noise covariance
% process noise covariance (tuning), states x = [iL1 iL2 vCs vo], then w = [vL1 iCs iload]
% retuned 2026-11-30 for loop margins (see "loop margins" at the end of the script):
%   old Qn = diag([1e-3, 1e-3, 1e-2, 1e-2, 3e-2, 3e-3, 3e-3].^2) -> Ms 6.8 (PM ~9 deg),
%   rail-to-rail duty oscillation in Simulink. The w part (integrators) costs the most
%   phase: x part x0.3, w part x0.1 -> Ms 1.36 at 20 V, 1.80 at 12 V.
Qn = diag([3e-4, 3e-4, 3e-3, 3e-3, 3e-3, 3e-4, 3e-4].^2);
%Qn = diag([1e-3, 1e-3, 1e-2, 1e-2].^2);   % (4-state filter, no disturbances)

P = idare(Ada', Cda', Qn, Rn);       % steady-state prediction covariance
K = Ada*P*Cda' / (Cda*P*Cda' + Rn);    % predictor Kalman gain
fprintf('observer poles |z|: %s\n', mat2str(abs(eig(Ada - K*Cda))', 4)); % observer must be faster than the controller

% quick check: linear plant, noisy sensors, Vin step, vCs estimated not measured
N    = 600;
dvin = [zeros(1,200), ones(1,N-200)];            % +1 V Vin step at k = 200
dd   = 0.01*sin(2*pi*1e3*Ts*(0:N-1));            % small duty excitation
x  = zeros(nkf,1);  xh = zeros(nkf,1);
xs = zeros(nkf,N);  xhs = zeros(nkf,N);
for kk = 1:N
    if kk == 400
        x(7) = 0.17;      % load step: the true plant now has an extra 0.17 A load current (40 -> ~30 ohm)
    end                   % the filter is NOT told about it, it has to find it from y
    y = Cda*x + Ddda*dd(kk) + sqrt(diag(Rn)).*randn(3,1);
    xs(:,kk) = x;  xhs(:,kk) = xh;
    xh = Ada*xh + Bdda*dd(kk) + Bvda*dvin(kk) + K*(y - Cda*xh - Ddda*dd(kk));
    x  = Ada*x  + Bdda*dd(kk) + Bvda*dvin(kk);
end
t = (0:N-1)*Ts*1e3;
figure; plot(t, xs(3,:), t, xhs(3,:), '--'); grid on;
xlabel('t [ms]'); ylabel('\Delta v_{Cs} [V]'); legend('true', 'Kalman estimate');
title('v_{Cs} estimated from i_{L1}, i_{L2}, v_o');
% mse

mse_k = norm(xs(3,:)-xhs(3,:), 'fro')^2/numel(xs(3,:));
fprintf('error of estimation for vcs: %.3e\n', mse_k);
% disturbance check: does the filter find the load step?
figure; plot(t, xs(7,:), t, xhs(7,:), '--'); grid on;
xlabel('t [ms]'); ylabel('w_{iload} [A]'); legend('true', 'Kalman estimate');
title('load-current disturbance estimate (step at k = 400)');
kf.Ad = Ada; kf.Bdd = Bdda; kf.Bvd = Bvda; kf.Cd = Cda; kf.Ddd = Ddda; kf.K = K;
%% ================ MPC section ==================================== 
% horizons and weights
Np =30;
Nu = 30;

% tolerances, percentage of deviation ill allow
T.l1 = X(1)*0.1; %tight to reduce oscillations
T.l2 = X(2)*0.1;
T.vcs = X(3)*0.3;
T.vo = X(4)*0.01;
% damper for internal mode
T.mode = 0.01;
m = [1;-1;0;0];
Q_damp = (1/T.mode^2)*m*m';

Q = [(1/T.l1^2) 0 0 0;
    0 1/(T.l2^2) 0 0; 
    0 0 1/(T.vcs^2) 0;
    0 0 0 1/(T.vo^2)];
% control action
T.u = 0.05; 
Ru = 1/T.u^2;

% prediction matrices for unconstrained MPC
Phi = zeros(nx*Np, nx); % free response
Gamma = zeros(nx*Np, Nu); % forced response
Gamma_V = zeros(nx*Np, 1); % forced response due to Vin perturbation

for i = 1:Np
    rows = (i-1)*nx + (1:nx);
    Phi(rows,:) = Ad^i;

    for j = 1:min(i,Nu)
        Gamma(rows,j) = Ad^(i-j)*Bdd;
    end

    if i>1
        Gamma_V(rows) = Gamma_V(rows-nx) + Ad^(i-1)*Bvd;
    else
        Gamma_V(rows) = Bvd;
    end
end


%% prediction check
x0 = rand(nx, 1);
U = 0.01*randn(Nu,1);
dVin = 1;
x = x0;
xsim = zeros(nx*Np,1);
for k=1:Np
    x = Ad*x+Bdd*U(k)+Bvd*dVin;
    for p=1:4
        xsim(p+4*(k-1)) = x(p);
    end
end
pred = Phi*x0 + Gamma*U + Gamma_V*dVin;
max(abs(xsim - pred))

%% quadratic prog
% cost over the horizon:  J = X'*Qbar*X + U'*Rbar*U,  with X = Phi*x0 + Gamma*U + Gamma_V*dVin
% expanding and keeping only the terms with U:
%   J = U'*(Gamma'*Qbar*Gamma + Rbar)*U + 2*U'*Gamma'*Qbar*(Phi*x0 + Gamma_V*dVin)
% quadprog minimises  1/2*U'*Hqp*U + fqp'*U,  so  Hqp = 2*H  and  fqp = 2*f
Qbar = kron(eye(Np), Q+Q_damp);          % kron(eye(3), Q) = [Q 0 0; 0 Q 0; 0 0 Q]
% check against lqr
[Klqr, Pf] = dlqr(Ad, Bdd, Q+Q_damp, Ru);
idx = (Np-1)*nx + (1:nx);     % = 117:120
Qbar(idx,idx) = Pf; 
Rbar = Ru*eye(Nu);
H = Gamma'*Qbar*Gamma + Rbar;     % fixed (depends only on the model and weights)
H = (H + H')/2;                   % remove rounding asymmetry (quadprog warns otherwise)
f = Gamma'*Qbar*(Phi*x0 + Gamma_V*dVin);   % changes every sample (x0 = current state estimate)

% duty limits, written as deviations because U is delta_d (real duty = D + delta_d)
dmin = 0.05;
dmax = 0.75;
lb = (dmin - D)*ones(Nu,1);
ub = (dmax - D)*ones(Nu,1);

% quadprog(H, f, A, b, Aeq, beq, lb, ub, U0, options)
%   A, b     : general inequalities A*U <= b   -> none yet
%   Aeq, beq : equalities Aeq*U = beq          -> none
%   U0       : initial guess for U (not the state x0!) -> [] lets quadprog choose
opts = optimoptions('quadprog', 'Display', 'off');
[du, J, exitflag] = quadprog(2*H, 2*f, [], [], [], [], lb, ub, [], opts);
if exitflag ~= 1
    warning('quadprog did not converge (exitflag = %d)', exitflag);
end
d_apply = D + du(1);              % receding horizon: only the first move is applied

% sanity check: without active limits the QP solution is just -H\f
du_unc = -H\f;
fprintf('du(1) QP = %.5f   unconstrained = %.5f   applied duty = %.4f\n', ...
        du(1), du_unc(1), d_apply);

%% controller gain
% unconstrained response
ur = -H\Gamma'*Qbar*Phi;   % U* = −H⁻¹·f, and f = Γᵀ·Q̄·(Φ·x0 + Γv·δVin), then U* = −H⁻¹ΓᵀQ̄Φ·x0 − H⁻¹ΓᵀQ̄Γv·δVin
ur_ff = -H\Gamma'*Qbar*Gamma_V;
K_mpc = -ur(1, :);
K_ff = -ur_ff(1,:);
fprintf('MPC poles z: %s\n', mat2str((eig(Ad - Bdd*K_mpc))', 4));
damp(ss(Ad - Bdd*K_mpc, [], [], [], Ts))   % table: pole, |z|, damping, freq [rad/s], time constant (Ts tells damp it's discrete)
% target matrix for offset compensation
M = [eye(4)-Ad, -Bdd; Cd(3,:), Ddd(3)];
T = M \ [Bwd, Bvd; zeros(1,3), 0];

% check against lqr2
fprintf('||K_mpc - K_lqr|| = %.3e\n', norm(K_mpc - Klqr));
mpc.K    = K_mpc;      % 1x4 state feedback
mpc.Kff  = K_ff;       % Vin feedforward
mpc.useff = 0;         % start without feedforward (it hurt in the old script)
mpc.D    = D;
mpc.dmin = dmin;  mpc.dmax = dmax;
mpc.T = T;

%% loop margins (Kalman + MPC together, loop broken at the duty)
% The Kalman test above has no feedback, so a good MSE says nothing about
% stability. Here the controller is y -> x_hat -> d, closed through the plant.
% Ms = max |1/(1+L)| (peak sensitivity): Ms < 2 guarantees GM > 2 and PM > 29 deg.
Kz   = [-mpc.K, T(5,1:3) + mpc.K*T(1:4,1:3)];            % d = Kz * x_hat (target calc included)
Cctl = ss(Ada - K*Cda + (Bdda - K*Ddda)*Kz, K, Kz, 0, Ts); % y -> d
Lp   = -Cctl*ss(Ad, Bdd, Cd, Ddd, Ts);                     % negative-feedback convention
Ms   = norm(feedback(1, Lp), inf);
fprintf('loop: closed-loop max |z| %.3f, Ms = %.2f (want < 2)\n', ...
        max(abs(eig(feedback(Lp, 1)))), Ms);