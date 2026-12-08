%% kf_replay.m -- rerun the board's Kalman filter on a capture and judge it
% Input : a capture saved by micro/tools/sepic_capture.py with the Kalman
%         firmware (sepic_duty 'x'), by default the newest file in
%         micro/data/noise. Set 'file' before running to pick another one.
% Uses  : micro/sepic_duty/mpc_params.mat, written by export_kalman_params.m
%         together with the mpc_params.h the firmware was built with.
%
% It answers three questions:
%   1. Does the firmware compute what MATLAB computes?
%      The filter is replayed from the board's own starting estimate (kx0) on
%      the same samples and duty; the three columns the board logged must match.
%   2. Does the model agree with the converter?
%      Innovations e = y - C*x_hat should have zero mean and the std the design
%      expects (sqrt(diag(C*P*C' + Rn))). A large mean = model offset (or a
%      sensor offset); a larger std = Qn/Rn too small or unmodelled dynamics.
%   3. Are the estimates believable?
%      w_hat (disturbances) should be small and steady at the operating point;
%      vCs_hat should match the measured vCs (if the vCs channel is connected).
%   4. (step capture, sepic_capture.py --step) Does the board respond to a duty
%      change like the model? The model alone (no measurements) predicts the
%      response from the estimate at the step; measured and predicted changes
%      are compared per channel: direction, size, and the first periods (a
%      reading that moves in the SAME period as the duty change has no path in
%      the model).
%   5. (recording made by 'on' or 'pi') the first periods after switch-on: what
%      the MPC / PI commanded and how iL1 / vo answered.
%   6. (triggered capture, 'xt') the perturbation: levels before / after, the
%      vo peak deviation and recovery time, and how the disturbance estimates
%      moved; plotted against the time from the trigger.
if ~exist('file', 'var') || isempty(file)
    here   = fileparts(mfilename('fullpath'));
    folder = fullfile(here, '..', '..', '..', 'micro', 'data', 'noise');
    d = dir(fullfile(folder, '*.mat'));
    if isempty(d), error('no captures in %s', folder); end
    [~, i] = max([d.datenum]);
    file = fullfile(folder, d(i).name);
end
c = load(file);
if ~isfield(c, 'kf')
    error('%s has no Kalman columns (captured with the old firmware?)', file);
end
here = fileparts(mfilename('fullpath'));
p = load(fullfile(here, '..', '..', '..', 'micro', 'sepic_duty', 'mpc_params.mat'));

stamp_board = strtrim(char(c.kfstamp));
fprintf('capture : %s\n', file);
fprintf('board kf: %s\nmatlab  : %s\n', stamp_board, p.stamp);
if ~strcmp(stamp_board, p.stamp)
    warning(['The board ran different parameters than mpc_params.mat: ' ...
             're-export and rebuild, or replay with the matching .mat.']);
end

ch  = cellstr(c.ch);
idx = @(n) find(strcmp(ch, n));
n   = size(c.value, 1);
Ts  = 1 / double(c.fs);
t   = (0:n-1)' * Ts * 1e3;                                   % ms

X  = double(c.kX(:));  D0 = double(c.kD0);
y  = [c.value(:, idx('iL1')) - X(1), c.value(:, idx('iL2')) - X(2), c.value(:, idx('vo')) - X(4)];
dd = double(c.duty_applied(:)) - D0;

%% 1. replay in single precision, exactly as the firmware does it
A = p.A; B = p.B; C = p.C; Dd = p.Dd; K = p.K;
xh = single(c.kx0(:));
XH = zeros(n, 7);  E = zeros(n, 3);
for k = 1:n
    XH(k, :) = xh';                                          % x_hat(k|k-1), as logged
    e  = single(y(k, :)') - C*xh - Dd*single(dd(k));
    E(k, :) = e';
    xh = A*xh + B*single(dd(k)) + K*e;
end
rep = [X(3) + XH(:, 3), XH(:, 5), XH(:, 7)];                % same columns as the board's kch
err = max(abs(rep - double(c.kf)), [], 1);
fprintf('\n1. firmware vs MATLAB (max |difference|, board logs 4-5 decimals):\n');
kch = cellstr(c.kch);
for i = 1:3, fprintf('   %-8s %.2e\n', kch{i}, err(i)); end
if all(err < [2e-3 2e-3 2e-4])
    fprintf('   -> the firmware computes the same filter\n');
else
    fprintf('   -> MISMATCH: check the build used this mpc_params.h, and the sample/duty alignment\n');
end

%% 2. innovations
sig = double(p.sig_e(:))';
lbl = {'iL1 [mA]', 'iL2 [mA]', 'vo [mV]'};
fprintf('\n2. innovations (after the first 200 samples):\n');
fprintf('   %-9s %9s %9s %9s %10s\n', '', 'mean', 'std', 'expected', 'lag-1 corr');
k0 = min(200, floor(n/2));
for i = 1:3
    ei = E(k0:end, i);
    r1 = corr(ei(1:end-1), ei(2:end));
    fprintf('   %-9s %9.2f %9.2f %9.2f %10.2f\n', lbl{i}, 1e3*mean(ei), 1e3*std(ei), 1e3*sig(i), r1);
end
fprintf('   good: |mean| << std, std close to expected, lag-1 corr near 0 (white)\n');

%% 3. estimates
fprintf('\n3. estimates (mean over the capture):\n');
fprintf('   w_vL1 %.3f V   w_iCs %.4f A   w_iload %.4f A\n', mean(XH(:, 5:7), 1));
vcs_hat = X(3) + XH(:, 3);
raw_vcs = c.raw(:, idx('vCs'));
if max(raw_vcs) > min(raw_vcs)
    vcs = c.value(:, idx('vCs'));
    fprintf('   vCs_hat %.3f V   measured vCs %.3f V   difference %.3f V\n', mean(vcs_hat), mean(vcs), mean(vcs_hat - vcs));
else
    vcs = nan(n, 1);
    fprintf('   vCs_hat %.3f V   (vCs channel not connected: no comparison)\n', mean(vcs_hat));
end
fprintf('   applied duty %.4f (D0 %.4f)\n', mean(c.duty_applied), D0);

%% 4. step response vs model (only for 'xs' captures: open loop, one duty step)
trig = 'x';
if isfield(c, 'trigger'), trig = strtrim(char(c.trigger)); end
if strcmp(trig, 'xs')
    k1 = find(diff(double(c.cmpa)) ~= 0, 1) + 1;           % first period with the new duty
    if isempty(k1), error('xs capture without a duty change'); end
    kend = min(n, k1 + 600);
    xp = double(XH(k1, :)');                                % x_hat(k1|k1-1): before the step acts
    Yp = zeros(kend - k1 + 1, 3);
    for k = k1:kend                                         % model only, no measurement updates
        Yp(k-k1+1, :) = (double(C)*xp + double(Dd)*dd(k))';
        xp = double(A)*xp + double(B)*dd(k);
    end
    pre  = mean(y(k1-300:k1-1, :), 1);                       % measured level before the step
    Ym   = y(k1:kend, :) - pre;  Yp = Yp - pre;
    ddst = dd(k1) - dd(k1-1);
    win  = 300:min(600, size(Ym,1));                         % 3..6 ms after the step
    fprintf('\n4. duty step %+.4f at sample %d (period k1 = first period with the new duty)\n', ddst, k1);
    fprintf('   %-9s %12s %12s %8s\n', '', 'measured', 'model', 'ratio');
    unit = [1e3 1e3 1];  un = {'mA','mA','V '};
    for i = 1:3
        dm = mean(Ym(win, i));  dp = mean(Yp(win, i));
        fprintf('   %-9s %9.2f %s %9.2f %s %8.2f\n', strtok(lbl{i}), unit(i)*dm, un{i}, unit(i)*dp, un{i}, dm/dp);
    end
    fprintf('   first periods after the step, change from the level before (iL1 mA / iL2 mA / vo mV):\n');
    for j = 0:4
        fprintf('     k1%+d  measured %7.1f %7.1f %7.1f    model %7.1f %7.1f %7.1f\n', j, ...
                1e3*Ym(j+1, :), 1e3*Yp(j+1, :));
    end
    fprintf('   noise (1 sigma): %.1f mA, %.1f mA, %.1f mV per sample\n', 1e3*sig);
    figure('Name', 'step response', 'Position', [80 80 900 700]);
    tt = (0:kend-k1)' * Ts * 1e3;
    for i = 1:3
        subplot(3, 1, i);
        plot(tt, 1e3*Ym(:, i), '.', tt, 1e3*Yp(:, i), 'LineWidth', 1.5); grid on;   % mA, mA, mV
        ylabel(['\Delta ' lbl{i}]);
        if i == 1, legend('measured', 'model (open-loop prediction)'); title(sprintf('duty step %+.3f', ddst)); end
    end
    xlabel('t after the step [ms]');
end

%% 5. recording made by 'on' (MPC) or 'pi' (PI): first periods after switch-on
if any(strcmp(trig, {'on', 'pi'}))
    if strcmp(trig, 'on'), ctl = 'MPC'; else, ctl = 'PI'; end
    fprintf('\n5. %s switch-on recording: first 15 periods\n', ctl);
    fprintf('   %4s %8s %9s %9s %9s\n', 'k', 'duty', 'iL1 [A]', 'iL2 [A]', 'vo [V]');
    for k = 1:min(15, n)
        fprintf('   %4d %8.4f %9.4f %9.4f %9.3f\n', k, c.duty_applied(k), ...
                c.value(k, idx('iL1')), c.value(k, idx('iL2')), c.value(k, idx('vo')));
    end
    sat = find(c.raw(:, idx('iL1')) >= 4095, 1);
    if ~isempty(sat), fprintf('   iL1 ADC saturated from sample %d (%.2f ms)\n', sat, (sat-1)*Ts*1e3); end
end

%% 6. triggered capture ('xt'): the perturbation, ~5 ms before / ~15 ms after
if strcmp(trig, 'xt')
    kt  = double(c.step_k) + 1;                              % MATLAB index of the trigger sample
    tch = '';
    if isfield(c, 'trig_ch'), tch = strtrim(char(c.trig_ch)); end
    fprintf('\n6. triggered capture: %s jump %+.3f A detected at sample %d (t = %.2f ms)\n', ...
            tch, double(c.step), kt - 1, (kt - 1)*Ts*1e3);
    fprintf('   (the detector compares a 0.16 ms mean with a 5 ms mean: it fires a few\n');
    fprintf('    samples after a sharp edge, later for a slow one, e.g. a supply ramping)\n');
    bef = 1:max(1, kt - 150);                               % up to 1.5 ms before the trigger
    aft = max(kt + 1, n - 499):n;                            % the last 5 ms
    sg6  = {c.value(:, idx('vo')), c.value(:, idx('iL1')), c.value(:, idx('iL2')), ...
            double(c.duty_applied(:)), XH(:, 5), XH(:, 7)};
    name = {'vo [V]', 'iL1 [A]', 'iL2 [A]', 'duty', 'w_vL1 [V]', 'w_iload [A]'};
    fprintf('   %-12s %10s %10s %10s\n', '', 'before', 'after', 'change');
    for i = 1:numel(sg6)
        b = mean(sg6{i}(bef));  a = mean(sg6{i}(aft));
        fprintf('   %-12s %10.4f %10.4f %+10.4f\n', name{i}, b, a, a - b);
    end
    vo_m  = movmean(c.value(:, idx('vo')), 50);              % 0.5 ms mean: hides the single-sample spikes
    vb    = mean(c.value(bef, idx('vo')));
    va    = mean(c.value(aft, idx('vo')));
    win   = max(1, kt - 100):n;
    [dv, j] = max(abs(vo_m(win) - vb));
    band  = max(0.05, 0.01*vb);                              % recovered: back within 1 % (>= 50 mV)
    out   = find(abs(vo_m(win) - va) > band, 1, 'last');
    fprintf('   vo (0.5 ms mean): peak deviation %+.3f V at %.2f ms after the trigger\n', ...
            vo_m(win(j)) - vb, (win(j) - kt)*Ts*1e3);
    if isempty(out)
        fprintf('   vo stays within %.0f mV of its final value\n', 1e3*band);
    elseif win(out) >= n - 50
        fprintf('   vo NOT back within %.0f mV by the end of the capture (%.1f ms after the trigger)\n', ...
                1e3*band, (n - kt)*Ts*1e3);
    else
        fprintf('   vo back within %.0f mV of its final value %.2f ms after the trigger\n', ...
                1e3*band, (win(out) - kt)*Ts*1e3);
    end
    if abs(va - vb) > band
        fprintf('   vo final level differs from before by %+.3f V (offset after the perturbation)\n', va - vb);
    end

    figure('Name', 'triggered capture', 'Position', [100 60 900 820]);
    tt = ((1:n)' - kt) * Ts * 1e3;
    subplot(4, 1, 1); plot(tt, c.value(:, idx('vo')), tt, vo_m, 'LineWidth', 1); grid on;
    ylabel('v_o [V]'); legend('samples', '0.5 ms mean'); xline(0, '--', 'HandleVisibility', 'off'); xlim(tt([1 end]));
    title(sprintf('%s   trigger: %s %+.3f A', strrep(file_name_only(file), '_', '\_'), tch, double(c.step)));
    subplot(4, 1, 2); plot(tt, c.value(:, idx('iL1')), tt, c.value(:, idx('iL2'))); grid on;
    ylabel('[A]'); legend('i_{L1}', 'i_{L2}'); xline(0, '--', 'HandleVisibility', 'off'); xlim(tt([1 end]));
    subplot(4, 1, 3); plot(tt, c.duty_applied); grid on; ylabel('duty'); xline(0, '--', 'HandleVisibility', 'off'); xlim(tt([1 end]));
    subplot(4, 1, 4); yyaxis left; plot(tt, XH(:, 5)); ylabel('w_{vL1} [V]');
    yyaxis right; plot(tt, XH(:, 7)); ylabel('w_{iload} [A]'); grid on; xline(0, '--', 'HandleVisibility', 'off'); xlim(tt([1 end]));
    xlabel('t from the trigger [ms]');
end

%% plots
figure('Name', 'kf_replay', 'Position', [60 60 1150 820]);
for i = 1:3
    subplot(4, 2, 2*i-1);
    plot(t, 1e3*E(:, i)); hold on; grid on;
    yline(1e3*[-2 2]*sig(i), 'r--'); ylabel(['innov ' lbl{i}]);
    if i == 1, title('innovations (dashed: \pm2\sigma expected)'); end
end
subplot(4, 2, 7); plot(t, c.duty_applied); grid on; ylabel('duty'); xlabel('t [ms]');

subplot(4, 2, 2); plot(t, vcs_hat, t, vcs); grid on; ylabel('v_{Cs} [V]');
legend('estimate', 'measured'); title('estimates');
subplot(4, 2, 4); plot(t, XH(:, 5)); grid on; ylabel('w_{vL1} [V]');
subplot(4, 2, 6); plot(t, XH(:, 6)); grid on; ylabel('w_{iCs} [A]');
subplot(4, 2, 8); plot(t, XH(:, 7)); grid on; ylabel('w_{iload} [A]'); xlabel('t [ms]');

function s = file_name_only(f)
    [~, s] = fileparts(f);
end
