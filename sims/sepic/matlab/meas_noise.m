%% meas_noise.m -- sensor noise from LaunchPad captures -> sigmas for Rn
% Reads every capture saved by micro/tools/sepic_capture.py (.mat files in
% micro/data/noise), estimates the noise std of each measured channel and
% prints the Rn line for MPC_vcs.m.
%
% Sensor noise gives Rn (measurement noise), NOT Qn: Qn is how wrong the
% MODEL is from one sample to the next, which the sensors cannot show
% directly. See the note printed at the end.
%
% Three estimates per channel (they should agree for clean white noise):
%   std     plain standard deviation after removing the mean
%           -> inflated by slow drift and by spikes
%   robust  1.4826*MAD (median absolute deviation): what the std would be
%           for Gaussian noise, ignoring spikes  <- used for Rn
%   diff    std(diff(x))/sqrt(2): ignores slow drift (only sample-to-sample
%           changes), still sensitive to spikes
% plus the quantisation floor (1 ADC count = gain): gain/sqrt(12).
clear; clc;

%% ================ load captures ===================================
here   = fileparts(mfilename('fullpath'));
folder = fullfile(here, '..', '..', '..', 'micro', 'data', 'noise');
files  = dir(fullfile(folder, '*.mat'));
if isempty(files)
    error('no captures in %s (run micro/tools/sepic_capture.py first)', folder);
end

meas   = {'iL1', 'iL2', 'vo'};        % the outputs y of the Kalman filter (order of Cy)
spikeK = 5;                           % sample is a spike if |x - median| > spikeK * robust std

nf = numel(files);
sig_robust = nan(nf, numel(meas));    % one row per capture

%% ================ per-capture statistics ===========================
for f = 1:nf
    c  = load(fullfile(folder, files(f).name));
    ch = cellstr(c.ch);
    fprintf('\n=== %s  (duty %.3f, Vin %g V, R %g ohm, %d samples)\n', ...
            files(f).name, c.duty, c.vin, c.load, size(c.raw, 1));
    if ~isempty(c.note), fprintf('    note: %s\n', c.note); end
    fprintf('    %-4s %9s %9s %9s %9s %9s %8s\n', 'ch', 'mean', 'std', 'robust', 'diff', 'quant', 'spikes');

    for k = 1:numel(ch)
        raw = double(c.raw(:, k));
        x   = c.value(:, k);
        g   = abs(c.gain(k));                      % units per count

        if max(raw) == min(raw)                    % constant -> not connected
            fprintf('    %-4s  constant at %d counts: not connected, skipped\n', ch{k}, raw(1));
            continue
        end

        s_std    = std(x);
        s_robust = 1.4826 * median(abs(x - median(x)));
        s_diff   = std(diff(x)) / sqrt(2);
        s_quant  = g / sqrt(12);
        nspike   = sum(abs(x - median(x)) > spikeK * s_robust);

        fprintf('    %-4s %9.4f %9.5f %9.5f %9.5f %9.5f %8d\n', ...
                ch{k}, mean(x), s_std, s_robust, s_diff, s_quant, nspike);

        j = find(strcmp(meas, ch{k}));
        if ~isempty(j), sig_robust(f, j) = s_robust; end
    end

    if c.errors ~= 0
        fprintf('    WARNING: %d ADC errors during this capture\n', c.errors);
    end

    %% plots: time trace, histogram with the Gaussian of the robust sigma, spectrum
    figure('Name', files(f).name, 'Position', [50 50 1100 750]);
    t = c.t(:) * 1e3;
    for j = 1:numel(meas)
        k = find(strcmp(ch, meas{j}));
        x = c.value(:, k) - median(c.value(:, k));
        s = sig_robust(f, j);

        subplot(numel(meas), 3, 3*j-2);
        plot(t, x); grid on; ylabel(['\Delta ' meas{j}]);
        if j == numel(meas), xlabel('t [ms]'); end

        subplot(numel(meas), 3, 3*j-1);
        histogram(x, 'BinWidth', abs(c.gain(k)), 'Normalization', 'pdf'); hold on;   % 1 bin = 1 ADC count
        xx = linspace(min(x), max(x), 200);
        plot(xx, exp(-xx.^2/(2*s^2))/(s*sqrt(2*pi)), 'LineWidth', 1.5); grid on;
        title(sprintf('\\sigma_{robust} = %.3g', s));

        subplot(numel(meas), 3, 3*j);                          % one-sided amplitude spectrum
        n = numel(x);  X = abs(fft(x - mean(x))) / n;
        fr = (0:floor(n/2)) * c.fs / n;
        semilogy(fr(2:end)/1e3, 2*X(2:floor(n/2)+1)); grid on; xlim([0 c.fs/2e3]);   % skip DC (zero after mean removal)
        title('spectrum (flat = white noise)');
        if j == numel(meas), xlabel('f [kHz]'); end
    end
end

%% ================ result: sigmas for Rn ============================
% If there are several captures, take the median of each channel's
% sigma: one bad capture does not move it.
sig = median(sig_robust, 1, 'omitnan');
fprintf('\n=== measurement noise for the Kalman filter (median of %d capture(s))\n', nf);
for j = 1:numel(meas)
    fprintf('    sig_%-3s = %.4g\n', meas{j}, sig(j));
end
fprintf('\n    paste into MPC_vcs.m:\n');
fprintf('    Rn = diag([%.3g, %.3g, %.3g].^2);   %% iL1 [A], iL2 [A], vo [V], from meas_noise.m\n', sig);

fprintf(['\nNote on Qn: the sensors give Rn only. Qn (process noise) is a tuning\n' ...
         'choice; with Rn now measured, Qn sets how fast the filter trusts the\n' ...
         'measurements over the model. Once the filter runs on real data, check it\n' ...
         'with the innovations e = y - C*x_hat: their std should match\n' ...
         'sqrt(diag(C*P*C'' + Rn)); if they are larger, Qn is too small.\n']);
