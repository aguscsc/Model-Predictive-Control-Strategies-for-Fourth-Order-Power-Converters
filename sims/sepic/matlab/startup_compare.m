%% startup_compare.m -- start the SEPIC from zero (MPC_startup.slx) three ways
% MPC_startup.slx is a copy of MPC_simulation.slx with:
%   - L1, L2, Cs, Co starting at 0 (discharged), Vin applied at t = 0
%   - no Vin / load steps
%   - a "startup supervisor" block between the controllers and the PWM
%   - the MPC block takes a vo reference r (deviation from X(4))
%
% Sequence: 0 .. t_pre gate off (Cs precharges through L1-Cs-L2), then
%   mode 0: MPC straight away                        (what NOT to do)
%   mode 1: open-loop duty ramp 0 -> D over t_ramp, hand over to MPC
%           when the ramp is done and |vo - 20| < band
%   mode 2: MPC from t_pre, vo reference ramped 0 -> 20 V over t_ramp
MPC_vcs;                                 % builds kf, mpc, X, D, M ... (clears the workspace)
close all;

mpc.Tr = M \ [zeros(4,1); 1];            % target for a vo reference: xs, ds per volt of r

% optional: retune the Kalman here without touching MPC_vcs.m
%   1 = as in MPC_vcs.m (retuned 2026-11-30, Ms 1.36). Before the retune, the old Qn
%       gave Ms 6.8 / PM ~9 deg and a rail-to-rail oscillation; 0.01 fixed it.
qn_scale = 1;
if qn_scale ~= 1
    Pk   = idare(Ada', Cda', Qn*qn_scale, Rn);
    kf.K = Ada*Pk*Cda' / (Cda*Pk*Cda' + Rn);
    fprintf('Qn x %g -> observer |z|: %s\n', qn_scale, mat2str(sort(abs(eig(Ada - kf.K*Cda)))', 3));
end

su.Vo     = X(4);
su.D      = D;
su.t_pre  = 2e-3;                        % s, gate off while Cs precharges
su.t_ramp = 10e-3;                       % s, duty ramp (mode 1) or reference ramp (mode 2)
su.band   = 1.0;                         % V, handover window around 20 V (mode 1)
su.Tstop  = 40e-3;

names = {'0: MPC from zero', '1: duty ramp + handover', '2: MPC, reference ramp'};
RES = struct();
for md = 0:2
    su.mode = md;
    out = sim('MPC_startup', 'ReturnWorkspaceOutputs', 'on');
    r.t   = out.vo_log.time;
    r.vo  = out.vo_log.signals.values(:);
    r.il1 = out.il1_log.signals.values(:);
    r.il2 = out.il2_log.signals.values(:);
    r.vcs = out.vcs_log.signals.values(:);
    r.d   = out.d_log.signals.values(:);
    r.mode= out.mode_log.signals.values(:);
    r.w   = squeeze(out.xh_log.signals.values(5:7,:,:))';   % one row per sample
    r.il1pk = max(out.il1_c.signals.values);
    r.vcspk = max(out.vcs_c.signals.values);
    RES(md+1).r = r;

    ok  = abs(r.vo - su.Vo) > 0.01*su.Vo;              % outside +-1 %
    kst = find(ok, 1, 'last');
    if kst == numel(r.t), tset = NaN; else, tset = r.t(kst+1); end
    tho = r.t(find(r.mode == 2, 1));
    fprintf('\n%s\n', names{md+1});
    fprintf('  peak iL1 %.2f A (continuous)   peak vCs %.1f V   max vo %.2f V\n', r.il1pk, r.vcspk, max(r.vo));
    fprintf('  vo within 1%% for good after %.1f ms   MPC on at %.1f ms   final vo %.3f V\n', ...
            tset*1e3, tho*1e3, mean(r.vo(end-100:end)));
    fprintf('  duty on a limit (MPC on): %.0f %% of samples   |w| max after MPC on: %s\n', ...
            100*mean(r.mode == 2 & (r.d <= mpc.dmin+1e-9 | r.d >= mpc.dmax-1e-9))/max(mean(r.mode==2),eps), ...
            mat2str(max(abs(r.w(r.mode==2,:)),[],1), 3));
end

%% plots
figure('Name', 'start-up from zero', 'Position', [50 50 1200 800]);
lab = {'v_o [V]', 'i_{L1} [A]', 'v_{Cs} [V]', 'duty'};
for md = 1:3
    r = RES(md).r;  t = r.t*1e3;
    sig = {r.vo, r.il1, r.vcs, r.d};
    for j = 1:4
        subplot(4, 3, 3*(j-1)+md);
        plot(t, sig{j}); grid on; hold on;
        if j == 1, yline(su.Vo, '--'); title(names{md}); end
        if j == 2, yline(1.35, 'r:'); end            % INA240 + ADC range limit
        xline(su.t_pre*1e3, ':');
        tho = r.t(find(r.mode == 2, 1))*1e3;
        if ~isempty(tho), xline(tho, 'g:'); end
        if md == 1, ylabel(lab{j}); end
        if j == 4, xlabel('t [ms]'); end
    end
end

figure('Name', 'disturbance estimates during start-up');
for md = 1:3
    subplot(3,1,md); plot(RES(md).r.t*1e3, RES(md).r.w); grid on;
    ylabel(names{md}(1)); legend('v_{L1} [V]', 'i_{Cs} [A]', 'i_{load} [A]');
end
xlabel('t [ms]');
