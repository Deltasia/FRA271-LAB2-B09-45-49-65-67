function S = stepper_analyze_results(outDir)
%STEPPER_ANALYZE_RESULTS  Mean/std over repeats + all figures of the Process Plan.
%   S = stepper_analyze_results('Automation/Data/<run folder>')
%
%   Exp A : A1 Pulse Frequency - Actual Speed      A2 Pulse Frequency - Position Error
%           A3 Pulse Frequency - Loss Step         A4 Time - Actual Position (per mode)
%           A5 Commanded RPM - Actual RPM (all modes on y = x)
%   Exp B : B1 Acceleration - Position Error       B2 Acceleration - Loss Step
%           B3 Acceleration - f at Loss Step       B4 time series of one run:
%              Acceleration cmd vs actual / STEP freq -> speed tracking / error + loss step
%   Tables: summaryA.csv, summaryB.csv (mean, std, n of every metric)

L = load(fullfile(outDir, 'summary.mat'));
T = L.T;  cfg = L.cfg;

% ---- clean: cell columns with empty entries -> numeric NaN ----
vn = T.Properties.VariableNames;
for k = 1:numel(vn)
    c = T.(vn{k});
    if iscell(c) && all(cellfun(@(x) isempty(x) || (isnumeric(x) || islogical(x)) && isscalar(x), c))
        x = nan(numel(c), 1);
        ok = ~cellfun(@isempty, c);
        x(ok) = cellfun(@double, c(ok));
        T.(vn{k}) = x;
    end
end
% ---- drop runs whose log was empty / too short (not used for mean/std) ----
if ismember('valid', vn)
    good = T.valid == 1;
else
    good = ~isnan(T.w_act_mean);
end
if any(~good)
    bad = T(~good, :);
    for k = 1:height(bad)
        fprintf('Excluded invalid run: %s %s value=%g rep=%d (%s)\n', bad.exp{k}, ...
            cfg.modes.name{bad.modeIdx(k)}, bad.value(k), bad.rep(k), bad.file(k));
    end
    writetable(bad, fullfile(outDir, 'excluded_runs.csv'));
end
T = T(good, :);
figDir = fullfile(outDir, 'Figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end
metrics = {'w_act_mean','w_cmd_th','rpm_act','rpm_cmd','speedErr_pct','err_ss_mean', ...
           'err_ss_rms','err_max','lossSteps','lossSteps_run','lossSteps_stop','f_at_loss','accel_act','accel_cmd','noise_w_std'};
S = struct();
cols = lines(numel(cfg.modes.name));

%% ================= Experiment A =================
TA = T(strcmp(T.exp, 'A'), :);
if ~isempty(TA)
    GA = groupsummary(TA, {'modeIdx','value'}, {'mean','std'}, metrics);
    GA.modeName = reshape(string(cfg.modes.name(GA.modeIdx)), [], 1);
    writetable(GA, fullfile(outDir, 'summaryA.csv'));
    writetable(GA, fullfile(outDir, 'summary.xlsx'), 'Sheet', 'ExpA_mean_std');
    S.A = GA;
    modes = unique(GA.modeIdx)';

    % A1 frequency -> speed
    f1 = figure('Name','A1 Pulse Frequency - Actual Speed','Color','w'); hold on; grid on;
    for m = modes
        g = GA(GA.modeIdx == m, :);
        errorbar(g.value, g.mean_w_act_mean, g.std_w_act_mean, 'o-', 'Color', cols(m,:), ...
            'LineWidth', 1.4, 'DisplayName', [cfg.modes.name{m} ' measured']);
        plot(g.value, g.mean_w_cmd_th, '--', 'Color', cols(m,:), 'HandleVisibility', 'off');
    end
    xlabel('Pulse frequency f_{STEP} [Hz]'); ylabel('Actual speed \omega [rad/s]');
    title({'A1: Pulse Frequency - Actual Speed', 'dashed = theory \omega = 2\pi f/(N_{fs}\mu)'});
    legend('Location','northwest'); saveFig(f1, figDir, 'A1_freq_speed');

    % A2 frequency -> position error
    f2 = figure('Name','A2 Pulse Frequency - Position Error','Color','w');
    tl = tiledlayout(f2, 1, 2);
    nexttile; hold on; grid on;
    for m = modes
        g = GA(GA.modeIdx == m, :);
        errorbar(g.value, g.mean_err_ss_rms, g.std_err_ss_rms, 'o-', 'Color', cols(m,:), ...
            'LineWidth', 1.4, 'DisplayName', cfg.modes.name{m});
    end
    xlabel('f_{STEP} [Hz]'); ylabel('RMS position error (running) [deg]'); legend('Location','best');
    nexttile; hold on; grid on;
    for m = modes
        g = GA(GA.modeIdx == m, :);
        errorbar(g.value, g.mean_err_max, g.std_err_max, 's-', 'Color', cols(m,:), 'LineWidth', 1.4);
    end
    xlabel('f_{STEP} [Hz]'); ylabel('Max |position error| [deg]');
    title(tl, 'A2: Pulse Frequency - Position Error'); saveFig(f2, figDir, 'A2_freq_error');

    % A3 frequency -> loss step
    f3 = figure('Name','A3 Pulse Frequency - Loss Step','Color','w'); hold on; grid on;
    for m = modes
        g = GA(GA.modeIdx == m, :);
        errorbar(g.value, g.mean_lossSteps, g.std_lossSteps, 'o-', 'Color', cols(m,:), ...
            'LineWidth', 1.4, 'DisplayName', cfg.modes.name{m});
    end
    xlabel('f_{STEP} [Hz]'); ylabel('Loss step [full steps] (after stop)');
    title('A3: Pulse Frequency - Loss Step'); legend('Location','best');
    saveFig(f3, figDir, 'A3_freq_loss');

    % A4 time -> actual position (highest frequency, repeat 1)
    f4 = figure('Name','A4 Time - Actual Position','Color','w');
    tl = tiledlayout(f4, 'flow');
    for m = modes
        sel = TA(TA.modeIdx == m & TA.rep == 1, :);
        [~, i] = max(sel.value);
        R = load(sel.file(i));
        nexttile; hold on; grid on;
        plot(R.D.t, R.D.th_cmd, 'k--', 'DisplayName', '\theta_{cmd}');
        plot(R.D.t, R.D.th_act, 'Color', cols(m,:), 'LineWidth', 1.2, 'DisplayName', '\theta_{act}');
        title(sprintf('%s, f = %d Hz', cfg.modes.name{m}, sel.value(i)));
        xlabel('t [s]'); ylabel('\theta [deg]');
    end
    legend('Location','northwest');
    title(tl, 'A4: Time - Actual Position (STEP signal - position tracking)');
    saveFig(f4, figDir, 'A4_time_position');

    % A5 commanded rpm vs actual rpm
    f5 = figure('Name','A5 Commanded vs Actual RPM','Color','w'); hold on; grid on;
    for m = modes
        g = GA(GA.modeIdx == m, :);
        plot(abs(g.mean_rpm_cmd), abs(g.mean_rpm_act), 'o', 'Color', cols(m,:), 'MarkerFaceColor', cols(m,:), ...
            'DisplayName', cfg.modes.name{m});
    end
    lim = [min(abs(GA.mean_rpm_cmd))*0.8, max(abs([GA.mean_rpm_cmd; GA.mean_rpm_act]))*1.05];
    plot(lim, lim, 'k--', 'DisplayName', 'ideal y = x');
    set(gca, 'XScale', 'log', 'YScale', 'log');
    xlabel('Commanded speed [RPM] = 60 f/(N_{fs}\mu)'); ylabel('Actual speed [RPM]');
    title('A5: Speed depends on f/\mu only (all modes)'); legend('Location','northwest');
    saveFig(f5, figDir, 'A5_rpm_cmd_vs_act');
end

%% ================= Experiment B =================
TB = T(strcmp(T.exp, 'B'), :);
if ~isempty(TB)
    GB = groupsummary(TB, {'value'}, {'mean','std'}, [metrics {'lossDetected'}]);
    writetable(GB, fullfile(outDir, 'summaryB.csv'));
    writetable(GB, fullfile(outDir, 'summary.xlsx'), 'Sheet', 'ExpB_mean_std');
    S.B = GB;
    a = GB.value;

    f6 = figure('Name','B1-B3 Acceleration results','Color','w');
    tl = tiledlayout(f6, 1, 3);
    nexttile; errorbar(a, GB.mean_err_max, GB.std_err_max, 'o-', 'LineWidth', 1.4); grid on;
    xlabel('Acceleration [Hz/s]'); ylabel('Max |position error| [deg]');
    title('B1: Acceleration - Position Error');
    nexttile; hold on;
    errorbar(a, GB.mean_lossSteps_run, GB.std_lossSteps_run, 'o-', 'LineWidth', 1.4, ...
        'DisplayName', 'before stop (accel/speed)');
    errorbar(a, GB.mean_lossSteps, GB.std_lossSteps, 's--', 'LineWidth', 1.2, ...
        'DisplayName', 'total after stop');
    grid on; legend('Location','northwest');
    xlabel('Acceleration [Hz/s]'); ylabel('Loss step [full steps]');
    title('B2: Acceleration - Loss Step');
    nexttile; errorbar(a, GB.mean_f_at_loss, GB.std_f_at_loss, 'o-', 'LineWidth', 1.4); grid on;
    xlabel('Acceleration [Hz/s]'); ylabel('f_{STEP} at loss step [Hz]');
    title('B3: Acceleration - f at Loss Step (NaN = no loss)');
    title(tl, sprintf('Experiment B (%s, f %d -> %d Hz)', cfg.modes.name{cfg.expB.mode}, ...
        cfg.expB.fStart, cfg.expB.fMax));
    saveFig(f6, figDir, 'B1_B3_accel_results');

    % B4: time series - one run without loss and the first run with loss
    pick = TB(TB.rep == 1, :);
    iLoss = find(pick.lossDetected, 1, 'first');
    iOK   = find(~pick.lossDetected, 1, 'last');
    for i = [iOK iLoss]
        R = load(pick.file(i));  D = R.D;
        f7 = figure('Name', sprintf('B4 a = %d Hz/s', pick.value(i)), 'Color', 'w');
        tl = tiledlayout(f7, 3, 1);
        nexttile; hold on; grid on;
        plot(D.t, D.acc_cmd, 'k--'); plot(D.t, D.acc_act, 'b');
        ylabel('\alpha [rad/s^2]'); legend('command','actual'); title('Acceleration command - actual');
        nexttile; hold on; grid on;
        plot(D.t, D.w_cmd, 'k--'); plot(D.t, D.w_act, 'b');
        ylabel('\omega [rad/s]'); legend('from STEP freq','actual'); title('STEP frequency - actual speed (speed tracking)');
        nexttile; hold on; grid on;
        yyaxis left;  plot(D.t, D.err_deg); ylabel('position error [deg]');
        yyaxis right; plot(D.t, D.loss_fs); ylabel('cumulative loss [full steps]');
        if ~isnan(pick.f_at_loss(i)), xline(pick.t_at_loss(i) + cfg.tHome, 'r:', sprintf('loss @ %.0f Hz', pick.f_at_loss(i))); end
        xlabel('t [s]'); title('Position error - loss step');
        title(tl, sprintf('B4: a = %d Hz/s, repeat 1', pick.value(i)));
        saveFig(f7, figDir, sprintf('B4_timeseries_a%d', pick.value(i)));
    end
end

fprintf('Figures saved to %s\n', figDir);
end

function saveFig(f, figDir, name)
try, theme(f, 'light'); catch, end   % white background for the report
exportgraphics(f, fullfile(figDir, [name '.png']), 'Resolution', 150);
savefig(f, fullfile(figDir, [name '.fig']));
end
