function outDir = analyze_pwm_lpf(out, baseDir, outDir)
%ANALYZE_PWM_LPF  Split the PWM test run into one file per PWM per trial (motor speed noise).
%   outDir = analyze_pwm_lpf(out)            % 'out' from MotorXploer.slx, saves next to this file
%   outDir = analyze_pwm_lpf(out, baseDir)   % saves in baseDir/PWMlowpass/run_<time>/
%   analyze_pwm_lpf(out, [], runFolder)      % re-analyze into an existing run folder
%
%   Main goal: record the motor angular velocity at each PWM to get its noise, for
%   designing a low-pass filter for the speed.
%
%   Output folder PWMlowpass/run_YYYYMMDD_HHMMSS/:
%     PWM000_trial1.csv/.mat ... PWM100_trial2.csv/.mat  - samples of each 5 s recording
%         t, t_sim, Velocity, Velocity_noise (= Velocity - mean of that recording),
%         Current_A, Current_LPF_A, Current_ADC, PWM_echo
%     summary.csv          - mean / SD of every column for each PWM and trial
%                            (Velocity_std = speed noise SD)
%     velocity_noise_fft.csv - amplitude spectrum of the speed noise, one column per PWM
%     velocity_plots.png/.fig
%     raw_out.mat          - the full simulation output

if nargin < 2 || isempty(baseDir), baseDir = fileparts(mfilename('fullpath')); end
if nargin >= 3 && ~isempty(outDir)
    % re-analyze into an existing run folder: analyze_pwm_lpf(out, [], 'PWMlowpass/run_...')
    if ~isfolder(outDir), mkdir(outDir); end
else
    outDir = fullfile(baseDir, 'PWMlowpass', "run_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    mkdir(outDir);
end
if ~isfile(fullfile(outDir, 'raw_out.mat'))
    save(fullfile(outDir, 'raw_out.mat'), 'out', '-v7.3');
end

lo  = out.logsout;
val = @(n) lo.getElement(n).Values;
sRec = val('pt_rec'); sD = val('pt_duty'); sT = val('pt_trial');
t   = sRec.Time;
at  = @(ts) interp1(ts.Time, double(squeeze(ts.Data)), t, 'previous', 'extrap');
REC = double(squeeze(sRec.Data)) > 0.5;
D   = at(sD);
TR  = at(sT);
Fs  = 1 / median(diff(t));

% signals to save (skipped if not logged)
sig = {'Motor Angular Velocity', 'Velocity'
       'Current (A)',            'Current_A'
       'Current LPF (A)',        'Current_LPF_A'
       'Current (PA1)',          'Current_ADC'
       'PWM Range (echo)',       'PWM_echo'};
names = lo.getElementNames;
X = table();
for k = 1:size(sig, 1)
    if any(strcmp(names, sig{k, 1}))
        X.(sig{k, 2}) = at(val(sig{k, 1}));
    end
end
if ~any(strcmp(X.Properties.VariableNames, 'Velocity'))
    error('"Motor Angular Velocity" is not logged.');
end

% one file per (PWM, trial)
pairs = unique([D(REC) TR(REC)], 'rows');
S = table();
W = cell(size(pairs, 1), 1);
for p = 1:size(pairs, 1)
    idx = REC & D == pairs(p, 1) & TR == pairs(p, 2);
    T = [table(t(idx) - t(find(idx, 1)), t(idx), 'VariableNames', {'t', 't_sim'}), X(idx, :)];
    T = addvars(T, T.Velocity - mean(T.Velocity), 'After', 'Velocity', 'NewVariableNames', 'Velocity_noise');
    base = sprintf('PWM%03d_trial%d', round(pairs(p, 1)), round(pairs(p, 2)));
    writetable(T, fullfile(outDir, base + ".csv"));
    save(fullfile(outDir, base + ".mat"), 'T');
    W{p} = T;

    r = table(pairs(p, 1), pairs(p, 2), height(T), 'VariableNames', {'PWM_pct', 'Trial', 'N'});
    cols = setdiff(T.Properties.VariableNames, {'t', 't_sim', 'Velocity_noise'}, 'stable');
    for c = 1:numel(cols)
        r.([cols{c} '_mean']) = mean(T.(cols{c}));
        r.([cols{c} '_std'])  = std(T.(cols{c}));
    end
    S = [S; r]; %#ok<AGROW>
end
writetable(S, fullfile(outDir, 'summary.csv'));
disp(S(:, intersect({'PWM_pct','Trial','N','Velocity_mean','Velocity_std'}, S.Properties.VariableNames, 'stable')));

% speed noise spectrum per PWM (both trials averaged)
duties = unique(pairs(:, 1))';
F = table();
for i = 1:numel(duties)
    A = [];
    for p = find(pairs(:, 1) == duties(i))'
        [f, a] = ampSpectrum(W{p}.Velocity_noise, Fs);
        if isempty(A), A = a; fr = f; else, n = min(numel(A), numel(a)); A = A(1:n) + a(1:n); fr = fr(1:n); end
    end
    A = A / sum(pairs(:, 1) == duties(i));
    if i == 1, F.Freq_Hz = fr; end
    n = min(height(F), numel(A));
    F = F(1:n, :);
    F.(sprintf('PWM%03d', round(duties(i)))) = A(1:n);
end
writetable(F, fullfile(outDir, 'velocity_noise_fft.csv'));

%% Plots
fig = figure('Name', 'PWM test - motor speed', 'Color', 'w', 'Position', [40 40 1600 800]);
tl = tiledlayout(2, numel(duties) + 1, 'TileSpacing', 'compact');
title(tl, sprintf('Motor speed noise: %s', outDir), 'Interpreter', 'none', 'FontSize', 9);
c = lines(2);
for i = 1:numel(duties)
    % speed vs time
    nexttile(tl, i); hold on; grid on; box on;
    for p = find(pairs(:, 1) == duties(i))'
        T = W{p}; j = min(pairs(p, 2), 2);
        plot(T.t, T.Velocity, 'Color', c(j,:), 'DisplayName', ...
            sprintf('trial %d (SD %.3g)', pairs(p, 2), std(T.Velocity)));
    end
    title(sprintf('PWM %g %%', duties(i))); xlabel('t (s)');
    if i == 1, ylabel('Angular velocity'); end
    legend('Location', 'best', 'FontSize', 7);
    % noise spectrum
    nexttile(tl, numel(duties) + 1 + i); hold on; grid on; box on;
    plot(F.Freq_Hz, F.(sprintf('PWM%03d', round(duties(i)))));
    set(gca, 'YScale', 'log'); xlim([0 Fs/2]);
    xlabel('Frequency (Hz)');
    if i == 1, ylabel('Noise amplitude (FFT)'); end
    title('Speed noise FFT');
end
nexttile(tl, numel(duties) + 1); hold on; grid on; box on;
errorbar(S.PWM_pct + 0.8*(S.Trial - 1.5), S.Velocity_mean, S.Velocity_std, 'o', 'MarkerFaceColor', 'auto');
xlabel('PWM (%)'); ylabel('Angular velocity'); title('Mean \pm SD');
nexttile(tl, 2*(numel(duties) + 1)); hold on; grid on; box on;
bar(categorical(compose('%g%% t%d', S.PWM_pct, S.Trial), compose('%g%% t%d', S.PWM_pct, S.Trial)), S.Velocity_std);
ylabel('Speed noise SD'); title('Noise SD');

savefig(fig, fullfile(outDir, 'velocity_plots.fig'));
exportgraphics(fig, fullfile(outDir, 'velocity_plots.png'), 'Resolution', 150);
fprintf('Saved %d recordings to %s\n', size(pairs, 1), outDir);
end

function [f, A] = ampSpectrum(x, Fs)
% one-sided amplitude spectrum with a Hann window (mean removed)
x = x(:) - mean(x);
n = numel(x);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/n);
X = fft(x .* w) / sum(w);
h = 1:floor(n/2) + 1;
A = abs(X(h)); A(2:end) = 2*A(2:end);
f = (h - 1)' * Fs / n;
end
