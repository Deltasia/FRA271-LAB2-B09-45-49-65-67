function R = noload_report_analysis(runDir)
%NOLOAD_REPORT_ANALYSIS  Numbers + figures for the Lab 2.1 no-load summary.
%   R = noload_report_analysis                     % newest noload_* folder with raw_out.mat
%   R = noload_report_analysis('noload_20261120_010618')
%
%   Uses: raw_out.mat of the automatic no-load test (7 rounds x 5 PWM freq x duty 0:10:100),
%         current calibration I = 0.031405*ADC - 66.0045 (CalibrateCurrent/),
%         Butterworth LPF order 2, fc 20 Hz (Velocity LPF block).
%   Output: <runDir>/report/  fig1..fig7 (.png), tables (.csv), numbers.json

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(runDir)
    d = dir(fullfile(here, 'noload_*')); d = d([d.isdir]);
    d = d(arrayfun(@(x) isfile(fullfile(x.folder, x.name, 'raw_out.mat')) && ...
        isfile(fullfile(x.folder, x.name, 'summary_all.csv')), d));
    [~, i] = max([d.datenum]); runDir = fullfile(d(i).folder, d(i).name);
elseif ~isfolder(runDir)
    runDir = fullfile(here, runDir);
end
od = fullfile(runDir, 'report'); if ~isfolder(od), mkdir(od); end
A_CAL = 0.031405; B_CAL = -66.0045;          % current calibration (A per count, A)
FC = 20; ORDER = 2;                           % speed low-pass filter (Velocity LPF block)

S  = load(fullfile(runDir, 'raw_out.mat')); lo = S.out.logsout;
v  = lo.getElement('Motor Angular Velocity').Values;
t  = v.Time; w = double(squeeze(v.Data));
Ts = median(diff(t)); Fs = 1/Ts;
at = @(n) interp1(lo.getElement(n).Values.Time, double(squeeze(lo.getElement(n).Values.Data)), t, 'previous', 'extrap');
adc = at('Current (PA1)'); I = A_CAL*adc + B_CAL;
REC = at('seq_rec') > 0.5; RD = at('seq_round'); FQ = at('seq_freq'); DU = at('seq_duty');
E   = at('PWM Range (echo)');

freqs = unique(FQ(REC))'; duties = unique(DU(REC))'; nR = max(RD(REC));
c = lines(numel(freqs));
fname = @(f) sprintf('%g Hz', f);

%% Per point (round x freq x duty)
P = table();
for r = 1:nR
    for f = freqs
        for dd = duties
            ix = REC & RD == r & FQ == f & DU == dd;
            if ~any(ix), continue; end
            P = [P; table(r, f, dd, sum(ix), mean(w(ix)), std(w(ix)), mean(I(ix)), std(I(ix)), median(E(ix)), ...
                'VariableNames', {'Round','Freq_Hz','Duty_pct','N','Vel_mean','Vel_std','I_mean_A','I_std_A','PWM_echo'})]; %#ok<AGROW>
        end
    end
end
writetable(P, fullfile(od, 'points_all_rounds.csv'));

% mean over rounds
G = groupsummary(P, {'Freq_Hz', 'Duty_pct'}, {'mean', 'std'}, {'Vel_mean', 'I_mean_A', 'Vel_std', 'I_std_A'});
G.Vel_CV_pct = 100*G.std_Vel_mean ./ abs(G.mean_Vel_mean); G.Vel_CV_pct(G.Duty_pct == 0) = NaN;
G.Speed_rpm  = abs(G.mean_Vel_mean) * 60/(2*pi);
writetable(G, fullfile(od, 'mean_over_rounds.csv'));

%% Linear fit speed vs duty (moving region) and dead zone
FIT = table();
for f = freqs
    q = G(G.Freq_Hz == f & G.Duty_pct >= 30, :);
    p = polyfit(q.Duty_pct, abs(q.mean_Vel_mean), 1);
    yhat = polyval(p, q.Duty_pct);
    R2 = 1 - sum((abs(q.mean_Vel_mean) - yhat).^2)/sum((abs(q.mean_Vel_mean) - mean(abs(q.mean_Vel_mean))).^2);
    FIT = [FIT; table(f, p(1), p(2), -p(2)/p(1), R2, 'VariableNames', ...
        {'Freq_Hz','Slope_rads_per_pct','Intercept_rads','Deadzone_pct','R2'})]; %#ok<AGROW>
end
writetable(FIT, fullfile(od, 'speed_duty_fit.csv'));

% frequency effect: speed relative to 2000 Hz
FE = table();
for dd = duties(duties >= 20)
    ref = abs(G.mean_Vel_mean(G.Freq_Hz == 2000 & G.Duty_pct == dd));
    row = table(dd, 'VariableNames', {'Duty_pct'});
    for f = freqs
        row.(sprintf('f%g', f)) = 100*(abs(G.mean_Vel_mean(G.Freq_Hz == f & G.Duty_pct == dd)) - ref)/ref;
    end
    FE = [FE; row]; %#ok<AGROW>
end
writetable(FE, fullfile(od, 'speed_vs_2kHz_pct.csv'));

%% Spectra of speed at each PWM frequency (duty 50 %, averaged over rounds)
SPD = struct(); dSel = 50;
for k = 1:numel(freqs)
    A = 0;
    for r = 1:nR
        ix = REC & RD == r & FQ == freqs(k) & DU == dSel;
        [ff, a] = ampSpec(w(ix), Fs);
        if isscalar(A), A = a; else, n = min(numel(A), numel(a)); A = A(1:n) + a(1:n); ff = ff(1:n); end
    end
    SPD(k).f = ff(1:numel(A)); SPD(k).A = A/nR;
    rot = abs(G.mean_Vel_mean(G.Freq_Hz == freqs(k) & G.Duty_pct == dSel))/(2*pi);
    ok = SPD(k).f > 1; fo = SPD(k).f(ok); ao = SPD(k).A(ok); [pk, ip] = max(ao);
    SPD(k).rot = rot; SPD(k).peakF = fo(ip); SPD(k).peakA = pk;
    % aliased PWM frequency in a 1 kHz sampled signal
    SPD(k).alias = round(abs(freqs(k) - Fs*round(freqs(k)/Fs)));
end

% current spectra too (PWM ripple visibility)
CSP = struct();
for k = 1:numel(freqs)
    A = 0;
    for r = 1:nR
        ix = REC & RD == r & FQ == freqs(k) & DU == dSel;
        [ff, a] = ampSpec(I(ix), Fs);
        if isscalar(A), A = a; else, n = min(numel(A), numel(a)); A = A(1:n) + a(1:n); ff = ff(1:n); end
    end
    CSP(k).f = ff(1:numel(A)); CSP(k).A = A/nR;
end

%% Low-pass filter (same as the Velocity LPF Filter Designer block)
[bL, aL] = butter(ORDER, FC/(Fs/2));
wf = filter(bL, aL, w);
LP = table();
for f = freqs
    for dd = duties(duties > 0)
        sr = []; sf = [];
        for r = 1:nR
            ix = REC & RD == r & FQ == f & DU == dd;
            sr(end+1) = std(w(ix)); sf(end+1) = std(wf(ix)); %#ok<AGROW>
        end
        LP = [LP; table(f, dd, mean(sr), mean(sf), 100*(1 - mean(sf)/mean(sr)), ...
            'VariableNames', {'Freq_Hz','Duty_pct','Noise_SD_raw','Noise_SD_LPF','Reduction_pct'})]; %#ok<AGROW>
    end
end
writetable(LP, fullfile(od, 'lpf_noise_reduction.csv'));
st = filter(bL, aL, ones(round(Fs), 1));
riseLPF = (find(st >= 0.9, 1) - find(st >= 0.1, 1))*Ts*1000;
[gd, wgd] = grpdelay(bL, aL, 2048, Fs); gd0 = gd(find(wgd >= 1, 1))*Ts*1000;

%% Encoder quantization
u = unique(round(w(REC & DU > 0), 6)); du = diff(u); du = du(du > 1e-6); qstep = median(du(du < 1.5*min(du)));

%% ---------------- Figures ----------------
set(groot, 'defaultAxesFontSize', 10);
% fig1 speed vs duty
f1 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 480]); tl = tiledlayout(f1, 1, 2, 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = G(G.Freq_Hz == freqs(k), :);
    errorbar(q.Duty_pct, abs(q.mean_Vel_mean), q.std_Vel_mean, '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
xlabel('Duty cycle (%)'); ylabel('|\omega| (rad/s)'); title('Speed vs duty (mean \pm SD, 7 rounds)'); legend('Location', 'northwest');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = G(G.Freq_Hz == freqs(k), :);
    plot(q.Duty_pct, abs(q.mean_Vel_mean), '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
xlim([5 35]); ylim([-2 70]); xlabel('Duty cycle (%)'); ylabel('|\omega| (rad/s)'); title('Zoom 5-35 %: dead zone and effect of PWM frequency');
legend('Location', 'northwest');
exportgraphics(f1, fullfile(od, 'fig1_speed_vs_duty.png'), 'Resolution', 160);

% fig2 current vs duty
f2 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 480]); tl = tiledlayout(f2, 1, 2, 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = G(G.Freq_Hz == freqs(k), :);
    errorbar(q.Duty_pct, q.mean_I_mean_A, q.std_I_mean_A, '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
xlabel('Duty cycle (%)'); ylabel('Current (A)'); title('No-load current vs duty (mean \pm SD, 7 rounds)'); legend('Location', 'southeast');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = G(G.Freq_Hz == freqs(k), :);
    plot(q.Duty_pct, q.mean_I_std_A*1000, '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
xlabel('Duty cycle (%)'); ylabel('SD of current inside a 5 s window (mA)'); title('Current fluctuation (ripple + noise) vs duty');
legend('Location', 'northwest');
exportgraphics(f2, fullfile(od, 'fig2_current_vs_duty.png'), 'Resolution', 160);

% fig3 speed spectra per PWM frequency
f3 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 520]); tl = tiledlayout(f3, 1, 2, 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    plot(SPD(k).f, SPD(k).A, 'Color', c(k,:), 'DisplayName', sprintf('%s (peak %.1f Hz)', fname(freqs(k)), SPD(k).peakF));
end
xline(SPD(1).rot, 'k:', sprintf('rotation %.1f Hz', SPD(1).rot), 'HandleVisibility', 'off');
xline(200, 'b:', 'PWM 200 Hz', 'HandleVisibility', 'off');
set(gca, 'YScale', 'log'); xlim([0 250]); xlabel('Frequency (Hz)'); ylabel('Amplitude (rad/s)');
title(sprintf('Speed FFT at duty %d %%, 0-250 Hz (mean of 7 rounds)', dSel)); legend('Location', 'northeast');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    plot(CSP(k).f, CSP(k).A*1000, 'Color', c(k,:), 'DisplayName', sprintf('%s (appears at %g Hz)', fname(freqs(k)), round(SPD(k).alias)));
end
set(gca, 'YScale', 'log'); xlim([0 Fs/2]); xlabel('Frequency (Hz)'); ylabel('Amplitude (mA)');
title(sprintf('Current FFT at duty %d %%, 0-500 Hz', dSel)); legend('Location', 'northeast');
exportgraphics(f3, fullfile(od, 'fig3_fft_per_pwm_freq.png'), 'Resolution', 160);

% fig4 Bode plot of the LPF
f4 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1000 620]);
[H, fh] = freqz(bL, aL, 4096, Fs);
tl = tiledlayout(f4, 2, 1, 'TileSpacing', 'compact');
title(tl, sprintf('Bode plot: Butterworth low-pass, order %d, f_c = %g Hz, F_s = %g Hz', ORDER, FC, Fs));
nexttile(tl); semilogx(fh(2:end), 20*log10(abs(H(2:end))), 'LineWidth', 1.5); grid on; hold on;
yline(-3, 'r:', '-3 dB'); xline(FC, 'r:', sprintf('f_c = %g Hz', FC));
rf = arrayfun(@(k) SPD(k).rot, 1:numel(SPD));
for k = 1:numel(rf), xline(rf(k), ':', 'Color', [0.5 0.5 0.5]); end
ylim([-80 5]); xlim([0.1 Fs/2]); ylabel('Magnitude (dB)');
nexttile(tl); semilogx(fh(2:end), unwrap(angle(H(2:end)))*180/pi, 'LineWidth', 1.5); grid on;
xline(FC, 'r:'); xlim([0.1 Fs/2]); xlabel('Frequency (Hz)'); ylabel('Phase (deg)');
exportgraphics(f4, fullfile(od, 'fig4_lpf_bode.png'), 'Resolution', 160);

% fig5 filtering effect
f5 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 500]); tl = tiledlayout(f5, 1, 2, 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
ix = find(REC & RD == 1 & FQ == 2000 & DU == 50); ix = ix(1:1000);
plot((t(ix) - t(ix(1)))*1000, w(ix), 'Color', [0.65 0.65 0.65], 'DisplayName', sprintf('raw (SD %.2f)', std(w(ix))));
plot((t(ix) - t(ix(1)))*1000, wf(ix), 'b', 'LineWidth', 1.5, 'DisplayName', sprintf('LPF %g Hz (SD %.2f)', FC, std(wf(ix))));
xlabel('Time (ms)'); ylabel('\omega (rad/s)'); title('2000 Hz, duty 50 %, round 1: raw vs filtered'); legend('Location', 'best');
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = LP(LP.Freq_Hz == freqs(k), :);
    plot(q.Duty_pct, q.Reduction_pct, '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
xlabel('Duty cycle (%)'); ylabel('Noise SD reduction (%)'); title(sprintf('Noise reduction by the %g Hz LPF', FC)); legend('Location', 'best');
exportgraphics(f5, fullfile(od, 'fig5_lpf_effect.png'), 'Resolution', 160);

% fig6 repeatability
f6 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 480]); tl = tiledlayout(f6, 1, 2, 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
cr = parula(nR + 1);
for r = 1:nR
    q = P(P.Round == r & P.Freq_Hz == 2000, :);
    plot(q.Duty_pct, abs(q.Vel_mean), '-o', 'Color', cr(r,:), 'MarkerSize', 3, 'DisplayName', sprintf('round %d', r));
end
xlabel('Duty cycle (%)'); ylabel('|\omega| (rad/s)'); title('All 7 rounds at 2000 Hz'); legend('Location', 'northwest', 'NumColumns', 2);
nexttile(tl); hold on; grid on; box on;
for k = 1:numel(freqs)
    q = G(G.Freq_Hz == freqs(k) & G.Duty_pct >= 20, :);
    plot(q.Duty_pct, q.Vel_CV_pct, '-o', 'Color', c(k,:), 'MarkerFaceColor', c(k,:), 'MarkerSize', 4, 'DisplayName', fname(freqs(k)));
end
set(gca, 'YScale', 'log'); xlabel('Duty cycle (%)'); ylabel('CV of mean speed between rounds (%)');
title('Round-to-round variation'); legend('Location', 'northeast');
exportgraphics(f6, fullfile(od, 'fig6_repeatability.png'), 'Resolution', 160);

% fig7 current calibration (signal conditioning)
calDir = fullfile(here, 'CalibrateCurrent');
if isfile(fullfile(calDir, 'calibration_points.csv'))
    C = readtable(fullfile(calDir, 'calibration_points.csv'));
    f7 = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 700 480]); hold on; grid on; box on;
    xx = linspace(min(C.ADC_mean) - 5, max(C.ADC_mean) + 5, 50);
    plot(xx, A_CAL*xx + B_CAL, 'LineWidth', 1.5, 'DisplayName', sprintf('I = %.6f ADC %+.4f', A_CAL, B_CAL));
    plot(C.ADC_mean, C.Current_A, 'o', 'MarkerFaceColor', 'auto', 'DisplayName', 'calibration points');
    xlabel('ADC (counts)'); ylabel('Current (A)'); title('WCS1700 current sensor calibration'); legend('Location', 'northwest');
    exportgraphics(f7, fullfile(od, 'fig7_current_calibration.png'), 'Resolution', 160);
end

%% numbers
R = struct();
R.runDir = runDir; R.rounds = nR; R.freqs = freqs; R.duties = duties; R.Fs = Fs;
R.N_per_point = unique(P.N)'; R.points = height(P);
R.fit = table2struct(FIT); R.freqEffect = table2struct(FE);
R.speed100 = arrayfun(@(f) abs(G.mean_Vel_mean(G.Freq_Hz == f & G.Duty_pct == 100)), freqs);
R.I0 = arrayfun(@(f) G.mean_I_mean_A(G.Freq_Hz == f & G.Duty_pct == 0), freqs);
R.I100 = arrayfun(@(f) G.mean_I_mean_A(G.Freq_Hz == f & G.Duty_pct == 100), freqs);
R.I30 = arrayfun(@(f) G.mean_I_mean_A(G.Freq_Hz == f & G.Duty_pct == 30), freqs);
R.Istd50 = arrayfun(@(f) G.mean_I_std_A(G.Freq_Hz == f & G.Duty_pct == 50), freqs);
R.CV = struct('max_ge30', max(G.Vel_CV_pct(G.Duty_pct >= 30)), 'median_ge30', median(G.Vel_CV_pct(G.Duty_pct >= 30)), ...
    'at20', G.Vel_CV_pct(G.Duty_pct == 20)');
R.speed10 = arrayfun(@(f) abs(G.mean_Vel_mean(G.Freq_Hz == f & G.Duty_pct == 10)), freqs);
R.speed20 = arrayfun(@(f) abs(G.mean_Vel_mean(G.Freq_Hz == f & G.Duty_pct == 20)), freqs);
R.fft = arrayfun(@(k) struct('pwm', freqs(k), 'rot', SPD(k).rot, 'peakF', SPD(k).peakF, 'peakA', SPD(k).peakA, 'alias', SPD(k).alias), 1:numel(freqs));
attRot = arrayfun(@(k) 20*log10(abs(polyval(bL, exp(1j*2*pi*SPD(k).rot/Fs))/polyval(aL, exp(1j*2*pi*SPD(k).rot/Fs)))), 1:numel(freqs));
att200 = 20*log10(abs(polyval(bL, exp(1j*2*pi*200/Fs))/polyval(aL, exp(1j*2*pi*200/Fs))));
R.lpf = struct('fc', FC, 'order', ORDER, 'b', bL, 'a', aL, 'rise_ms', riseLPF, 'gd_ms', gd0, ...
    'meanReduction_pct', mean(LP.Reduction_pct), 'reductionByFreq', arrayfun(@(f) mean(LP.Reduction_pct(LP.Freq_Hz == f)), freqs), ...
    'att_at_rot50_dB', attRot, 'att_at_200Hz_dB', att200);
R.qstep = qstep; R.cpr = 2*pi/(qstep*Ts);
fid = fopen(fullfile(od, 'numbers.json'), 'w'); fwrite(fid, jsonencode(R, 'PrettyPrint', true)); fclose(fid);
fprintf('Saved report files in %s\n', od);
end

function [f, A] = ampSpec(x, Fs)
x = x(:) - mean(x); n = numel(x);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/n);
X = fft(x .* w)/sum(w); h = 1:floor(n/2) + 1;
A = abs(X(h)); A(2:end) = 2*A(2:end); f = (h - 1)'*Fs/n;
end
