function analyze_noload_neg(runDir, smDir)
%ANALYZE_NOLOAD_NEG  Summary of the no-load test run with MotorXploer_NoLoadNeg.slx
%   (duty command 0 .. -100 %, MD20A wired for Locked Anti-Phase), compared with the
%   Sign-Magnitude no-load run.
%
%   analyze_noload_neg(runDir)          runDir = NoLoad_Neg/noload_<time>
%   analyze_noload_neg(runDir, smDir)   smDir  = Sign-Magnitude run folder
%                                       (default noload_20261120_010618)
%   Output in <runDir>/report/: tables (csv), lap_vs_sm.png, numbers.txt

here = fileparts(mfilename('fullpath'));
if nargin < 2, smDir = fullfile(here, 'noload_20261120_010618'); end
rep = fullfile(runDir, 'report'); if ~isfolder(rep), mkdir(rep); end
cal = @(adc) 0.031405 * adc - 66.0045;          % current calibration (A)

A = readtable(fullfile(runDir, 'summary_all.csv'));
A.Cur_A = cal(A.Cur_raw_mean);
A.Cur_ripple_A = 0.031405 * A.Cur_raw_std;
A.D = abs(A.Duty_pct) / 100;                      % PWM duty on PC7 (= DIR pin of MD20A)
A.Veff_pct = 100 * (1 - 2 * A.D);                 % LAP: average motor voltage / Vs
A.Veff_pct(A.Duty_pct == 0) = 0;                  % command 0 = output off (motor stopped)

G = groupsummary(A, {'Freq_Hz', 'Duty_pct'}, {'mean', 'std'}, {'Vel_mean', 'Cur_A', 'Cur_ripple_A', 'Vel_std'});
G.Veff_pct = 100 * (1 - 2 * abs(G.Duty_pct) / 100); G.Veff_pct(G.Duty_pct == 0) = 0;
G.CV_pct = 100 * G.std_Vel_mean ./ abs(G.mean_Vel_mean);
writetable(G, fullfile(rep, 'mean_over_rounds.csv'));

freqs = unique(G.Freq_Hz)'; duties = unique(G.Duty_pct, 'stable')';
fid = fopen(fullfile(rep, 'numbers.txt'), 'w'); P = @(varargin) [fprintf(varargin{:}); fprintf(fid, varargin{:})];
P('Rounds: %d, points: %d\n\n', max(A.Round), height(A));
P('Mean speed (rad/s) over rounds\n%8s', 'duty'); P('%10d', freqs); P('\n');
for d = sort(duties, 'descend')
    P('%7d%%', d); for f = freqs, P('%10.1f', G.mean_Vel_mean(G.Freq_Hz == f & G.Duty_pct == d)); end; P('\n');
end
P('\nMean current (A)\n%8s', 'duty'); P('%10d', freqs); P('\n');
for d = sort(duties, 'descend')
    P('%7d%%', d); for f = freqs, P('%10.3f', G.mean_Cur_A(G.Freq_Hz == f & G.Duty_pct == d)); end; P('\n');
end
P('\nCurrent ripple SD (A)\n%8s', 'duty'); P('%10d', freqs); P('\n');
for d = sort(duties, 'descend')
    P('%7d%%', d); for f = freqs, P('%10.3f', G.mean_Cur_ripple_A(G.Freq_Hz == f & G.Duty_pct == d)); end; P('\n');
end

% Linear fit speed vs effective voltage, |Veff| >= 40 % (outside the dead zone), and zero crossing
P('\nFit speed = k * Veff%% + b (|Veff| >= 40 %%), zero-speed duty\n');
F = table();
for f = freqs
    q = G(G.Freq_Hz == f & G.Duty_pct ~= 0, :);
    m = abs(q.Veff_pct) >= 40;
    if nnz(m) < 3, continue; end
    p = polyfit(q.Veff_pct(m), q.mean_Vel_mean(m), 1);
    r = corrcoef(q.Veff_pct(m), q.mean_Vel_mean(m));
    [dd, ix] = sort(abs(q.Duty_pct)); v = q.mean_Vel_mean(ix);
    k0 = find(sign(v(1:end-1)) ~= sign(v(2:end)), 1);
    if isempty(k0), z = NaN; else, z = interp1(v(k0:k0+1), dd(k0:k0+1), 0); end
    F = [F; table(f, p(1), p(2), r(1,2)^2, z, 'VariableNames', {'Freq_Hz', 'k_rad_s_per_pct', 'b_rad_s', 'R2', 'zero_speed_duty_pct'})]; %#ok<AGROW>
    P('%6d Hz: k = %.3f rad/s per %%, b = %6.2f, R2 = %.5f, zero speed at duty %.1f %%\n', f, p(1), p(2), r(1,2)^2, z);
end
writetable(F, fullfile(rep, 'speed_fit.csv'));

% Sign-Magnitude comparison (same frequencies, duty d -> Veff = d)
hasSM = isfile(fullfile(smDir, 'summary_all.csv'));
if hasSM
    B = readtable(fullfile(smDir, 'summary_all.csv'));
    B.Cur_A = cal(B.Cur_raw_mean); B.Cur_ripple_A = 0.031405 * B.Cur_raw_std;
    H = groupsummary(B, {'Freq_Hz', 'Duty_pct'}, 'mean', {'Vel_mean', 'Cur_A', 'Cur_ripple_A'});
    P('\nSign-Magnitude vs Locked Anti-Phase at the same |average voltage| (mean over freq)\n');
    P('%6s %12s %12s %10s %10s %12s %12s\n', 'Veff%', 'SM w', 'LAP |w|', 'SM I', 'LAP |I|', 'SM ripple', 'LAP ripple');
    for ve = [20 40 60 80 100]
        sm = H(H.Duty_pct == ve, :);
        lp = G(abs(G.Veff_pct - ve) < 1e-6 | abs(G.Veff_pct + ve) < 1e-6, :);
        P('%6d %12.1f %12.1f %10.3f %10.3f %12.3f %12.3f\n', ve, mean(sm.mean_Vel_mean), mean(abs(lp.mean_Vel_mean)), ...
            mean(sm.mean_Cur_A), mean(abs(lp.mean_Cur_A)), mean(sm.mean_Cur_ripple_A), mean(lp.mean_Cur_ripple_A));
    end
end
fclose(fid);

% Figure
fig = figure('Color', 'w', 'Position', [80 80 1300 420], 'Visible', 'off');
tiledlayout(1, 3, 'TileSpacing', 'compact');
nexttile; hold on; grid on;
for f = freqs
    q = sortrows(G(G.Freq_Hz == f, :), 'Duty_pct', 'descend');
    errorbar(abs(q.Duty_pct), q.mean_Vel_mean, q.std_Vel_mean, '-o', 'DisplayName', sprintf('%d Hz', f));
end
yline(0, 'k:', 'HandleVisibility', 'off'); xline(50, 'k:', 'HandleVisibility', 'off');
xlabel('|Duty command| = PWM duty on DIR pin (%)'); ylabel('Speed (rad/s)');
title('LAP: speed vs duty'); legend('Location', 'best');
nexttile; hold on; grid on;
for f = freqs
    q = sortrows(G(G.Freq_Hz == f, :), 'Duty_pct', 'descend');
    errorbar(abs(q.Duty_pct), q.mean_Cur_A, q.std_Cur_A, '-o', 'DisplayName', sprintf('%d Hz', f));
end
yline(0, 'k:', 'HandleVisibility', 'off'); xline(50, 'k:', 'HandleVisibility', 'off');
xlabel('|Duty command| (%)'); ylabel('Mean current (A)'); title('LAP: current vs duty'); legend('Location', 'best');
nexttile; hold on; grid on;
for f = freqs
    q = sortrows(G(G.Freq_Hz == f & G.Duty_pct ~= 0, :), 'Duty_pct', 'descend');
    plot(abs(q.Duty_pct), q.mean_Cur_ripple_A, '-o', 'DisplayName', sprintf('%d Hz', f));
end
set(gca, 'YScale', 'log'); xlabel('|Duty command| (%)'); ylabel('Current ripple SD (A)');
title('LAP: current ripple'); legend('Location', 'best');
exportgraphics(fig, fullfile(rep, 'lap_noload.png'), 'Resolution', 170);
close(fig);
fprintf('\nReport saved in %s\n', rep);
end
