%% make_report_figures.m
% Extra figures for the Lab 2.1 report that the earlier analysis scripts did not make:
%   R1  current waveform vs time (Sign-Magnitude, measured + RL model) and ripple vs PWM frequency
%   R2  Sign-Magnitude vs Locked Anti-Phase: voltage and current waveforms at the same average voltage
%   R3  Sign-Magnitude vs Locked Anti-Phase: speed and current vs average voltage (no load)
%   R4  power loss: ripple copper loss vs duty (both modes) and efficiency vs duty at several PWM frequencies
%   R5  H-bridge current paths (schematic) for Sign-Magnitude and Locked Anti-Phase
% Inputs: noload_20261120_010618 (SM), NoLoad_Neg/noload_20261120_131306 (LAP), characteristic/ (from
% motor_characteristic.m). Output: report_figures/

clear; close all;
here   = fileparts(mfilename('fullpath'));
smDir  = fullfile(here, 'noload_20261120_010618');
lapDir = fullfile(here, 'NoLoad_Neg', 'noload_20261120_131306');
outDir = fullfile(here, 'report_figures'); if ~isfolder(outDir), mkdir(outDir); end
VS = 12; R = 2.32; KE = 0.0443;                     % from motor_characteristic.m
cal = @(adc) 0.031405 * adc - 66.0045;
NOISE = 0.080;                                      % sensor noise SD at constant current (A), from calibration
C4 = [0.165 0.471 0.839; 0.922 0.408 0.204; 0.106 0.686 0.478; 0.384 0.314 0.839; 0.929 0.631 0.000];
style = @(ax) set(ax, 'Box', 'off', 'TickDir', 'out', 'GridAlpha', 0.12, 'FontSize', 10);

%% Mean tables (offset-corrected current, forward speed positive)
S = readtable(fullfile(smDir, 'summary_all.csv'));
L = readtable(fullfile(lapDir, 'summary_all.csv'));
for k = 1:2
    if k == 1, T = S; else, T = L; end
    T.I = cal(T.Cur_raw_mean); T.sd = 0.031405 * T.Cur_raw_std; T.w = -T.Vel_mean;
    G = groupsummary(T, {'Freq_Hz', 'Duty_pct'}, 'mean', {'I', 'sd', 'w'});
    off = mean(G.mean_I(G.Duty_pct == 0));          % sensor offset (no current at command 0)
    G.I = G.mean_I - off; G.sd = G.mean_sd; G.w = G.mean_w;
    if k == 1
        G.D = G.Duty_pct / 100; G.Vavg = G.D * 100;  % % of Vs
        SM = G;
    else
        G.D = abs(G.Duty_pct) / 100; G.Vavg = 100 * (1 - 2 * G.D); G.Vavg(G.Duty_pct == 0) = NaN;
        LAP = G;
    end
end
fprintf('Sensor offsets removed. SM 200 Hz D=50%%: I = %.3f A, SD = %.3f A\n', ...
    SM.I(SM.Freq_Hz == 200 & SM.Duty_pct == 50), SM.sd(SM.Freq_Hz == 200 & SM.Duty_pct == 50));

%% Inductance from the measured ripple (SM, 200 Hz, D = 50 %)
sdMeas = SM.sd(SM.Freq_Hz == 200 & SM.Duty_pct == 50);
sdRip  = sqrt(max(sdMeas^2 - NOISE^2, 0));
E50    = 0.5 * VS - R * SM.I(SM.Freq_Hz == 200 & SM.Duty_pct == 50);
Lh = fzero(@(Lx) rippleSD('SM', 0.5, 200, VS, R, Lx, E50) - sdRip, [1e-4 0.1]);
fprintf('L from ripple = %.2f mH (tau_e = L/R = %.2f ms)\n', 1e3 * Lh, 1e3 * Lh / R);
% check against LAP at its stop point (D = 50 %, E = 0)
sdLapMeas = LAP.sd(LAP.Freq_Hz == 200 & LAP.Duty_pct == -50);
sdLapPred = sqrt(rippleSD('LAP', 0.5, 200, VS, R, Lh, 0)^2 + NOISE^2);
fprintf('LAP 200 Hz D=50%%: measured SD %.3f A, predicted %.3f A\n', sdLapMeas, sdLapPred);

%% R1 current waveform vs time (SM)
Sraw = load(fullfile(smDir, 'raw_out.mat')); ls = Sraw.out.logsout;
win = getWindows(ls);
fig = figure('Color', 'w', 'Position', [40 40 1300 820], 'Visible', 'off');
tl = tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
duties = [20 50 80];
for j = 1:3
    ax = nexttile; hold on; grid on; style(ax);
    [t, i] = cutWindow(ls, win, 1, 200, duties(j), 0.10);
    i = cal(i) - mean(SM.mean_I(SM.Duty_pct == 0));
    D = duties(j) / 100; E = D * VS - R * SM.I(SM.Freq_Hz == 200 & SM.Duty_pct == duties(j));
    [tt, ii, vv] = waveform('SM', D, 200, VS, R, Lh, E, 20);
    yyax = ii + mean(i) - mean(ii);                % align the model mean with the measured mean
    plot(1e3 * tt, yyax, '-', 'Color', C4(1, :), 'LineWidth', 1.4, 'DisplayName', 'RL model');
    plot(1e3 * (t - t(1)), i, 'o', 'Color', C4(2, :), 'MarkerSize', 4, 'MarkerFaceColor', C4(2, :), 'DisplayName', 'measured (1 kHz)');
    xlim([0 100]); ylim([-1 3.5]); xlabel('Time (ms)'); ylabel('Current (A)');
    title(sprintf('PWM 200 Hz, duty %d %%', duties(j)));
    if j == 1, legend('Location', 'northwest'); end
end
ax = nexttile([1 2]); hold on; grid on; style(ax);
fr = [200 630 2000 6300 20000];
for k = 1:numel(fr)
    [tt, ii] = waveform('SM', 0.5, fr(k), VS, R, Lh, E50, 3);
    plot(tt * fr(k), ii - mean(ii), 'Color', C4(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('%g Hz', fr(k)));
end
xlabel('Time / PWM period'); ylabel('Current ripple (A)'); title('RL model, duty 50 %: ripple shrinks as PWM frequency rises');
legend('Location', 'eastoutside');
ax = nexttile; hold on; grid on; style(ax);
ff = logspace(log10(100), log10(30000), 60);
sdSM  = arrayfun(@(f) rippleSD('SM', 0.5, f, VS, R, Lh, E50), ff);
sdLAP = arrayfun(@(f) rippleSD('LAP', 0.5, f, VS, R, Lh, 0), ff);
loglog(ff, sdSM, '-', 'Color', C4(1, :), 'LineWidth', 1.6, 'DisplayName', 'Sign-Magnitude (model)');
loglog(ff, sdLAP, '-', 'Color', C4(2, :), 'LineWidth', 1.6, 'DisplayName', 'Locked Anti-Phase (model)');
plot(200, sdRip, 'o', 'Color', C4(1, :), 'MarkerFaceColor', C4(1, :), 'DisplayName', 'SM measured');
plot(200, sqrt(sdLapMeas^2 - NOISE^2), 's', 'Color', C4(2, :), 'MarkerFaceColor', C4(2, :), 'DisplayName', 'LAP measured');
set(ax, 'XScale', 'log', 'YScale', 'log'); xlabel('PWM frequency (Hz)'); ylabel('Ripple SD (A)');
title('Ripple at duty 50 %'); legend('Location', 'southwest', 'FontSize', 8);
title(tl, sprintf('Motor current waveform (Sign-Magnitude, no load), L = %.1f mH, R = %.2f \\Omega', 1e3 * Lh, R), 'FontWeight', 'bold');
exportgraphics(fig, fullfile(outDir, 'R1_current_waveform.png'), 'Resolution', 170); close(fig);

%% R2 SM vs LAP waveforms at the same average voltage (60 % of Vs)
Lraw = load(fullfile(lapDir, 'raw_out.mat')); lsL = Lraw.out.logsout; winL = getWindows(lsL);
fig = figure('Color', 'w', 'Position', [40 40 1300 760], 'Visible', 'off');
tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
cases = {200, 2000};
for c = 1:2
    f = cases{c};
    Ism = SM.I(SM.Freq_Hz == f & SM.Duty_pct == 60); Esm = 0.6 * VS - R * Ism;
    Ilp = LAP.I(LAP.Freq_Hz == f & LAP.Duty_pct == -20); Elp = 0.6 * VS - R * Ilp;
    [t1, i1, v1] = waveform('SM', 0.6, f, VS, R, Lh, Esm, 4);
    [t2, i2, v2] = waveform('LAP', 0.2, f, VS, R, Lh, Elp, 4);
    ax = nexttile; hold on; grid on; style(ax);
    stairs(t1 * f, v1, 'Color', C4(1, :), 'LineWidth', 1.6, 'DisplayName', 'SM, duty 60 %');
    stairs(t2 * f, v2, '--', 'Color', C4(2, :), 'LineWidth', 1.6, 'DisplayName', 'LAP, D_{DIR} = 20 %');
    yline(0.6 * VS, ':', 'V_{avg} = 7.2 V', 'Color', [0.35 0.35 0.35], 'HandleVisibility', 'off');
    ylim([-14 14]); xlabel('Time / PWM period'); ylabel('Motor voltage (V)');
    title(sprintf('Voltage across the motor, PWM %g Hz', f)); legend('Location', 'southeast');
    ax = nexttile; hold on; grid on; style(ax);
    plot(t1 * f, i1, 'Color', C4(1, :), 'LineWidth', 1.6, 'DisplayName', sprintf('SM (SD %.2f A)', std(i1)));
    plot(t2 * f, i2, '--', 'Color', C4(2, :), 'LineWidth', 1.6, 'DisplayName', sprintf('LAP (SD %.2f A)', std(i2)));
    if f == 200   % measured samples, 20 ms (4 periods)
        [tm, im] = cutWindow(ls, win, 1, 200, 60, 0.02);
        plot((tm - tm(1)) * f, cal(im) - mean(SM.mean_I(SM.Duty_pct == 0)), 'o', 'Color', C4(1, :), 'MarkerFaceColor', C4(1, :), 'MarkerSize', 4, 'DisplayName', 'SM measured');
        [tm, im] = cutWindow(lsL, winL, 1, 200, -20, 0.02);
        plot((tm - tm(1)) * f, cal(im) - mean(LAP.mean_I(LAP.Duty_pct == 0)), 's', 'Color', C4(2, :), 'MarkerFaceColor', C4(2, :), 'MarkerSize', 4, 'DisplayName', 'LAP measured');
    end
    xlabel('Time / PWM period'); ylabel('Motor current (A)');
    title(sprintf('Current (RL model), PWM %g Hz', f)); legend('Location', 'eastoutside');
end
title(tl, 'Sign-Magnitude vs Locked Anti-Phase at the same average voltage (60 % of 12 V, no load)', 'FontWeight', 'bold');
exportgraphics(fig, fullfile(outDir, 'R2_sm_vs_lap_waveform.png'), 'Resolution', 170); close(fig);

%% R3 SM vs LAP: speed and current vs average voltage
fig = figure('Color', 'w', 'Position', [40 40 1300 430], 'Visible', 'off');
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
fsel = [200 2000 20000];
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(fsel)
    q = sortrows(SM(SM.Freq_Hz == fsel(k), :), 'Vavg');
    plot(q.Vavg, q.w, '-o', 'Color', C4(k, :), 'MarkerFaceColor', C4(k, :), 'MarkerSize', 4, 'DisplayName', sprintf('SM %g Hz', fsel(k)));
    q = sortrows(LAP(LAP.Freq_Hz == fsel(k) & ~isnan(LAP.Vavg), :), 'Vavg');
    plot(q.Vavg, q.w, '--s', 'Color', C4(k, :), 'MarkerSize', 4, 'DisplayName', sprintf('LAP %g Hz', fsel(k)));
end
xline(0, 'k:', 'HandleVisibility', 'off'); yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('Average voltage V_{avg} / V_S (%)'); ylabel('Speed (rad/s, forward +)'); title('Speed vs average voltage');
legend('Location', 'northwest', 'FontSize', 8);
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(fsel)
    q = sortrows(SM(SM.Freq_Hz == fsel(k), :), 'Vavg');
    plot(q.Vavg, q.I, '-o', 'Color', C4(k, :), 'MarkerFaceColor', C4(k, :), 'MarkerSize', 4, 'DisplayName', sprintf('SM %g Hz', fsel(k)));
    q = sortrows(LAP(LAP.Freq_Hz == fsel(k) & ~isnan(LAP.Vavg), :), 'Vavg');
    plot(q.Vavg, q.I, '--s', 'Color', C4(k, :), 'MarkerSize', 4, 'DisplayName', sprintf('LAP %g Hz', fsel(k)));
end
xline(0, 'k:', 'HandleVisibility', 'off'); yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('Average voltage V_{avg} / V_S (%)'); ylabel('Mean current (A, forward +)'); title('Mean current vs average voltage');
ax = nexttile; hold on; grid on; style(ax);
q = sortrows(SM(SM.Freq_Hz == 200 & SM.Duty_pct > 0, :), 'D');
plot(100 * q.D, q.sd, '-o', 'Color', C4(1, :), 'MarkerFaceColor', C4(1, :), 'DisplayName', 'SM, measured');
q = sortrows(LAP(LAP.Freq_Hz == 200 & LAP.Duty_pct < 0, :), 'D');
plot(100 * q.D, q.sd, '--s', 'Color', C4(2, :), 'MarkerFaceColor', C4(2, :), 'DisplayName', 'LAP, measured');
dd = linspace(0.01, 0.99, 99);
plot(100 * dd, sqrt(arrayfun(@(d) rippleSD('SM', d, 200, VS, R, Lh, 0), dd).^2 + NOISE^2), ':', 'Color', C4(1, :), 'LineWidth', 1.4, 'DisplayName', 'SM, RL model');
plot(100 * dd, sqrt(arrayfun(@(d) rippleSD('LAP', d, 200, VS, R, Lh, 0), dd).^2 + NOISE^2), ':', 'Color', C4(2, :), 'LineWidth', 1.4, 'DisplayName', 'LAP, RL model');
xlabel('PWM duty D (%) (LAP: duty on DIR pin)'); ylabel('Current SD (A)'); title('Current ripple at PWM 200 Hz');
legend('Location', 'north', 'FontSize', 8);
exportgraphics(fig, fullfile(outDir, 'R3_sm_vs_lap_speed_current.png'), 'Resolution', 170); close(fig);

%% R4 losses and efficiency vs duty and PWM frequency
P = readtable(fullfile(here, 'characteristic', 'characteristic_points.csv'));
fig = figure('Color', 'w', 'Position', [40 40 1300 430], 'Visible', 'off');
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile; hold on; grid on; style(ax);
fq = unique(P.Freq_Hz)';
for k = 1:numel(fq)
    q = P(P.Freq_Hz == fq(k) & ~isnan(P.eta_max), :);
    plot(q.Duty_pct, q.eta_max, '-o', 'Color', C4(k, :), 'MarkerFaceColor', C4(k, :), 'LineWidth', 1.2, 'DisplayName', sprintf('%g Hz', fq(k)));
end
xlabel('Duty cycle (%)'); ylabel('Peak efficiency (%)'); title('Peak efficiency vs duty (Sign-Magnitude)'); legend('Location', 'southeast'); xlim([0 105]);
% loss split at the peak-efficiency point, 2 kHz
ax = nexttile; hold on; grid on; style(ax);
q = P(P.Freq_Hz == 2000 & ~isnan(P.eta_max), :);
Iop = q.I0 + (q.Is - q.I0) .* q.Tmax_eff ./ q.Ts;
wop = q.w0 .* (1 - q.Tmax_eff ./ q.Ts);
Pin = q.V .* Iop; Pout = q.Tmax_eff .* wop; Pcu = Iop.^2 * R; Prest = Pin - Pout - Pcu;
b = bar(q.Duty_pct, [Pout Pcu Prest], 'stacked', 'EdgeColor', 'w', 'LineWidth', 1);
b(1).FaceColor = C4(3, :); b(2).FaceColor = C4(2, :); b(3).FaceColor = [0.62 0.62 0.62];
legend({'P_{out} = \tau\omega', 'copper loss I^2R', 'friction + other'}, 'Location', 'northwest');
xlabel('Duty cycle (%)'); ylabel('Power (W)'); title('Power split at peak efficiency, 2 kHz');
% extra copper loss from ripple vs PWM frequency (RL model, R*SD^2), both modes
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(fr)
    lossSM  = arrayfun(@(d) R * rippleSD('SM', d, fr(k), VS, R, Lh, 0)^2, dd);
    lossLAP = arrayfun(@(d) R * rippleSD('LAP', d, fr(k), VS, R, Lh, 0)^2, dd);
    plot(100 * dd, lossSM, '-', 'Color', C4(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('SM %g Hz', fr(k)));
    plot(100 * dd, lossLAP, '--', 'Color', C4(k, :), 'LineWidth', 1.2, 'DisplayName', sprintf('LAP %g Hz', fr(k)));
end
set(ax, 'YScale', 'log'); ylim([1e-5 10]);
xlabel('PWM duty D (%) (LAP: duty on DIR pin)'); ylabel('Ripple copper loss R·SD^2 (W)');
title('Extra copper loss from current ripple'); legend('Location', 'eastoutside', 'FontSize', 7);
exportgraphics(fig, fullfile(outDir, 'R4_loss_efficiency.png'), 'Resolution', 170); close(fig);

%% R5 H-bridge schematic with current paths
fig = figure('Color', 'w', 'Position', [40 40 1300 420], 'Visible', 'off');
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ttl = {'Forward: Q1 + Q4 on (V = +V_S)', 'Brake / off-time (SM): Q2 + Q4 on (V = 0)', 'Reverse: Q3 + Q2 on (V = -V_S)'};
onSet = {[1 4], [2 4], [3 2]};
for p = 1:3
    ax = nexttile; hold on; axis equal off; set(ax, 'XLim', [-0.5 6.5], 'YLim', [-0.8 6.2]);
    drawBridge(ax, onSet{p}, p, C4);
    title(ttl{p}, 'FontSize', 11);
end
exportgraphics(fig, fullfile(outDir, 'R5_hbridge.png'), 'Resolution', 170); close(fig);
fprintf('Figures saved in %s\n', outDir);

%% ---------------- local functions ----------------
function v = vwave(mode, D, Vs, ph)
% motor voltage at phase ph (0..1) of a PWM period
if strcmp(mode, 'SM'), v = Vs * (ph < D);
else, v = -Vs * (ph < D) + Vs * (ph >= D);      % LAP: DIR pin HIGH (fraction D) = reverse
end
end

function [t, i, v] = waveform(mode, D, f, Vs, R, L, E, nPer)
% periodic steady-state current of an RL + back-EMF load driven by the PWM voltage (exact solution)
T = 1 / f; n = 400; ph = (0:n-1)' / n; dt = T / n;
v1 = vwave(mode, D, Vs, ph);
a = exp(-R * dt / L); i0 = (mean(v1) - E) / R;
for rep = 1:60                                     % iterate to the periodic steady state
    ic = zeros(n, 1); x = i0;
    for k = 1:n, ic(k) = x; inf_ = (v1(k) - E) / R; x = inf_ + (x - inf_) * a; end
    if abs(x - i0) < 1e-9, break; end
    i0 = x;
end
t = (0:n*nPer-1)' * dt; i = repmat(ic, nPer, 1); v = repmat(v1, nPer, 1);
end

function s = rippleSD(mode, D, f, Vs, R, L, E)
[~, i] = waveform(mode, D, f, Vs, R, L, E, 1); s = std(i, 1);
end

function W = getWindows(ls)
g = @(n) ls.getElement(n).Values;
W.r = g('seq_round'); W.f = g('seq_freq'); W.d = g('seq_duty'); W.rec = g('seq_rec');
W.cur = g('Current (PA1)');
end

function [t, i] = cutWindow(~, W, rnd, f, d, len)
% first `len` seconds of the recording window (round, freq, duty)
at = @(ts, tq) interp1(ts.Time, double(squeeze(ts.Data)), tq, 'previous', 'extrap');
tc = W.cur.Time;
m = at(W.r, tc) == rnd & at(W.f, tc) == f & at(W.d, tc) == d & at(W.rec, tc) > 0.5;
k = find(m, 1); n = round(len / median(diff(tc)));
t = tc(k:k+n-1); i = double(squeeze(W.cur.Data(k:k+n-1)));
end

function drawBridge(ax, on, p, C)
% switches Q1 (top-left), Q2 (bottom-left), Q3 (top-right), Q4 (bottom-right)
k = [0.25 0.25 0.25];
plot(ax, [0 6], [5.5 5.5], 'Color', k, 'LineWidth', 1.5); plot(ax, [0 6], [0 0], 'Color', k, 'LineWidth', 1.5);
text(ax, 3, 5.95, '+V_S (12 V)', 'HorizontalAlignment', 'center', 'FontSize', 10);
text(ax, 3, -0.45, 'GND', 'HorizontalAlignment', 'center', 'FontSize', 10);
pos = [1 4.0; 1 1.5; 5 4.0; 5 1.5]; nm = {'Q1', 'Q2', 'Q3', 'Q4'};
plot(ax, [1 1], [0 5.5], 'Color', k, 'LineWidth', 1.5); plot(ax, [5 5], [0 5.5], 'Color', k, 'LineWidth', 1.5);
for q = 1:4
    isOn = any(on == q);
    fc = [1 1 1]; if isOn, fc = [0.85 0.93 0.86]; end
    rectangle(ax, 'Position', [pos(q,1)-0.45 pos(q,2)-0.55 0.9 1.1], 'FaceColor', fc, 'EdgeColor', k, 'LineWidth', 1.2);
    if isOn, s = 'ON'; else, s = 'off'; end
    text(ax, pos(q,1), pos(q,2), {nm{q}, s}, 'HorizontalAlignment', 'center', 'FontSize', 9);
end
plot(ax, [1 2.2], [2.75 2.75], 'Color', k, 'LineWidth', 1.5); plot(ax, [3.8 5], [2.75 2.75], 'Color', k, 'LineWidth', 1.5);
rectangle(ax, 'Position', [2.2 2.3 1.6 0.9], 'Curvature', 1, 'FaceColor', 'w', 'EdgeColor', k, 'LineWidth', 1.5);
text(ax, 3, 2.75, 'M', 'HorizontalAlignment', 'center', 'FontSize', 12, 'FontWeight', 'bold');
c = C(2, :);
switch p
    case 1, px = [0.7 0.7 1.6 4.4 5.3 5.3]; py = [5.2 2.95 2.95 2.95 2.95 0.3]; % Q1 -> M -> Q4
    case 2, px = [0.7 1.6 4.4 5.3 5.3 0.7 0.7]; py = [2.55 2.55 2.55 2.55 0.3 0.3 2.55];            % loop M -> Q4 -> Q2 -> M
    case 3, px = [5.3 5.3 4.4 1.6 0.7 0.7]; py = [5.2 2.95 2.95 2.95 2.95 0.3];   % Q3 -> M -> Q2
end
plot(ax, px, py, '-', 'Color', c, 'LineWidth', 2.4);
mid = round(numel(px) / 2);
quiver(ax, px(mid), py(mid), (px(mid+1) - px(mid)) * 0.35, (py(mid+1) - py(mid)) * 0.35, 0, 'Color', c, 'LineWidth', 2.4, 'MaxHeadSize', 2.5);
end
