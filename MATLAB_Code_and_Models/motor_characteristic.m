%% motor_characteristic.m
% DC motor characteristic curves (FRA271 Lab 2.1) from the data already measured
% (Sign-Magnitude mode, PWM 200 / 2000 / 20000 Hz, duty 10..100 %):
%
%   no-load : noload_20261120_010618/summary_all.csv      speed w0 and current I0
%   stall   : stall/Stall-torque-DCmotor.xlsx             scale reading at stall (g)
%             stall/stall<f>hz-<d>%-<n>.mat               current at stall Is
%
% Model (FRA271 Lecture 11, slides 24-28; one line per duty, tau_L = load torque):
%   stall torque   tau_ST = m * g * L_ARM
%   speed          w(tau_L) = -(w_NL/tau_ST) tau_L + w_NL
%   current        i(tau_L) = ((i_ST - i_NL)/tau_ST) tau_L + i_NL
%   power          P_out = tau_L * w,  P_in = v_in * i  (v_in = D * VS)
%   efficiency     eta = P_out / P_in * 100
%   K_m from tau = K_m * i at stall (tau_ST = K_m i_ST, fit through the origin),
%   R = v_in / i_ST, K_b = (v_in - R i_NL) / w_NL, B = K_m i_NL / w_NL.
%
% Output: folder characteristic/ (png figures, csv tables, numbers.txt)

clear; close all;

%% Parameters - check these before using the results
L_ARM     = 0.1125;  % m, shaft centre -> point of the arm that presses on the scale (r = 112.5 mm)
VS        = 12;      % V, motor supply of the MD20A (measure with a meter)
G         = 9.81;    % m/s^2
FIT_DUTY  = 30;      % use duty >= this for the R / Ke fits (avoids the dead zone at 10-20 %)
T_SKIP    = 1.0;     % s, skip the start of each stall recording (inrush)

here  = fileparts(mfilename('fullpath'));
nlDir = fullfile(here, 'noload_20261120_010618');
stDir = fullfile(here, 'stall');
outDir = fullfile(here, 'characteristic');
if ~isfolder(outDir), mkdir(outDir); end
cal = @(adc) 0.031405 * adc - 66.0045;            % current calibration (A)

%% 1) Stall force from the spreadsheet (one block per PWM frequency)
c = readcell(fullfile(stDir, 'Stall-torque-DCmotor.xlsx'));
F = table();                                       % Freq_Hz, Duty_pct, Trial, Mass_g
for i = 1:size(c, 1)
    x = c{i, 1};
    if ~(ischar(x) || isstring(x)), continue; end
    tk = regexp(char(x), '^\s*([\d,]+)\s*Hz', 'tokens', 'once');
    if isempty(tk), continue; end
    f = str2double(strrep(tk{1}, ',', ''));
    r = i + 2;                                     % skip the "Duty cycle / trial" row
    while r <= size(c, 1) && isnumeric(c{r, 1}) && ~ismissing(c{r, 1})
        for j = 2:size(c, 2)
            m = c{r, j};
            if isnumeric(m) && ~ismissing(m)
                F = [F; table(f, c{r, 1}, j - 1, m, 'VariableNames', {'Freq_Hz', 'Duty_pct', 'Trial', 'Mass_g'})]; %#ok<AGROW>
            end
        end
        r = r + 1;
    end
end

%% 2) Stall current from the recordings
d = dir(fullfile(stDir, 'stall*hz-*%-*.mat'));
C = table();
for k = 1:numel(d)
    tk = regexp(d(k).name, 'stall(\d+)hz-(\d+)%-(\d+)\.mat', 'tokens', 'once');
    if isempty(tk), continue; end
    S = load(fullfile(d(k).folder, d(k).name));
    cur = S.data.getElement('Current (PA1)').Values;
    w   = S.data.getElement('Motor Angular Velocity').Values;
    t = cur.Time; I = cal(double(squeeze(cur.Data)));
    keep = t >= t(1) + T_SKIP;
    C = [C; table(str2double(tk{1}), str2double(tk{2}), str2double(tk{3}), mean(I(keep)), std(I(keep)), ...
        mean(double(squeeze(w.Data))), 'VariableNames', {'Freq_Hz', 'Duty_pct', 'Trial', 'Is_A', 'Is_sd_A', 'w_mean'})]; %#ok<AGROW>
end
T = innerjoin(F, C, 'Keys', {'Freq_Hz', 'Duty_pct', 'Trial'});
T.Ts_Nm = T.Mass_g / 1000 * G * L_ARM;
T = sortrows(T, {'Freq_Hz', 'Duty_pct', 'Trial'});
writetable(T, fullfile(outDir, 'stall_trials.csv'));
moving = abs(T.w_mean) > 0.5;                      % mean speed should be 0 at stall
if any(moving)
    warning('Some stall recordings show rotation: %s', strjoin(string(T.Freq_Hz(moving)) + "Hz-" + T.Duty_pct(moving) + "%", ', '));
end

%% 3) No-load speed and current (mean over the 7 rounds)
N = readtable(fullfile(nlDir, 'summary_all.csv'));
N.I0 = cal(N.Cur_raw_mean);
N.Vel_mean = abs(N.Vel_mean);                      % encoder counts the forward direction as negative
N = groupsummary(N, {'Freq_Hz', 'Duty_pct'}, 'mean', {'Vel_mean', 'I0'});

%% 4) One row per frequency x duty
P = groupsummary(T, {'Freq_Hz', 'Duty_pct'}, {'mean', 'std'}, {'Mass_g', 'Ts_Nm', 'Is_A'});
P = innerjoin(P, N(:, {'Freq_Hz', 'Duty_pct', 'mean_Vel_mean', 'mean_I0'}), 'Keys', {'Freq_Hz', 'Duty_pct'});
P = renamevars(P, {'mean_Vel_mean', 'mean_I0', 'mean_Ts_Nm', 'mean_Is_A'}, {'w0', 'I0', 'Ts', 'Is'});
P.V = P.Duty_pct / 100 * VS;
P.Kt_point = P.Ts ./ (P.Is - P.I0);                  % N*m per A above the no-load current
P.turns = P.w0 > 1;                                  % no-load point exists (outside the dead zone)

%% 5) Motor constants
% K_m (slides: tau = K_m i, tau_ST = K_m v_in/R = K_m i_ST): least squares through the origin
Kt = sum(T.Ts_Nm .* T.Is_A) / sum(T.Is_A.^2);
rk = 1 - sum((T.Ts_Nm - Kt * T.Is_A).^2) / sum((T.Ts_Nm - mean(T.Ts_Nm)).^2);   % R^2
pk = polyfit(T.Is_A, T.Ts_Nm, 1);                    % with intercept, for comparison only
% R: at stall w = 0 -> V = R * Is
q = P(P.Duty_pct >= FIT_DUTY, :);
R = q.Is \ q.V;
% Ke: at no load V - R*I0 = Ke * w0
Ke = q.w0 \ (q.V - R * q.I0);
L_implied = L_ARM * Ke / Kt;                         % arm length that would make K_m = K_b
P.B = Kt * P.I0 ./ P.w0; P.B(~(P.w0 > 1)) = NaN;      % viscous damping (slides: i_NL = B w_NL / K_m)

%% 6) Curves for every frequency x duty
nT = 200;
P.Tmax_eff = NaN(height(P), 1); P.eta_max = NaN(height(P), 1);
P.Pmax = NaN(height(P), 1);     P.T_at_Pmax = NaN(height(P), 1);
curves = cell(height(P), 1);
for i = 1:height(P)
    if ~P.turns(i), continue; end                    % motor does not turn at no load: no curve
    tau = linspace(0, P.Ts(i), nT)';
    om  = P.w0(i) * (1 - tau / P.Ts(i));
    I   = P.I0(i) + (P.Is(i) - P.I0(i)) * tau / P.Ts(i);
    Po  = tau .* om;
    Pin = P.V(i) * I;
    eta = 100 * Po ./ Pin;
    curves{i} = table(tau, om, I, Po, Pin, eta);
    [P.eta_max(i), ie] = max(eta); P.Tmax_eff(i) = tau(ie);
    [P.Pmax(i), ip] = max(Po);     P.T_at_Pmax(i) = tau(ip);
end
writetable(P, fullfile(outDir, 'characteristic_points.csv'));

%% 7) Numbers
fid = fopen(fullfile(outDir, 'numbers.txt'), 'w');
pr = @(varargin) [fprintf(varargin{:}); fprintf(fid, varargin{:})];
pr('Parameters: L_ARM = %.4f m, VS = %.2f V, g = %.2f m/s^2\n', L_ARM, VS, G);
pr('Stall trials: %d, frequencies %s Hz\n\n', height(T), mat2str(unique(T.Freq_Hz)'));
pr('K_m (tau_ST = K_m i_ST, all trials) = %.4f N*m/A, R^2 = %.4f  (fit with intercept: %.4f, b = %.4f)\n', Kt, rk, pk(1), pk(2));
pr('R  (stall, V = R*Is, duty >= %d %%)  = %.3f ohm\n', FIT_DUTY, R);
pr('K_b (no load, v_in - R i_NL = K_b w_NL) = %.4f V*s/rad\n', Ke);
pr('K_m/K_b = %.3f  -> K_m = K_b if the arm length is %.4f m\n', Kt / Ke, L_implied);
pr('B at 100 %% duty, 2 kHz = %.3g N*m*s/rad\n\n', P.B(P.Freq_Hz == 2000 & P.Duty_pct == 100));
pr('%6s %5s %8s %8s %8s %8s %8s %9s %8s %8s\n', 'f(Hz)', 'D%', 'w0', 'I0(A)', 'm(g)', 'Ts(Nm)', 'Is(A)', 'Kt_pt', 'Pmax(W)', 'eta_max%');
for i = 1:height(P)
    pr('%6d %5d %8.1f %8.3f %8.1f %8.4f %8.3f %9.4f %8.2f %8.1f\n', P.Freq_Hz(i), P.Duty_pct(i), P.w0(i), P.I0(i), ...
        P.mean_Mass_g(i), P.Ts(i), P.Is(i), P.Kt_point(i), P.Pmax(i), P.eta_max(i));
end
fclose(fid);

%% 8) Figures
freqs  = unique(P.Freq_Hz)';
fcol   = [0.165 0.471 0.839; 0.922 0.408 0.204; 0.106 0.686 0.478];   % categorical: blue, orange, aqua
fmark  = {'o', 's', '^'};
duties = unique(P.Duty_pct)';
ramp   = interp1([0 1], [0.72 0.83 0.95; 0.04 0.18 0.42], linspace(0, 1, numel(duties)));  % light -> dark blue
flab   = @(f) sprintf('%g Hz', f);
style  = @(ax) set(ax, 'Box', 'off', 'GridAlpha', 0.12, 'TickDir', 'out', 'FontSize', 10);

% 8a) Motor constants
fig = figure('Color', 'w', 'Position', [60 60 1350 420], 'Visible', 'off');
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(freqs)
    m = T.Freq_Hz == freqs(k);
    plot(T.Is_A(m), T.Ts_Nm(m), fmark{k}, 'Color', fcol(k, :), 'MarkerFaceColor', fcol(k, :), 'MarkerSize', 6, 'DisplayName', flab(freqs(k)));
end
xx = [0 max(T.Is_A) * 1.05];
plot(xx, Kt * xx, 'k-', 'LineWidth', 1.2, 'DisplayName', sprintf('\\tau_{ST} = K_m i_{ST}, K_m = %.4f N·m/A', Kt));
xlabel('Stall current i_{ST} (A)'); ylabel('Stall torque \tau_{ST} (N·m)');
title(sprintf('Motor-torque constant K_m (R^2 = %.3f)', rk)); legend('Location', 'northwest');
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(freqs)
    m = P.Freq_Hz == freqs(k);
    plot(P.Is(m), P.V(m), ['-' fmark{k}], 'Color', fcol(k, :), 'MarkerFaceColor', fcol(k, :), 'LineWidth', 1, 'DisplayName', flab(freqs(k)));
end
plot(xx, R * xx, 'k-', 'LineWidth', 1.2, 'DisplayName', sprintf('v_{in} = R i_{ST}, R = %.2f \\Omega', R));
xlabel('Stall current i_{ST} (A)'); ylabel('Input voltage v_{in} = D·V_{dd} (V)'); title('Armature resistance (stall)'); legend('Location', 'northwest');
ax = nexttile; hold on; grid on; style(ax);
for k = 1:numel(freqs)
    m = P.Freq_Hz == freqs(k);
    plot(P.w0(m), P.V(m) - R * P.I0(m), ['-' fmark{k}], 'Color', fcol(k, :), 'MarkerFaceColor', fcol(k, :), 'LineWidth', 1, 'DisplayName', flab(freqs(k)));
end
ww = [0 max(P.w0) * 1.05];
plot(ww, Ke * ww, 'k-', 'LineWidth', 1.2, 'DisplayName', sprintf('K_b = %.4f V·s/rad', Ke));
xlabel('No-load speed \omega_{NL} (rad/s)'); ylabel('Back-EMF v_{in} - R i_{NL} (V)'); title('Back-EMF constant K_b (no load)'); legend('Location', 'northwest');
exportgraphics(fig, fullfile(outDir, 'fig_motor_constants.png'), 'Resolution', 170); close(fig);

% 8b) Characteristic curves, one figure per PWM frequency
for f = freqs
    fig = figure('Color', 'w', 'Position', [60 60 1250 860], 'Visible', 'off');
    tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('DC motor characteristic, Sign-Magnitude, PWM %g Hz, V_S = %g V, L_{arm} = %.3f m', f, VS, L_ARM), 'FontWeight', 'bold');
    yl = {'Speed \omega (rad/s)', 'Current I (A)', 'Output power P_{out} (W)', 'Efficiency \eta (%)'};
    tt = {'Speed vs torque', 'Current vs torque', 'Power vs torque', 'Efficiency vs torque'};
    col = {'om', 'I', 'Po', 'eta'};
    for p = 1:4
        ax = nexttile; hold on; grid on; style(ax);
        for j = 1:numel(duties)
            i = find(P.Freq_Hz == f & P.Duty_pct == duties(j));
            if isempty(i) || isempty(curves{i}), continue; end
            cv = curves{i};
            plot(cv.tau, cv.(col{p}), '-', 'Color', ramp(j, :), 'LineWidth', 1.6, 'DisplayName', sprintf('%d %%', duties(j)));
            if p == 1     % measured points: no-load speed and stall torque
                plot([0 P.Ts(i)], [P.w0(i) 0], 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 5, 'HandleVisibility', 'off');
            elseif p == 2
                plot([0 P.Ts(i)], [P.I0(i) P.Is(i)], 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 5, 'HandleVisibility', 'off');
            end
        end
        xlabel('Load torque \tau_L (N·m)'); ylabel(yl{p}); title(tt{p});
        if p == 1, lg = legend('Location', 'northeast', 'NumColumns', 2); title(lg, 'Duty'); end
        xlim([0 max(P.Ts) * 1.03]);
    end
    exportgraphics(fig, fullfile(outDir, sprintf('fig_characteristic_%dHz.png', f)), 'Resolution', 170); close(fig);
end

% 8c) Effect of duty and PWM frequency
fig = figure('Color', 'w', 'Position', [60 60 1250 860], 'Visible', 'off');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
yv = {'Ts', 'Is', 'Pmax', 'eta_max'};
yl = {'Stall torque \tau_{ST} (N·m)', 'Stall current i_{ST} (A)', 'Max output power (W)', 'Max efficiency (%)'};
ysd = {'std_Ts_Nm', 'std_Is_A', '', ''};
for p = 1:4
    ax = nexttile; hold on; grid on; style(ax);
    for k = 1:numel(freqs)
        q = P(P.Freq_Hz == freqs(k), :);
        if isempty(ysd{p})
            plot(q.Duty_pct, q.(yv{p}), ['-' fmark{k}], 'Color', fcol(k, :), 'MarkerFaceColor', fcol(k, :), 'LineWidth', 1.2, 'DisplayName', flab(freqs(k)));
        else
            errorbar(q.Duty_pct, q.(yv{p}), q.(ysd{p}), ['-' fmark{k}], 'Color', fcol(k, :), 'MarkerFaceColor', fcol(k, :), 'LineWidth', 1.2, 'DisplayName', flab(freqs(k)));
        end
    end
    xlabel('Duty cycle (%)'); ylabel(yl{p}); xlim([0 105]); legend('Location', 'northwest');
end
exportgraphics(fig, fullfile(outDir, 'fig_duty_effect.png'), 'Resolution', 170); close(fig);

% 8d) Datasheet-style summary: speed, current, power, efficiency vs torque on one plot
%     (one figure per PWM frequency, duty SUM_DUTY), with the motor specifications beside it
SUM_DUTY = 100;
scol  = [0.165 0.471 0.839; 0.922 0.408 0.204; 0.384 0.314 0.839; 0.000 0.514 0.000];  % speed, current, power, efficiency
rpm   = 60 / (2*pi);
nice  = @(v) 6 * min([1 2 2.5 5 10] * 10^floor(log10(v/6)) .* ([1 2 2.5 5 10] * 10^floor(log10(v/6)) >= v/6 - eps) + 1e9 * ([1 2 2.5 5 10] * 10^floor(log10(v/6)) < v/6 - eps));
for f = freqs
    i = find(P.Freq_Hz == f & P.Duty_pct == SUM_DUTY);
    if isempty(i) || isempty(curves{i}), continue; end
    cv = curves{i};
    [~, ie] = max(cv.eta); [~, ip] = max(cv.Po);
    Veff = P.V(i);

    fig = figure('Color', 'w', 'Position', [40 40 1500 640], 'Visible', 'off');
    pos = [0.065 0.20 0.42 0.70];                    % main plot area
    ys  = {cv.om * rpm, cv.I, cv.Po, cv.eta};
    lim = cellfun(@(y) nice(max(y) * 1.02), ys);
    yl  = {'Speed (rpm)', 'Current (A)', 'Power out (W)', 'Efficiency (%)'};
    nm  = {'Speed', 'Current', 'Power (out)', 'Efficiency'};
    ax0 = axes('Position', pos); hold(ax0, 'on'); grid(ax0, 'on');
    set(ax0, 'Box', 'off', 'TickDir', 'out', 'GridAlpha', 0.12, 'FontSize', 10, 'YLim', [0 lim(1)], ...
        'YTick', linspace(0, lim(1), 7), 'XLim', [0 P.Ts(i) * 1.04], 'YColor', scol(1, :));
    xlabel(ax0, 'Load torque \tau_L (N·m)'); ylabel(ax0, yl{1});
    h = gobjects(4, 1);
    h(1) = plot(ax0, cv.tau, ys{1}, 'Color', scol(1, :), 'LineWidth', 2.2);
    % the other three curves: own transparent axes, same x, own y scale
    for k = 2:4
        a = axes('Position', pos, 'Color', 'none', 'XLim', ax0.XLim, 'YLim', [0 lim(k)], 'Visible', 'off'); hold(a, 'on');
        h(k) = plot(a, cv.tau, ys{k}, 'Color', scol(k, :), 'LineWidth', 2.2);
        if k == 4   % guide lines at the max-efficiency point
            plot(a, cv.tau(ie) * [1 1], [0 cv.eta(ie)], '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8);
            plot(a, cv.tau(ie), cv.eta(ie), 'o', 'Color', scol(4, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7);
        elseif k == 3
            plot(a, cv.tau(ip) * [1 1], [0 cv.Po(ip)], ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8);
            plot(a, cv.tau(ip), cv.Po(ip), 'o', 'Color', scol(3, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7);
        end
        % y-axis ruler to the right of the plot
        r = axes('Position', [pos(1) + pos(3) + (k - 2) * 0.062, pos(2), 1e-4, pos(4)], 'Color', 'none', ...
            'XColor', 'none', 'YAxisLocation', 'right', 'YLim', [0 lim(k)], 'YTick', linspace(0, lim(k), 7), ...
            'YColor', scol(k, :), 'TickDir', 'out', 'FontSize', 9);
        ylabel(r, yl{k}, 'Color', scol(k, :));
    end
    title(ax0, sprintf('DC Motor Performance - Sign-Magnitude, PWM %g Hz, duty %d %% (%.1f V)', f, SUM_DUTY, Veff), 'FontSize', 12);
    legend(ax0, h, nm, 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 11, 'Position', [pos(1) 0.02 pos(3) 0.05]);

    % specifications (from the measured points and the linear model)
    sp = {
        '\bfMotor Specifications (measured)\rm'
        sprintf('-  Supply / average voltage: %.0f V / %.1f V', VS, Veff)
        sprintf('-  No-load speed: %.0f rpm  (%.1f rad/s)', P.w0(i) * rpm, P.w0(i))
        sprintf('-  No-load current: %.0f mA', 1000 * P.I0(i))
        sprintf('-  Stall torque: %.3f N·m  (%.2f kg·cm)', P.Ts(i), P.Ts(i) / G * 100)
        sprintf('-  Stall current: %.2f A', P.Is(i))
        sprintf('-  Max power out: %.1f W  at %.3f N·m, %.0f rpm', cv.Po(ip), cv.tau(ip), cv.om(ip) * rpm)
        sprintf('-  Max efficiency: %.1f %%  at %.3f N·m, %.0f rpm, %.2f A', cv.eta(ie), cv.tau(ie), cv.om(ie) * rpm, cv.I(ie))
        sprintf('-  Motor-torque constant K_m: %.4f N·m/A', Kt)
        sprintf('-  Back-EMF constant K_b: %.4f V·s/rad', Ke)
        sprintf('-  Armature resistance R: %.2f \\Omega', R)
        sprintf('-  Torque arm r: %.1f mm', 1000 * L_ARM)
        ''
        '\itEfficiency (%) = \tau\omega / (V i) \cdot 100 = P_{out} / P_{in} \cdot 100\rm'
        };
    annotation(fig, 'textbox', [0.665 0.10 0.33 0.80], 'String', sp, 'Interpreter', 'tex', 'EdgeColor', 'none', ...
        'FontSize', 11, 'VerticalAlignment', 'middle', 'FitBoxToText', 'off');
    exportgraphics(fig, fullfile(outDir, sprintf('fig_summary_%dHz.png', f)), 'Resolution', 170); close(fig);
end

fprintf('\nSaved to %s\n', outDir);
