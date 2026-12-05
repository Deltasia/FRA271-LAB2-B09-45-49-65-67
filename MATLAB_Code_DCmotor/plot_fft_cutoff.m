function plot_fft_cutoff(runDir, fc, order)
%PLOT_FFT_CUTOFF  FFT of the raw encoder speed noise per PWM + low-pass cutoff frequency.
%   plot_fft_cutoff                    % newest PWMlowpass/run_*, fc = 20 Hz, order 2
%   plot_fft_cutoff(runDir, fc, order)
%   Saves <runDir>/velocity_noise/fft_cutoff.png/.fig

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(runDir)
    d = dir(fullfile(here, 'PWMlowpass', 'run_*')); d = d([d.isdir]);
    [~, i] = max([d.datenum]); runDir = fullfile(d(i).folder, d(i).name);
end
if nargin < 2 || isempty(fc), fc = 20; end
if nargin < 3 || isempty(order), order = 2; end

S  = load(fullfile(runDir, 'raw_out.mat')); lo = S.out.logsout;
v  = lo.getElement('Motor Angular Velocity').Values;
t  = v.Time; y = double(squeeze(v.Data));
Ts = median(diff(t)); Fs = 1/Ts;
at = @(n) interp1(lo.getElement(n).Values.Time, double(squeeze(lo.getElement(n).Values.Data)), t, 'previous', 'extrap');
REC = at('pt_rec') > 0.5; D = at('pt_duty'); TR = at('pt_trial');
[b, a] = lpf_design(fc, order, Ts);
yf = filter(b, a, y);

duties = unique(D(REC & D > 0))';
c = lines(numel(duties));
fig = figure('Name', 'FFT + cutoff', 'Color', 'w', 'Position', [40 40 1500 850]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
title(tl, sprintf('Encoder speed FFT and low-pass cutoff  (Butterworth order %d, f_c = %g Hz)  -  %s', ...
    order, fc, runDir), 'Interpreter', 'tex', 'FontSize', 10);

fr = linspace(0, Fs/2, 2000);
H  = abs(polyval(b, exp(1j*2*pi*fr/Fs)) ./ polyval(a, exp(1j*2*pi*fr/Fs)));

for pass = 1:2
    ax = nexttile(tl, pass); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    if pass == 1, xl = [0 100]; else, xl = [0 Fs/2]; end
    rot = zeros(size(duties));
    for i = 1:numel(duties)
        tr = unique(TR(REC & D == duties(i)))';
        A = 0;
        for j = tr
            x = y(REC & D == duties(i) & TR == j);
            [f, Aj] = ampSpectrum(x, Fs);
            if isscalar(A), A = Aj; else, n = min(numel(A), numel(Aj)); A = A(1:n) + Aj(1:n); f = f(1:n); end
            rot(i) = rot(i) + abs(mean(x))/(2*pi)/numel(tr);
        end
        A = A / numel(tr);
        plot(ax, f, A, 'Color', c(i,:), 'DisplayName', sprintf('PWM %g %%  (rotation %.1f Hz)', duties(i), rot(i)));
    end
    set(ax, 'YScale', 'log'); xlim(ax, xl);
    yl = ylim(ax);
    for i = 1:numel(duties)
        xline(ax, rot(i), ':', 'Color', c(i,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
    end
    xline(ax, fc, 'r-', sprintf('f_c = %g Hz', fc), 'LineWidth', 2, 'LabelOrientation', 'horizontal', ...
        'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
    patch(ax, [fc xl(2) xl(2) fc], [yl(1) yl(1) yl(2) yl(2)], [1 0 0], 'FaceAlpha', 0.05, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
    ylim(ax, yl);
    ylabel(ax, 'Noise amplitude (rad/s)');
    yyaxis(ax, 'right');
    plot(ax, fr, 20*log10(H), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Filter gain (dB, right axis)');
    ylabel(ax, 'Filter gain (dB)'); ylim(ax, [-60 5]); ax.YAxis(2).Color = [0.8 0 0];
    yyaxis(ax, 'left');
    xlabel(ax, 'Frequency (Hz)');
    if pass == 1
        title(ax, 'Raw speed FFT, 0-100 Hz (dotted = rotation frequency of each PWM, shaded = stop band)');
        legend(ax, 'Location', 'northeast', 'FontSize', 8);
    else
        title(ax, sprintf('Raw speed FFT, full band 0-%g Hz', Fs/2));
    end
end

% raw vs filtered spectrum, PWM 50 %
ax = nexttile(tl, 3); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
dd = duties(min(2, end));
idx = REC & D == dd & TR == 1;
[f, A0] = ampSpectrum(y(idx), Fs); [~, A1] = ampSpectrum(yf(idx), Fs);
plot(ax, f, A0, 'Color', [0.6 0.6 0.6], 'DisplayName', 'raw');
plot(ax, f, A1, 'b', 'DisplayName', sprintf('after LPF f_c = %g Hz', fc));
xline(ax, fc, 'r-', sprintf('f_c = %g Hz', fc), 'LineWidth', 2, 'HandleVisibility', 'off');
set(ax, 'YScale', 'log'); xlim(ax, [0 Fs/2]);
xlabel(ax, 'Frequency (Hz)'); ylabel(ax, 'Amplitude (rad/s)');
title(ax, sprintf('PWM %g %% trial 1: spectrum before / after the filter', dd)); legend(ax, 'Location', 'northeast');

% time signal raw vs filtered
ax = nexttile(tl, 4); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
ii = find(idx); ii = ii(1:min(end, round(0.5*Fs)));
plot(ax, (t(ii) - t(ii(1)))*1000, y(ii), 'Color', [0.6 0.6 0.6], 'DisplayName', sprintf('raw (SD %.2f)', std(y(idx))));
plot(ax, (t(ii) - t(ii(1)))*1000, yf(ii), 'b', 'LineWidth', 1.5, 'DisplayName', sprintf('LPF %g Hz (SD %.2f)', fc, std(yf(idx))));
xlabel(ax, 'Time (ms)'); ylabel(ax, 'Speed (rad/s)');
title(ax, sprintf('PWM %g %% trial 1: first 0.5 s', dd)); legend(ax, 'Location', 'best');

od = fullfile(runDir, 'velocity_noise'); if ~isfolder(od), mkdir(od); end
savefig(fig, fullfile(od, 'fft_cutoff.fig'));
exportgraphics(fig, fullfile(od, 'fft_cutoff.png'), 'Resolution', 170);
fprintf('Saved %s\n', fullfile(od, 'fft_cutoff.png'));
end

function [f, A] = ampSpectrum(x, Fs)
x = x(:) - mean(x); n = numel(x);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/n);
X = fft(x .* w) / sum(w);
h = 1:floor(n/2) + 1;
A = abs(X(h)); A(2:end) = 2*A(2:end);
f = (h - 1)' * Fs / n;
end
