%% fft_lowpass_current.m
% FFT of the current signal + low-pass filter design (Current (A) from calibratecurrent*-test.mat)
%
% - FFT (one-sided amplitude spectrum, Hann window) of the steady part of each file
% - 2nd-order Butterworth low-pass, discretized with Tustin (prewarped), Ts = 1 ms
%   (only MATLAB + Control System Toolbox needed, no Signal Processing Toolbox)
% - compares several cutoff frequencies and applies the chosen one (FC) to the data
%
% Output: fft_current.png/.fig, lowpass_current.png/.fig, lowpass_noise.csv

here  = fileparts(mfilename('fullpath'));
files = dir(fullfile(here, 'calibratecurrent*A-test.mat'));
Fs    = 1000;              % Hz (model fixed step 0.001 s)
Ts    = 1/Fs;
FC    = 20;                % Hz, chosen cutoff  <-- change here
FC_LIST = [5 10 20 50];    % Hz, cutoffs to compare

%% Load
S = struct('I', {}, 't', {}, 'y', {}, 'on', {});
for k = 1:numel(files)
    tok = regexp(files(k).name, 'calibratecurrent([\d.]+)A-test\.mat', 'tokens', 'once');
    if isempty(tok), continue; end
    s   = load(fullfile(here, files(k).name));
    ts  = s.data.getElement('Current (A)').Values;
    raw = s.data.getElement('Current (PA1)').Values;
    ok  = double(squeeze(raw.Data)) > 0;          % drop samples before the board sends data
    t = ts.Time(ok); y = double(squeeze(ts.Data(ok)));
    % steady 'on' part, 0.4 s away from the edges
    ym  = movmean(y, 200);
    on  = ym > (prctile(ym, 5) + prctile(ym, 95))/2;
    bad = movmax(double([0; abs(diff(on))]), round(0.8*Fs)) > 0 | t < t(1) + 0.5;
    S(end+1) = struct('I', str2double(tok{1}), 't', t, 'y', y, 'on', on & ~bad); %#ok<SAGROW>
end
[~, o] = sort([S.I]); S = S(o);

%% FFT
fig1 = figure('Name', 'FFT current', 'Color', 'w', 'Position', [80 80 1300 520]);
tiledlayout(1, 2, 'TileSpacing', 'compact');
nexttile; hold on; grid on; box on;
for k = 1:numel(S)
    [f, A] = ampSpectrum(S(k).y(S(k).on), Fs);
    plot(f, movmean(A, 9) * 1000, 'DisplayName', sprintf('%.1f A', S(k).I));
end
set(gca, 'YScale', 'log'); xlim([0 Fs/2]);
xline(50, 'k:', '50 Hz', 'HandleVisibility', 'off');
xlabel('Frequency (Hz)'); ylabel('Amplitude (mA)');
title('FFT of current (steady part, mean removed, smoothed)');
legend('Location', 'northeast');

% detail 0-100 Hz for the biggest current (unsmoothed)
nexttile; hold on; grid on; box on;
[f, A] = ampSpectrum(S(end).y(S(end).on), Fs);
plot(f, A * 1000);
xlim([0 100]); xline(50, 'r:', '50 Hz');
[pk, ip] = max(A(f > 1));  fpk = f(find(f > 1, 1) - 1 + ip);
xlabel('Frequency (Hz)'); ylabel('Amplitude (mA)');
title(sprintf('%.1f A, 0-100 Hz (largest peak %.1f Hz, %.1f mA)', S(end).I, fpk, pk*1000));
savefig(fig1, fullfile(here, 'fft_current.fig'));
exportgraphics(fig1, fullfile(here, 'fft_current.png'), 'Resolution', 200);

%% Low-pass filters
filt = struct('fc', {}, 'b', {}, 'a', {});
for fc = unique([FC_LIST FC])
    [b, a] = butter2(fc, Ts);
    filt(end+1) = struct('fc', fc, 'b', b, 'a', a); %#ok<SAGROW>
end

% noise (SD) in the steady part, before and after filtering
rows = [];
for k = 1:numel(S)
    r = [S(k).I, std(S(k).y(S(k).on))];
    for j = 1:numel(filt)
        yf = lpf(filt(j), S(k).y);
        r(end+1) = std(yf(S(k).on)); %#ok<AGROW>
    end
    rows = [rows; r]; %#ok<AGROW>
end
names = [{'Current_A', 'SD_raw_mA'}, arrayfun(@(F) sprintf('SD_fc%gHz_mA', F.fc), filt, 'UniformOutput', false)];
T = array2table([rows(:,1), rows(:,2:end)*1000], 'VariableNames', names);
disp(T);
writetable(T, fullfile(here, 'lowpass_noise.csv'));

% step response delay (10-90 % rise time) of each filter
fprintf('\n%-8s %-12s %-14s %s\n', 'fc (Hz)', 'SD (mA)', 'rise 10-90%', 'coefficients');
for j = 1:numel(filt)
    st = lpf(filt(j), [zeros(50,1); ones(2000,1)]); st = st(51:end);
    tr = (find(st >= 0.9, 1) - find(st >= 0.1, 1)) * Ts * 1000;
    filt(j).rise_ms = tr;
    fprintf('%-8g %-12.1f %-14s b = %s, a = %s\n', filt(j).fc, mean(T{:, 2 + j}), ...
        sprintf('%.0f ms', tr), mat2str(filt(j).b, 6), mat2str(filt(j).a, 6));
end
jc = find([filt.fc] == FC);
fprintf('\nChosen FC = %g Hz:  b = %s\n                    a = %s\n', FC, mat2str(filt(jc).b, 8), mat2str(filt(jc).a, 8));

%% Plots
fig2 = figure('Name', 'Low-pass current', 'Color', 'w', 'Position', [80 80 1400 800]);
tiledlayout(2, 2, 'TileSpacing', 'compact');

% filter frequency responses
nexttile; hold on; grid on; box on;
fr = logspace(-1, log10(Fs/2), 600);
for j = 1:numel(filt)
    H = freqResp(filt(j), fr, Fs);
    plot(fr, 20*log10(abs(H)), 'LineWidth', 1.2 + (filt(j).fc == FC), ...
        'DisplayName', sprintf('f_c = %g Hz', filt(j).fc));
end
set(gca, 'XScale', 'log'); ylim([-60 5]); xlim([0.1 Fs/2]);
yline(-3, 'k:', '-3 dB', 'HandleVisibility', 'off');
xline(50, 'r:', '50 Hz', 'HandleVisibility', 'off');
xlabel('Frequency (Hz)'); ylabel('Gain (dB)');
title('2nd-order Butterworth low-pass (Tustin, T_s = 1 ms)');
legend('Location', 'southwest');

% noise vs cutoff
nexttile; hold on; grid on; box on;
sdF = mean(rows(:, 3:end), 1) * 1000;
plot([filt.fc], sdF, '-o', 'LineWidth', 1.2, 'MarkerFaceColor', 'auto');
yline(mean(rows(:,2))*1000, 'k--', sprintf('raw %.0f mA', mean(rows(:,2))*1000));
for j = 1:numel(filt)
    text(filt(j).fc, sdF(j), sprintf('  %.1f mA\n  rise %.0f ms', sdF(j), filt(j).rise_ms), 'VerticalAlignment', 'bottom');
end
set(gca, 'XScale', 'log'); xlim([3 100]); ylim([0 1.15*mean(rows(:,2))*1000]);
xlabel('Cutoff frequency f_c (Hz)'); ylabel('Noise SD (mA)');
title('Noise left after filtering (mean over all currents)');

% time signal: raw vs filtered (all currents)
nexttile([1 2]); hold on; grid on; box on;
c = lines(numel(S));
for k = 1:numel(S)
    plot(S(k).t, S(k).y, 'Color', [c(k,:) 0.18], 'HandleVisibility', 'off');
    plot(S(k).t, lpf(filt(jc), S(k).y), 'Color', c(k,:), 'LineWidth', 1.3, ...
        'DisplayName', sprintf('%.1f A', S(k).I));
end
xlabel('Time (s)'); ylabel('Current (A)');
title(sprintf('Current (A): raw (light) vs low-pass f_c = %g Hz (dark)', FC));
legend('Location', 'eastoutside');

savefig(fig2, fullfile(here, 'lowpass_current.fig'));
exportgraphics(fig2, fullfile(here, 'lowpass_current.png'), 'Resolution', 200);
fprintf('Saved fft_current.png, lowpass_current.png, lowpass_noise.csv in %s\n', here);

%% ---------- local functions ----------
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

function [b, a] = butter2(fc, Ts)
% 2nd-order Butterworth low-pass, Tustin with prewarp at fc (Control System Toolbox)
wc = 2*pi*fc;
Hc = tf(wc^2, [1 sqrt(2)*wc wc^2]);
Hd = c2d(Hc, Ts, c2dOptions('Method', 'tustin', 'PrewarpFrequency', wc));
[b, a] = tfdata(Hd, 'v');
end

function y = lpf(F, x)
% causal filter (same as the Discrete Transfer Fcn block in real time),
% started at the first sample's value so there is no start-up jump
x = x(:);
pad = repmat(x(1), 2000, 1);
y = filter(F.b, F.a, [pad; x]);
y = y(numel(pad)+1:end);
end

function H = freqResp(F, f, Fs)
z = exp(1j*2*pi*f/Fs);
H = polyval(F.b, z) ./ polyval(F.a, z);
end
