function R = analyze_velocity_noise(runDir, opts)
%ANALYZE_VELOCITY_NOISE  Encoder speed noise analysis + low-pass filter design.
%
%   R = analyze_velocity_noise            % newest PWMlowpass/run_* folder
%   R = analyze_velocity_noise(runDir)    % a given run folder (needs raw_out.mat)
%   R = analyze_velocity_noise(runDir, struct('order', 2))
%
%   Uses the RAW (unfiltered) 'Motor Angular Velocity' from the PWM test in MotorXploer.slx
%   (pt_duty / pt_trial / pt_rec mark the recording windows). Works with any number of trials.
%
%   Tools used (MATLAB + Control System Toolbox only):
%     1  repeatability: mean / noise SD of every trial, CV % between trials
%     2  FFT amplitude spectrum per PWM (Hann window, averaged over trials)
%     3  Welch PSD (1024-point Hann segments, 50 % overlap) + cumulative noise power
%     4  spectrogram (STFT) of the whole run, with the rotation frequency overlaid
%     5  noise histogram + encoder quantization step (-> counts per revolution)
%     6  autocorrelation of the noise (periodic ripple)
%     7  motor step response (time constant) from every PWM step in the run
%     8  low-pass candidates (Butterworth order 1/2/4, many fc): noise left, ripple
%        attenuation, rise time -> recommended fc (filter rise <= 1/2 of the motor rise)
%
%   Output: <runDir>/velocity_noise/
%     repeatability_trials.csv, repeatability_pwm.csv, filter_candidates.csv,
%     velocity_noise_analysis.png/.fig, velocity_repeatability.png/.fig,
%     velocity_filter_design.png/.fig, report.txt

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(runDir)
    d = dir(fullfile(here, 'PWMlowpass', 'run_*'));
    d = d([d.isdir]);
    if isempty(d), error('No PWMlowpass/run_* folder found.'); end
    [~, i] = max([d.datenum]);
    runDir = fullfile(d(i).folder, d(i).name);
end
if nargin < 2, opts = struct(); end
ORDER    = getOpt(opts, 'order', 2);                         % order of the recommended filter
FC_LIST  = getOpt(opts, 'fc_list', [2 3 5 7 10 12 15 20 25 30 40 50]);
RISE_FRAC = getOpt(opts, 'rise_frac', 0.5);                  % filter rise <= this x motor rise

S  = load(fullfile(runDir, 'raw_out.mat'));
lo = S.out.logsout;
names = lo.getElementNames;
val = @(n) lo.getElement(n).Values;
v  = val('Motor Angular Velocity');
t  = v.Time;
y  = double(squeeze(v.Data));
Ts = median(diff(t)); Fs = 1/Ts;
at = @(ts) interp1(ts.Time, double(squeeze(ts.Data)), t, 'previous', 'extrap');
REC = at(val('pt_rec')) > 0.5;
D   = at(val('pt_duty'));
TR  = at(val('pt_trial'));
if any(strcmp(names, 'PWM Range (echo)')), E = at(val('PWM Range (echo)')); else, E = D; end
hasBlk = any(strcmp(names, 'Velocity LPF'));
if hasBlk, yb = at(val('Velocity LPF')); end

outDir = fullfile(runDir, 'velocity_noise');
if ~isfolder(outDir), mkdir(outDir); end

pairs  = unique([D(REC) TR(REC)], 'rows');
duties = unique(pairs(:, 1))';
moving = duties(duties > 0);
nTr    = max(pairs(:, 2));
win    = @(p) REC & D == pairs(p, 1) & TR == pairs(p, 2);

%% 1 Repeatability
T1 = table();
for p = 1:size(pairs, 1)
    x = y(win(p));
    [f, A] = ampSpectrum(x, Fs);
    ok = f > 1;
    [~, ip] = max(A(ok)); fo = f(ok);
    if std(x) == 0, fr = NaN; else, fr = fo(ip); end
    T1 = [T1; table(pairs(p,1), pairs(p,2), numel(x), mean(x), std(x), max(x) - min(x), ...
        abs(mean(x))/(2*pi), fr, 'VariableNames', {'PWM_pct','Trial','N','Vel_mean', ...
        'Noise_SD','Peak_to_peak','Rot_freq_Hz','Noise_peak_Hz'})]; %#ok<AGROW>
end
writetable(T1, fullfile(outDir, 'repeatability_trials.csv'));

T2 = table();
for dd = duties
    q = T1(T1.PWM_pct == dd, :);
    T2 = [T2; table(dd, height(q), mean(q.Vel_mean), std(q.Vel_mean), ...
        100*std(q.Vel_mean)/max(abs(mean(q.Vel_mean)), eps), max(q.Vel_mean) - min(q.Vel_mean), ...
        mean(q.Noise_SD), std(q.Noise_SD), mean(q.Rot_freq_Hz), mean(q.Noise_peak_Hz, 'omitnan'), ...
        'VariableNames', {'PWM_pct','Trials','Vel_mean','Vel_mean_SD_between_trials','CV_pct', ...
        'Vel_mean_range','Noise_SD_mean','Noise_SD_SD','Rot_freq_Hz','Noise_peak_Hz'})]; %#ok<AGROW>
end
T2.CV_pct(T2.PWM_pct == 0) = NaN;
writetable(T2, fullfile(outDir, 'repeatability_pwm.csv'));

%% 2-3 Spectra per PWM (moving only), averaged over trials
SP = struct('pwm', {}, 'f', {}, 'A', {}, 'fw', {}, 'P', {});
for dd = moving
    A = []; P = [];
    for p = find(pairs(:, 1) == dd)'
        x = y(win(p));
        [f, a] = ampSpectrum(x, Fs);
        [fw, pw] = welchPSD(x, Fs, 1024);
        if isempty(A), A = a; P = pw; else, n = min(numel(A), numel(a)); A = A(1:n) + a(1:n); f = f(1:n); P = P + pw; end
    end
    k = sum(pairs(:, 1) == dd);
    SP(end+1) = struct('pwm', dd, 'f', f(1:numel(A)), 'A', A/k, 'fw', fw, 'P', P/k); %#ok<AGROW>
end

%% 5 quantization step
u  = unique(round(y(REC & D > 0), 6));
du = diff(u); du = du(du > 1e-6);
q  = median(du(du < 1.5*min(du)));
cpr = 2*pi/(q*Ts);

%% 7 motor step responses (PWM from 0 to >0)
on = E > 0;
st = find(diff(on) == 1) + 1;
STP = table();
for k = 1:numel(st)
    i0 = st(k);
    i1 = min(i0 + round(1.5*Fs), numel(y));
    if any(~on(i0:i1)), continue; end
    seg = movmean(y(i0:i1), 5); tt = t(i0:i1) - t(i0);
    yf  = mean(seg(end - round(0.5*Fs):end));
    if abs(yf) < 1, continue; end
    r   = seg / yf;
    i10 = find(r >= 0.1, 1); i63 = find(r >= 0.632, 1); i90 = find(r >= 0.9, 1);
    STP = [STP; table(D(i0 + 5), yf, tt(i63)*1000, (tt(i90) - tt(i10))*1000, ...
        'VariableNames', {'PWM_pct','Vel_final','Tau63_ms','Rise10_90_ms'})]; %#ok<AGROW>
end
fast = STP(STP.PWM_pct >= 50, :);
if isempty(fast), fast = STP; end
motorRise = median(fast.Rise10_90_ms);
motorTau  = median(fast.Tau63_ms);

%% 8 filter candidates
orders = unique([1 2 4 ORDER]);
FC = table();
for N = orders
    for fc = FC_LIST
        if fc >= 0.5*Fs, continue; end
        [b, a] = lpf_design(fc, N, Ts);
        yf = filter(b, a, y);
        sdv = arrayfun(@(p) std(yf(win(p))), find(pairs(:,1) > 0)');
        sd0 = arrayfun(@(p) std(y(win(p))),  find(pairs(:,1) > 0)');
        stp = filter(b, a, ones(round(2*Fs), 1));
        rise = (find(stp >= 0.9, 1) - find(stp >= 0.1, 1)) * Ts * 1000;
        % attenuation at the measured ripple frequency of each moving PWM
        att = arrayfun(@(dd) 20*log10(abs(freqz1(b, a, mean(T1.Noise_peak_Hz(T1.PWM_pct == dd), 'omitnan'), Fs))), moving);
        FC = [FC; table(N, fc, mean(sdv), 100*(1 - mean(sdv)/mean(sd0)), rise, ...
            min(att), max(att), 'VariableNames', {'Order','fc_Hz','Noise_SD_left', ...
            'Noise_reduction_pct','Rise10_90_ms','Ripple_att_min_dB','Ripple_att_max_dB'})]; %#ok<AGROW>
    end
end
writetable(FC, fullfile(outDir, 'filter_candidates.csv'));

cand = FC(FC.Order == ORDER & FC.Rise10_90_ms <= RISE_FRAC*motorRise, :);
if isempty(cand), cand = FC(FC.Order == ORDER, :); cand = cand(end, :); end
cand = sortrows(cand, 'fc_Hz');
rec  = cand(1, :);                                 % lowest fc that is still fast enough
[bR, aR] = lpf_design(rec.fc_Hz, ORDER, Ts);
yR = filter(bR, aR, y);

%% Figure 1: noise analysis
c = lines(max(numel(moving), 1));
f1 = figure('Name', 'Velocity noise analysis', 'Color', 'w', 'Position', [30 30 1650 900]);
tl = tiledlayout(f1, 2, 3, 'TileSpacing', 'compact');
title(tl, sprintf('Encoder speed noise (raw, no filter) - %s', runDir), 'Interpreter', 'none', 'FontSize', 9);

nexttile(tl); hold on; grid on; box on;
for i = 1:numel(SP)
    plot(SP(i).f, SP(i).A, 'Color', c(i,:), 'DisplayName', sprintf('%g %%', SP(i).pwm));
    xline(T2.Rot_freq_Hz(T2.PWM_pct == SP(i).pwm), ':', 'Color', c(i,:), 'HandleVisibility', 'off');
end
set(gca, 'YScale', 'log'); xlim([0 100]);
xlabel('Frequency (Hz)'); ylabel('Amplitude (rad/s)');
title('FFT (0-100 Hz), dotted = rotation freq'); legend('Location', 'northeast');

nexttile(tl); hold on; grid on; box on;
for i = 1:numel(SP)
    plot(SP(i).fw, 10*log10(SP(i).P), 'Color', c(i,:), 'DisplayName', sprintf('%g %%', SP(i).pwm));
end
xlim([0 Fs/2]); xlabel('Frequency (Hz)'); ylabel('PSD (dB re (rad/s)^2/Hz)');
title('Welch PSD (1024 pts, 50 % overlap)'); legend('Location', 'northeast');

nexttile(tl); hold on; grid on; box on;
for i = 1:numel(SP)
    cp = cumsum(SP(i).P); cp = cp / cp(end) * 100;
    plot(SP(i).fw, cp, 'Color', c(i,:), 'LineWidth', 1.2, 'DisplayName', sprintf('%g %%', SP(i).pwm));
end
set(gca, 'XScale', 'log'); xlim([0.5 Fs/2]); ylim([0 100]);
yline(90, 'k:', '90 %', 'HandleVisibility', 'off');
xlabel('Frequency (Hz)'); ylabel('Cumulative noise power (%)');
title('Where the noise power is'); legend('Location', 'southeast');

nexttile(tl);
[tS, fS, PS] = stft1(y, Fs, 1024, 256);
imagesc(tS, fS, 10*log10(PS + eps)); axis xy; ylim([0 120]); hold on;
plot(t(1:50:end), abs(movmean(y(1:50:end), 20))/(2*pi), 'w:', 'LineWidth', 1);
cb = colorbar; cb.Label.String = 'dB';
xlabel('Time (s)'); ylabel('Frequency (Hz)'); title('Spectrogram (white = rotation freq)');

nexttile(tl); hold on; grid on; box on;
pTop = find(pairs(:, 1) == max(moving), 1);
if ~isempty(pTop)
    xn = y(win(pTop)) - mean(y(win(pTop)));
    histogram(xn, 'BinWidth', q, 'Normalization', 'pdf');
    xx = linspace(min(xn), max(xn), 200);
    plot(xx, exp(-xx.^2/(2*var(xn)))/sqrt(2*pi*var(xn)), 'r', 'LineWidth', 1.2);
end
xlabel('Noise (rad/s)'); ylabel('pdf');
title(sprintf('Noise histogram (PWM %g %%), step %.4g rad/s = %.0f counts/rev', max(moving), q, cpr));

nexttile(tl); hold on; grid on; box on;
for i = 1:numel(SP)
    p = find(pairs(:, 1) == SP(i).pwm, 1);
    [lag, ac] = autocorr1(y(win(p)), round(0.5*Fs));
    plot(lag*Ts*1000, ac, 'Color', c(i,:), 'DisplayName', sprintf('%g %%', SP(i).pwm));
end
xlabel('Lag (ms)'); ylabel('Autocorrelation'); title('Noise autocorrelation (trial 1)');
legend('Location', 'northeast');
saveFig(f1, outDir, 'velocity_noise_analysis');

%% Figure 2: repeatability
f2 = figure('Name', 'Velocity repeatability', 'Color', 'w', 'Position', [60 60 1400 480]);
tl2 = tiledlayout(f2, 1, 3, 'TileSpacing', 'compact');
title(tl2, sprintf('Repeatability: %d trial(s) per PWM', nTr));
ct = lines(nTr);
nexttile(tl2); hold on; grid on; box on;
for j = 1:nTr
    q1 = T1(T1.Trial == j, :);
    plot(q1.PWM_pct + (j - (nTr+1)/2)*1.2, q1.Vel_mean, 'o', 'Color', ct(j,:), 'MarkerFaceColor', ct(j,:), 'DisplayName', sprintf('trial %d', j));
end
xlabel('PWM (%)'); ylabel('Mean speed (rad/s)'); title('Mean speed per trial'); legend('Location', 'best');
nexttile(tl2); hold on; grid on; box on;
bar(T2.PWM_pct(T2.PWM_pct > 0), T2.CV_pct(T2.PWM_pct > 0));
xlabel('PWM (%)'); ylabel('CV of mean speed (%)'); title('Trial-to-trial variation of the mean');
nexttile(tl2); hold on; grid on; box on;
for j = 1:nTr
    q1 = T1(T1.Trial == j & T1.PWM_pct > 0, :);
    plot(q1.PWM_pct, q1.Noise_SD, 'o-', 'Color', ct(j,:), 'DisplayName', sprintf('trial %d', j));
end
xlabel('PWM (%)'); ylabel('Noise SD (rad/s)'); title('Noise SD per trial'); legend('Location', 'best');
saveFig(f2, outDir, 'velocity_repeatability');

%% Figure 3: filter design
f3 = figure('Name', 'Velocity filter design', 'Color', 'w', 'Position', [90 90 1650 900]);
tl3 = tiledlayout(f3, 2, 3, 'TileSpacing', 'compact');
title(tl3, sprintf('Recommended: Butterworth order %d, fc = %g Hz (filter rise %.0f ms <= %.0f %% of motor rise %.0f ms)', ...
    ORDER, rec.fc_Hz, rec.Rise10_90_ms, RISE_FRAC*100, motorRise));

nexttile(tl3); hold on; grid on; box on;
fr = logspace(-1, log10(Fs/2), 500);
for fc = FC_LIST(ismember(FC_LIST, [2 5 10 20 50]) | FC_LIST == rec.fc_Hz)
    [b, a] = lpf_design(fc, ORDER, Ts);
    plot(fr, 20*log10(abs(freqz1(b, a, fr, Fs))), 'LineWidth', 1 + 1.5*(fc == rec.fc_Hz), ...
        'DisplayName', sprintf('f_c = %g Hz', fc));
end
for i = 1:numel(moving)
    xline(T2.Noise_peak_Hz(T2.PWM_pct == moving(i)), ':', sprintf('%g%%', moving(i)), 'HandleVisibility', 'off');
end
set(gca, 'XScale', 'log'); ylim([-60 5]); xlim([0.1 Fs/2]);
xlabel('Frequency (Hz)'); ylabel('Gain (dB)'); title(sprintf('Order %d responses (dotted = ripple per PWM)', ORDER));
legend('Location', 'southwest');

nexttile(tl3); hold on; grid on; box on;
for N = orders
    q1 = FC(FC.Order == N, :);
    plot(q1.fc_Hz, q1.Noise_SD_left, 'o-', 'DisplayName', sprintf('order %d', N));
end
yline(mean(T1.Noise_SD(T1.PWM_pct > 0)), 'k--', 'raw', 'HandleVisibility', 'off');
xline(rec.fc_Hz, 'r:', 'recommended', 'HandleVisibility', 'off');
set(gca, 'XScale', 'log'); xlabel('f_c (Hz)'); ylabel('Noise SD left (rad/s)');
title('Noise left after filtering (mean over moving trials)'); legend('Location', 'northwest');

nexttile(tl3); hold on; grid on; box on;
for N = orders
    q1 = FC(FC.Order == N, :);
    plot(q1.fc_Hz, q1.Rise10_90_ms, 'o-', 'DisplayName', sprintf('order %d', N));
end
yline(motorRise, 'k--', sprintf('motor rise %.0f ms', motorRise), 'HandleVisibility', 'off');
yline(RISE_FRAC*motorRise, 'r:', 'limit', 'HandleVisibility', 'off');
set(gca, 'XScale', 'log', 'YScale', 'log'); xlabel('f_c (Hz)'); ylabel('Filter rise 10-90 % (ms)');
title('Filter delay vs motor speed of response'); legend('Location', 'northeast');

nexttile(tl3, [1 2]); hold on; grid on; box on;
for i = 1:numel(moving)
    p = find(pairs(:, 1) == moving(i), 1);
    idx = find(win(p)); idx = idx(1:min(end, round(1*Fs)));
    plot(t(idx) - t(idx(1)), y(idx), 'Color', [c(i,:) 0.3], 'HandleVisibility', 'off');
    plot(t(idx) - t(idx(1)), yR(idx), 'Color', c(i,:), 'LineWidth', 1.5, 'DisplayName', sprintf('%g %%', moving(i)));
    if hasBlk
        plot(t(idx) - t(idx(1)), yb(idx), 'k:', 'HandleVisibility', 'off');
    end
end
xlabel('t (s), first 1 s of trial 1'); ylabel('Speed (rad/s)');
ttl = sprintf('Raw (light) vs filtered f_c = %g Hz (dark)', rec.fc_Hz);
if hasBlk, ttl = [ttl ', black dotted = Velocity LPF block']; end
title(ttl); legend('Location', 'eastoutside');

nexttile(tl3); hold on; grid on; box on;
if ~isempty(st)
    k = st(min(end, find(D(st + 5) == max(moving), 1)));
    if isempty(k), k = st(end); end
    r = max(1, k - round(0.05*Fs)):min(numel(y), k + round(0.4*Fs));
    plot((t(r) - t(k))*1000, y(r), 'Color', [0.6 0.6 0.6], 'DisplayName', 'raw');
    plot((t(r) - t(k))*1000, yR(r), 'r', 'LineWidth', 1.5, 'DisplayName', sprintf('f_c = %g Hz', rec.fc_Hz));
end
xlabel('Time from PWM step (ms)'); ylabel('Speed (rad/s)');
title(sprintf('Step response (motor \\tau = %.0f ms)', motorTau)); legend('Location', 'best');
saveFig(f3, outDir, 'velocity_filter_design');

%% Report
fid = fopen(fullfile(outDir, 'report.txt'), 'w');
pr = @(varargin) fprintf(fid, varargin{:});
pr('Encoder speed noise analysis\nRun: %s\nSample time %.4g s (Fs = %g Hz), %d trial(s) per PWM\n\n', runDir, Ts, Fs, nTr);
pr('Encoder quantization step: %.4f rad/s -> %.0f counts/rev (AMT103 2048 PPR x4 = 8192)\n', q, cpr);
pr('Motor step response (PWM >= 50 %%): tau63 = %.0f ms, rise 10-90 = %.0f ms\n\n', motorTau, motorRise);
pr('%s\n', formattedDisplayText(T2, 'SuppressMarkup', true));
pr('Filter candidates (order %d):\n%s\n', ORDER, formattedDisplayText(FC(FC.Order == ORDER, :), 'SuppressMarkup', true));
pr(['Note: most of the noise is a once-per-revolution speed ripple at the rotation frequency\n' ...
    '(see Noise_peak_Hz = Rot_freq_Hz). It is inside the motor bandwidth, so a low fc removes it\n' ...
    'but also slows the measured speed. The encoder quantization noise (broadband) is removed\n' ...
    'by any fc. For steady-state averages a lower fc (e.g. 5 Hz) is fine; for dynamics keep fc\n' ...
    'so the filter rise is <= %.0f %% of the motor rise.\n\n'], RISE_FRAC*100);
pr('RECOMMENDED: Butterworth order %d, fc = %g Hz, Ts = %g s\n', ORDER, rec.fc_Hz, Ts);
pr('  noise SD %.2f -> %.2f rad/s (-%.0f %%), filter rise %.0f ms\n', mean(T1.Noise_SD(T1.PWM_pct > 0)), ...
    rec.Noise_SD_left, rec.Noise_reduction_pct, rec.Rise10_90_ms);
pr('  b = %s\n  a = %s\n', mat2str(bR, 10), mat2str(aR, 10));
if hasBlk
    pr('\nVelocity LPF block output was logged (compare in velocity_filter_design.png).\n');
end
fclose(fid);
fprintf('%s', fileread(fullfile(outDir, 'report.txt')));

R = struct('runDir', runDir, 'outDir', outDir, 'trials', T1, 'perPWM', T2, 'steps', STP, ...
    'candidates', FC, 'fc', rec.fc_Hz, 'order', ORDER, 'b', bR, 'a', aR, 'quant_step', q, ...
    'counts_per_rev', cpr, 'motor_tau_ms', motorTau, 'motor_rise_ms', motorRise);
end

%% ---------- helpers ----------
function v = getOpt(s, n, d)
if isfield(s, n), v = s.(n); else, v = d; end
end

function [f, A] = ampSpectrum(x, Fs)
x = x(:) - mean(x); n = numel(x);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/n);
X = fft(x .* w) / sum(w);
h = 1:floor(n/2) + 1;
A = abs(X(h)); A(2:end) = 2*A(2:end);
f = (h - 1)' * Fs / n;
end

function [f, P] = welchPSD(x, Fs, L)
x = x(:) - mean(x); L = min(L, numel(x)); hop = floor(L/2);
w = 0.5 - 0.5*cos(2*pi*(0:L-1)'/L);
U = sum(w.^2);
P = zeros(floor(L/2) + 1, 1); k = 0;
for s = 1:hop:numel(x) - L + 1
    X = fft(x(s:s+L-1) .* w);
    P = P + abs(X(1:floor(L/2) + 1)).^2; k = k + 1;
end
P = P / (k * Fs * U); P(2:end-1) = 2*P(2:end-1);
f = (0:floor(L/2))' * Fs / L;
end

function [tS, fS, PS] = stft1(x, Fs, L, hop)
x = x(:); w = 0.5 - 0.5*cos(2*pi*(0:L-1)'/L);
s0 = 1:hop:numel(x) - L + 1;
PS = zeros(floor(L/2) + 1, numel(s0));
for k = 1:numel(s0)
    seg = x(s0(k):s0(k)+L-1); seg = seg - mean(seg);
    X = fft(seg .* w); PS(:, k) = abs(X(1:floor(L/2) + 1)).^2 / (Fs * sum(w.^2));
end
tS = (s0 + L/2 - 1) / Fs; fS = (0:floor(L/2))' * Fs / L;
end

function [lag, ac] = autocorr1(x, maxLag)
x = x(:) - mean(x); n = numel(x);
X = fft(x, 2^nextpow2(2*n));
r = real(ifft(abs(X).^2)); r = r(1:maxLag + 1) / r(1);
lag = (0:maxLag)'; ac = r;
end

function H = freqz1(b, a, f, Fs)
z = exp(1j*2*pi*f/Fs);
H = polyval(b, z) ./ polyval(a, z);
end

function saveFig(fig, d, n)
savefig(fig, fullfile(d, [n '.fig']));
exportgraphics(fig, fullfile(d, [n '.png']), 'Resolution', 150);
end
