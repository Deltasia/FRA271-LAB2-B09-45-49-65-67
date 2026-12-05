%% recheck_current.m
% Check the current calibration with the new test files calibratecurrent<I>A-test.mat.
% Uses the logged 'Current (A)' signal from the "ADC to Current" block in MotorXploer.slx
% (I = 0.031405*ADC - 66.0045) and compares it with the real (set) current.
%
% Output: recheck_plot.png/.fig + recheck_points.csv in this folder

here  = fileparts(mfilename('fullpath'));
files = dir(fullfile(here, 'calibratecurrent*A-test.mat'));
EDGE  = 0.3;     % s, skip this much around each on/off edge
WIN   = 200;     % samples for the moving mean used to find the steps
A = 0.031405; B = -66.0045;   % same as in the block

I_set = []; I_mean = []; I_std = []; N = []; maxBlockErr = 0;
off_all = [];
traces = {};
for k = 1:numel(files)
    tok = regexp(files(k).name, 'calibratecurrent([\d.]+)A-test\.mat', 'tokens', 'once');
    if isempty(tok), continue; end
    s   = load(fullfile(here, files(k).name));
    ts  = s.data.getElement('Current (A)').Values;
    raw = s.data.getElement('Current (PA1)').Values;
    t = ts.Time;
    y = double(squeeze(ts.Data));
    x = double(squeeze(raw.Data));

    % drop samples before the board sends data (ADC = 0 -> I = -66 A)
    ok = x > 0;
    % check the block output against the formula
    if numel(x) == numel(y)
        maxBlockErr = max(maxBlockErr, max(abs(y(ok) - (A*x(ok) + B))));
    end
    t = t(ok); y = y(ok);

    % split into off / on
    ym  = movmean(y, WIN);
    lo  = prctile(ym, 5);  hi = prctile(ym, 95);
    on  = ym > (lo + hi)/2;
    edges = t([false; diff(on) ~= 0]);
    nearEdge = t < t(1) + EDGE;
    for e = edges'
        nearEdge = nearEdge | abs(t - e) < EDGE;
    end
    yon  = y(on  & ~nearEdge);
    yoff = y(~on & ~nearEdge);

    I_set(end+1,1)  = str2double(tok{1});  %#ok<SAGROW>
    I_mean(end+1,1) = mean(yon);           %#ok<SAGROW>
    I_std(end+1,1)  = std(yon);            %#ok<SAGROW>
    N(end+1,1)      = numel(yon);          %#ok<SAGROW>
    off_all = [off_all; yoff];             %#ok<AGROW>
    traces{end+1} = {t, y, str2double(tok{1})}; %#ok<SAGROW>
end

% 0 A point = all off samples pooled
I_set  = [0; I_set];
I_mean = [mean(off_all); I_mean];
I_std  = [std(off_all);  I_std];
N      = [numel(off_all); N];

T = table(I_set, I_mean, I_std, N, 'VariableNames', {'Current_set_A','Current_meas_A','Current_std_A','N'});
T.Error_A   = T.Current_meas_A - T.Current_set_A;
T.Error_pct = 100 * T.Error_A ./ T.Current_set_A;
T.Error_pct(T.Current_set_A == 0) = NaN;
T = sortrows(T, 'Current_set_A');
disp(T);
writetable(T, fullfile(here, 'recheck_points.csv'));

RMSE   = sqrt(mean(T.Error_A.^2));
maxErr = max(abs(T.Error_A));
pf     = polyfit(T.Current_set_A, T.Current_meas_A, 1);
fprintf('\nRMSE = %.1f mA, max |error| = %.1f mA\n', RMSE*1000, maxErr*1000);
fprintf('Measured = %.4f * Set %+.4f  (ideal: 1 * Set + 0)\n', pf(1), pf(2));
fprintf('Block output vs formula: max difference = %.2g A\n', maxBlockErr);

%% Plot
fig = figure('Name', 'Current calibration recheck', 'Color', 'w', 'Position', [100 100 1400 450]);
tiledlayout(1, 3, 'TileSpacing', 'compact');

% 1) measured vs set
nexttile; hold on; grid on; box on; axis equal;
lim = [-0.3 max(T.Current_set_A) + 0.5];
plot(lim, lim, 'k--', 'DisplayName', 'Ideal (y = x)');
errorbar(T.Current_set_A, T.Current_meas_A, T.Current_std_A, 'o', ...
    'MarkerFaceColor', 'auto', 'LineWidth', 1.2, 'DisplayName', 'Measured (mean \pm SD)');
xlim(lim); ylim(lim);
xlabel('Real current (A)'); ylabel('Measured current from block (A)');
title('Measured vs real current');
legend('Location', 'northwest');
text(0.97, 0.06, sprintf('Measured = %.4f\\cdotReal %+.4f\nRMSE = %.1f mA', pf(1), pf(2), RMSE*1000), ...
    'Units', 'normalized', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', ...
    'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7], 'FontSize', 10);

% 2) error
nexttile; hold on; grid on; box on;
bar(categorical(compose('%.1f A', T.Current_set_A), compose('%.1f A', T.Current_set_A)), T.Error_A*1000);
yline(0, 'k-');
for i = 1:height(T)
    if ~isnan(T.Error_pct(i))
        text(i, T.Error_A(i)*1000, sprintf('%+.1f%%', T.Error_pct(i)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', ifelse(T.Error_A(i) >= 0, 'bottom', 'top'));
    end
end
xlabel('Real current'); ylabel('Error (mA)');
title(sprintf('Error (max |error| = %.1f mA)', maxErr*1000));

% 3) time traces
nexttile; hold on; grid on; box on;
for i = 1:numel(traces)
    tr = traces{i};
    plot(tr{1}, movmean(tr{2}, 50), 'DisplayName', sprintf('%.1f A', tr{3}));
    yline(tr{3}, ':', 'HandleVisibility', 'off');
end
xlabel('Time (s)'); ylabel('Current (A)');
title('Current (A) signal (moving mean 50)');
legend('Location', 'eastoutside');

savefig(fig, fullfile(here, 'recheck_plot.fig'));
exportgraphics(fig, fullfile(here, 'recheck_plot.png'), 'Resolution', 200);
fprintf('Saved recheck_plot.png / .fig and recheck_points.csv in %s\n', here);

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
