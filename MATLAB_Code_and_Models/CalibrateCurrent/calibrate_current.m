%% calibrate_current.m
% WCS1700 current sensor calibration: ADC (Current PA1) vs real current
%
% Each calibratecurrent<I>A.mat file has a 'data' Dataset (logsout) with
% 'Current (PA1)'. Each recording has an off part (0 A) and an on part (I A).
% The on part is found automatically and averaged. The off parts of all
% files are pooled as the 0 A point.
%
% Output: calibration_plot.png/.fig + calibration_points.csv in this folder
% and the fitted line  I = a*ADC + b  (and ADC = m*I + c).

here  = fileparts(mfilename('fullpath'));
files = dir(fullfile(here, 'calibratecurrent*A.mat'));
EDGE  = 0.3;     % s, skip this much around each on/off edge
WIN   = 200;     % samples for the moving mean used to find the steps

I_set = []; ADC_mean = []; ADC_std = []; N = [];
off_all = [];
for k = 1:numel(files)
    tok = regexp(files(k).name, 'calibratecurrent([\d.]+)A\.mat', 'tokens', 'once');
    if isempty(tok), continue; end
    s  = load(fullfile(here, files(k).name));
    ts = s.data.getElement('Current (PA1)').Values;
    t  = ts.Time;
    x  = double(squeeze(ts.Data));

    % split into off / on with a threshold halfway between the two levels
    xm   = movmean(x, WIN);
    lo   = prctile(xm, 5);  hi = prctile(xm, 95);
    on   = xm > (lo + hi)/2;
    % drop samples close to a step edge (transition)
    edges = t([false; diff(on) ~= 0]);
    nearEdge = false(size(t));
    for e = edges'
        nearEdge = nearEdge | abs(t - e) < EDGE;
    end
    xon  = x(on  & ~nearEdge);
    xoff = x(~on & ~nearEdge);

    I_set(end+1,1)    = str2double(tok{1});  %#ok<SAGROW>
    ADC_mean(end+1,1) = mean(xon);           %#ok<SAGROW>
    ADC_std(end+1,1)  = std(xon);            %#ok<SAGROW>
    N(end+1,1)        = numel(xon);          %#ok<SAGROW>
    off_all = [off_all; xoff];               %#ok<AGROW>
end

% 0 A point = all off samples pooled
I_set    = [0; I_set];
ADC_mean = [mean(off_all); ADC_mean];
ADC_std  = [std(off_all);  ADC_std];
N        = [numel(off_all); N];

T = sortrows(table(I_set, ADC_mean, ADC_std, N, ...
    'VariableNames', {'Current_A','ADC_mean','ADC_std','N'}), 'Current_A');
disp(T);
writetable(T, fullfile(here, 'calibration_points.csv'));

%% Linear fits
p  = polyfit(T.ADC_mean, T.Current_A, 1);   % I   = a*ADC + b   (use this in the model)
q  = polyfit(T.Current_A, T.ADC_mean, 1);   % ADC = m*I + c
Ifit = polyval(p, T.ADC_mean);
R2   = 1 - sum((T.Current_A - Ifit).^2) / sum((T.Current_A - mean(T.Current_A)).^2);
RMSE = sqrt(mean((T.Current_A - Ifit).^2));

fprintf('\nI [A] = %.6f * ADC %+.4f\n', p(1), p(2));
fprintf('ADC   = %.4f * I %+.4f   (%.2f counts per A, zero = %.1f counts)\n', q(1), q(2), q(1), q(2));
fprintf('R^2 = %.6f, RMSE = %.4f A\n', R2, RMSE);

%% Plot
fig = figure('Name', 'Current sensor calibration', 'Color', 'w', 'Position', [100 100 1100 450]);
tiledlayout(1, 2, 'TileSpacing', 'compact');

nexttile; hold on; grid on; box on;
xx = linspace(min(T.ADC_mean) - 10, max(T.ADC_mean) + 10, 100);
plot(xx, polyval(p, xx), '-', 'LineWidth', 1.5, 'DisplayName', 'Linear fit');
errorbar(T.ADC_mean, T.Current_A, [], [], T.ADC_std, T.ADC_std, 'o', ...
    'MarkerFaceColor', 'auto', 'LineWidth', 1.2, 'DisplayName', 'Measured (mean \pm SD)');
xlabel('ADC (raw)'); ylabel('Current (A)');
title('Current vs ADC');
legend('Location', 'northwest');
text(0.97, 0.06, sprintf('I = %.5f\\cdotADC %+.3f\nR^2 = %.5f', p(1), p(2), R2), ...
    'Units', 'normalized', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', ...
    'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7], 'FontSize', 11);

nexttile; hold on; grid on; box on;
stem(T.ADC_mean, (T.Current_A - Ifit) * 1000, 'filled');
yline(0, 'k-');
xlabel('ADC (raw)'); ylabel('Residual (mA)');
title(sprintf('Residuals (RMSE = %.1f mA)', RMSE * 1000));

savefig(fig, fullfile(here, 'calibration_plot.fig'));
exportgraphics(fig, fullfile(here, 'calibration_plot.png'), 'Resolution', 200);
fprintf('Saved calibration_plot.png / .fig and calibration_points.csv in %s\n', here);
