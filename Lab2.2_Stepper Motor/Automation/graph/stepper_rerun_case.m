function stepper_rerun_case(outDir, expName, modeIdx, value, rep)
%STEPPER_RERUN_CASE  Re-run ONE case of a finished series on the board and update its results.
%   stepper_rerun_case('Data/20261120_232928_hardware', 'A', 1, 100, 2)
%       expName : 'A' | 'B'      modeIdx : 1=Full 2=Half 3=1/4 4=1/8 5=1/16 6=1/32
%       value   : frequency [Hz] (A) or acceleration [Hz/s] (B)     rep : repeat number
%   Uses the same calibration (encSign, tauMeas) as the series, overwrites that case's
%   .mat/.xlsx, replaces its row in summary.mat and re-creates the summary + figures.

L = load(fullfile(outDir, 'summary.mat'));
T = L.T;  cfg = L.cfg;
addpath(cfg.dir_auto, fullfile(cfg.dir_auto, 'mlfb'));
load_system(fullfile(cfg.dir_auto, [cfg.model '.slx']));

spec = struct('exp', expName, 'modeIdx', modeIdx, 'value', value, 'rep', rep);
if strcmp(expName, 'A')
    file = fullfile(outDir, 'ExpA', cfg.modes.tag{modeIdx}, sprintf('f%d_r%d.mat', value, rep));
else
    file = fullfile(outDir, 'ExpB', cfg.modes.tag{modeIdx}, sprintf('a%d_r%d.mat', value, rep));
end

setappdata(0, 'stepperAutoRunning', true);
c = onCleanup(@() setappdata(0, 'stepperAutoRunning', false));
[~, M] = stepper_run_single(cfg, spec, file);
fprintf('Re-run %s %s %g r%d -> w=%.3f/%.3f rad/s, loss=%g, valid=%d\n', expName, ...
    cfg.modes.name{modeIdx}, value, rep, M.w_act_mean, M.w_cmd_th, M.lossSteps, M.valid);

row = [struct2table(spec, 'AsArray', true), struct2table(M, 'AsArray', true), ...
       table(string(file), 'VariableNames', {'file'})];
row.modeName = string(cfg.modes.name{modeIdx});
idx = strcmp(T.exp, expName) & T.modeIdx == modeIdx & T.value == value & T.rep == rep;
T(idx, :) = [];
% align columns (old rows may lack new fields such as valid / nSamples / attempts)
for v = setdiff(row.Properties.VariableNames, T.Properties.VariableNames)
    if ismember(v{1}, {'valid'}), T.(v{1}) = true(height(T),1); else, T.(v{1}) = nan(height(T),1); end
end
for v = setdiff(T.Properties.VariableNames, row.Properties.VariableNames)
    row.(v{1}) = NaN;
end
row = row(:, T.Properties.VariableNames);
for v = T.Properties.VariableNames                 % same column types
    if iscell(T.(v{1})) && ~iscell(row.(v{1})), row.(v{1}) = {row.(v{1})}; end
end
T = [T; row];
save(fullfile(outDir, 'summary.mat'), 'T', 'cfg');
writetable(T, fullfile(outDir, 'summary.csv'));
writetable(T, fullfile(outDir, 'summary.xlsx'), 'Sheet', 'AllRuns', 'WriteMode', 'overwritesheet');
assignin('base', 'StepperSummary', T);
stepper_analyze_results(outDir);
end
