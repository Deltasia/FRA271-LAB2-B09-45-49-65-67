function run_noload_auto
%RUN_NOLOAD_AUTO  Run the automatic no-load test of MotorXploer.slx without the GUI
%   (matlab -batch run_noload_auto) and wait for the auto-save.
%
%   NoLoad Sequencer: 7 rounds x 5 PWM frequencies (200/630/2000/6300/20000 Hz)
%   x duty 0:10:100 %, 2 s settle + 5 s record per point, 2 s rest per run -> ~46 min.
%   Auto Mode is set to 1 for this run only (the model file is not changed).
%   Result: noload_<time>/ (summary_all.csv, summary_mean_over_rounds.csv, plots, raw_out.mat)
%   Log: run_noload_auto.log
%   Board must be on USB + 24 V, motor unloaded, and no other MATLAB running the model.

here = fileparts(mfilename('fullpath'));
cd(here);
logFile = fullfile(here, 'run_noload_auto.log');
if isfile(logFile), delete(logFile); end
diary(logFile); diary on;
fprintf('=== No-load automatic test  %s ===\n', string(datetime('now')));

mdl = 'MotorXploer';
load_system(fullfile(here, [mdl '.slx']));
set_param([mdl '/Auto Mode'], 'Value', '1');          % no-load sequencer drives PWM + frequency
s = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/NoLoad Sequencer']).Script;
L = strsplit(s, newline);
fprintf('%s\n', strjoin(L(startsWith(strtrim(L), {'FREQS', 'DUTIES', 'NR', 'SETTLE', 'REC', 'REST'})), newline));
fprintf('Auto Mode = %s, PWM Test Mode = %s (ignored while Auto Mode = 1)\n', ...
    get_param([mdl '/Auto Mode'], 'Value'), get_param([mdl '/PWM Test Mode'], 'Value'));

before = dir(fullfile(here, 'noload_*'));
evalin('base', 'clear out');
t0 = tic;
fprintf('Starting simulation %s (about 46 min)...\n', string(datetime('now')));
% CaptureErrors: if the serial link fails mid-run, keep the data logged up to that point
out = sim(mdl, 'CaptureErrors', 'on');
assignin('base', 'out', out);
if ~isempty(out.ErrorMessage)
    fprintf(2, 'Simulation STOPPED BY ERROR at %s: %s\n', string(datetime('now')), out.ErrorMessage);
    fprintf(2, 'Partial data (up to sim time %.1f s) will still be saved.\n', out.tout(end));
end
fprintf('Simulation finished %s after %.1f min (sim time %.1f s)\n', string(datetime('now')), toc(t0)/60, out.tout(end));

% wait for noload_autosave (timer) -> analyze_noload
found = '';
t1 = tic;
while toc(t1) < 600
    pause(2);
    after = dir(fullfile(here, 'noload_*'));
    nw = setdiff({after.name}, {before.name});
    if ~isempty(nw)
        d = fullfile(here, nw{end});
        if isfile(fullfile(d, 'noload_plots.png')) || ~isempty(dir(fullfile(here, 'noload_raw_*.mat')))
            found = d; break;
        end
    end
end
if isempty(found)
    fprintf(2, 'No finished noload_* folder after waiting.\n');
else
    fprintf('\nRESULT FOLDER: %s\n', found);
end
close_system(mdl, 0);
fprintf('=== done %s ===\n', string(datetime('now')));
diary off;
end
