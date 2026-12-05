function noload_autosave(mdl)
%NOLOAD_AUTOSAVE  Called from the model's StopFcn (MotorXploer.slx).
%   When Auto Mode = 1, it waits until the simulation has fully stopped and
%   'out' is in the base workspace, then runs analyze_noload to save the data.
%   If the analysis fails, it still saves the raw 'out' so nothing is lost.

if nargin < 1, mdl = bdroot; end
try
    auto = str2double(get_param([mdl '/Auto Mode'], 'Value'));
catch
    auto = 0;
end
if ~(auto > 0.5)
    return;   % manual mode: do nothing
end

% 'out' is written to the workspace only after StopFcn finishes,
% so run the save a moment later from a timer.
t = timer('StartDelay', 1.5, 'ExecutionMode', 'singleShot', ...
          'Name', 'noload_autosave', 'TimerFcn', @(tt, ~) doSave(tt, mdl));
start(t);
end

function doSave(tt, mdl)
stop(tt); delete(tt);

% Wait (max 60 s) until the sim is stopped and 'out' exists
t0 = tic;
while toc(t0) < 60
    if strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && ...
       evalin('base', 'exist(''out'',''var'')') == 1
        break;
    end
    pause(0.5);
end

fprintf('\n[auto-save] Simulation stopped. Saving no-load data...\n');
% Where to save: MotorXploer.slx -> project folder (as before);
% MotorXploer_NoLoadNeg.slx -> NoLoad_Neg/ (separate folder for that test set)
here = fileparts(mfilename('fullpath'));
switch mdl
    case 'MotorXploer_NoLoadNeg', parent = fullfile(here, 'NoLoad_Neg');
    otherwise,                    parent = here;
end
if ~isfolder(parent), mkdir(parent); end
assignin('base', 'noload_parent', parent);
try
    evalin('base', 'analyze_noload');
    fprintf('[auto-save] Done.\n');
catch e
    % Analysis failed (e.g. stopped before the first recording window):
    % still save the raw output so nothing is lost
    fprintf(2, '[auto-save] analyze_noload failed: %s\n', e.message);
    try
        out = evalin('base', 'out'); %#ok<NASGU>
        fn = fullfile(parent, "noload_raw_"+ string(datetime('now','Format','yyyyMMdd_HHmmss')) + ".mat");
        save(fn, 'out', '-v7.3');
        fprintf('[auto-save] Raw data saved to %s\n', fn);
    catch e2
        fprintf(2, '[auto-save] Could not save raw data: %s\n', e2.message);
    end
end
end
