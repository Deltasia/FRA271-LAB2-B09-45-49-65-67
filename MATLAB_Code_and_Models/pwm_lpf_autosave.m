function pwm_lpf_autosave(mdl)
%PWM_LPF_AUTOSAVE  Called from the model's StopFcn (MotorXploer.slx).
%   When PWM Test Mode = 1 and Auto Mode = 0, it waits until the simulation has
%   fully stopped and 'out' is in the base workspace, then saves the data with
%   analyze_pwm_lpf into PWMlowpass/run_<time>/ next to the model.
%   If the analysis fails, the raw 'out' is still saved there.

if nargin < 1, mdl = bdroot; end
try
    en   = str2double(get_param([mdl '/PWM Test Mode'], 'Value'));
    auto = str2double(get_param([mdl '/Auto Mode'], 'Value'));
catch
    return;   % model has no PWM test block
end
if ~(en > 0.5) || auto > 0.5
    return;   % test not active
end

mdlDir = fileparts(get_param(mdl, 'FileName'));
if isempty(mdlDir), mdlDir = pwd; end

% 'out' is written to the workspace only after StopFcn finishes -> save from a timer
t = timer('StartDelay', 1.5, 'ExecutionMode', 'singleShot', ...
          'Name', 'pwm_lpf_autosave', 'TimerFcn', @(tt, ~) doSave(tt, mdl, mdlDir));
start(t);
end

function doSave(tt, mdl, mdlDir)
stop(tt); delete(tt);
t0 = tic;
while toc(t0) < 60
    if strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && ...
       evalin('base', 'exist(''out'',''var'')') == 1
        break;
    end
    pause(0.5);
end

fprintf('\n[PWM test auto-save] Simulation stopped. Saving data...\n');
try
    out = evalin('base', 'out');
    outDir = analyze_pwm_lpf(out, mdlDir);
    fprintf('[PWM test auto-save] Done: %s\n', outDir);
    try
        analyze_velocity_noise(outDir);   % speed noise FFT/PSD/repeatability + LPF design
        fprintf('[PWM test auto-save] Speed noise analysis: %s\n', fullfile(outDir, 'velocity_noise'));
    catch e3
        fprintf(2, '[PWM test auto-save] analyze_velocity_noise failed: %s\n', e3.message);
    end
catch e
    fprintf(2, '[PWM test auto-save] analyze_pwm_lpf failed: %s\n', e.message);
    try
        out = evalin('base', 'out'); %#ok<NASGU>
        d = fullfile(mdlDir, 'PWMlowpass');
        if ~isfolder(d), mkdir(d); end
        fn = fullfile(d, "raw_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat");
        save(fn, 'out', '-v7.3');
        fprintf('[PWM test auto-save] Raw data saved to %s\n', fn);
    catch e2
        fprintf(2, '[PWM test auto-save] Could not save raw data: %s\n', e2.message);
    end
end
end
