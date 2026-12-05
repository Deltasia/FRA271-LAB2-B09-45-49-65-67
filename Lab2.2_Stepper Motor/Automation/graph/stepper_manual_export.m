function stepper_manual_export(mdl)
%STEPPER_MANUAL_EXPORT  Called by the model StopFcn after pressing Run in Simulink.
%   Exports the single case that was just run (parameters = Model Workspace P)
%   to the Workspace (StepperData / stepperLast) and to
%   Automation/Data/manual/<time>_<mode>_<f or a>.xlsx (+ .mat).
%   Skipped while run_stepper_experiments is running (it exports by itself).

if isappdata(0, 'stepperAutoRunning') && getappdata(0, 'stepperAutoRunning')
    return
end
try
    L = [];
    if evalin('base', 'exist(''logStep'',''var'')')
        L = evalin('base', 'logStep');
    elseif evalin('base', 'exist(''out'',''var'')')
        o = evalin('base', 'out');
        L = o.get('logStep');
    end
    if isempty(L)
        warning('stepper_manual_export: logStep not found in workspace, nothing exported.');
        return
    end
    P = getVariable(get_param(mdl, 'ModelWorkspace'), 'P');
    D = stepper_log_to_struct(L);
    if D.t(end) < P.t_home + P.t_run      % stopped early -> raw data only
        M = [];
    else
        M = stepper_process_run(D, P);
    end

    cfg = stepper_lab_config('hardware');
    mi  = find(cfg.modes.mu == P.mu, 1);
    if P.expType == 2, v = sprintf('a%g', P.accel); else, v = sprintf('f%g', P.f_max); end
    name = sprintf('%s_%s_%s', datestr(now, 'yyyymmdd_HHMMSS'), cfg.modes.tag{mi}, v); %#ok<TNOW1,DATST>
    folder = fullfile(cfg.dataRoot, 'manual');
    if ~exist(folder, 'dir'), mkdir(folder); end
    save(fullfile(folder, [name '.mat']), 'D', 'M', 'P');
    stepper_export_case(D, M, P, ['Manual_' name], fullfile(folder, [name '.xlsx']));
    fprintf('Exported this run -> Workspace StepperData.Manual_%s and %s.xlsx\n', name, fullfile(folder, name));
catch ME
    warning('stepper_manual_export failed: %s', ME.message);
end
end
