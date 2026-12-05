function [D, M, P] = stepper_run_single(cfg, spec, saveFile)
%STEPPER_RUN_SINGLE  Run ONE condition on the model and return logged data + metrics.
%   D : struct of logged signals (fields = stepper_log_columns)
%   M : struct of run metrics (stepper_process_run)
%   P : parameters used
%   If saveFile is given, the case is saved as <saveFile>.mat AND <saveFile>.xlsx
%   and pushed to the base workspace (StepperData.<case name>, stepperLast).

P = stepper_make_params(cfg, spec);
mdl = cfg.model;
if ~bdIsLoaded(mdl)
    load_system(fullfile(cfg.dir_auto, [mdl '.slx']));
end

simIn = Simulink.SimulationInput(mdl);
simIn = simIn.setVariable('P', P, 'Workspace', mdl);
simIn = simIn.setModelParameter('StopTime', num2str(P.t_end));

maxTry = 3;                       % retry if the log came back empty / too short
for attempt = 1:maxTry
    tWall = tic;
    out = sim(simIn);
    wall = toc(tWall);
    if ~isempty(out.ErrorMessage)
        error('Simulation failed: %s', out.ErrorMessage);
    end
    D = stepper_log_to_struct(out.logStep);
    M = stepper_process_run(D, P);
    if M.valid, break; end
    warning('Run %s mode %d value %g rep %d: only %d samples logged (attempt %d/%d).', ...
        spec.exp, spec.modeIdx, spec.value, spec.rep, M.nSamples, attempt, maxTry);
    pause(1);
end
M.attempts = attempt;
M.wallTime = wall;
M.simTime  = P.t_end;
M.paceRatio = wall/P.t_end;   % ~1.0 on hardware (real-time). Far from 1 -> check timing.

if nargin >= 3 && ~isempty(saveFile)
    folder = fileparts(saveFile);
    if ~exist(folder, 'dir'), mkdir(folder); end
    save(saveFile, 'D', 'M', 'P', 'spec');
    [~, base] = fileparts(saveFile);
    caseName = sprintf('%s_%s_%s', spec.exp, cfg.modes.tag{spec.modeIdx}, base);
    stepper_export_case(D, M, P, caseName, strrep(saveFile, '.mat', '.xlsx'));
end
end
