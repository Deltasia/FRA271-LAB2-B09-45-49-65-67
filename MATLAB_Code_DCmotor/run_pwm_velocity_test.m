%% run_pwm_velocity_test.m
% Runs the PWM test of MotorXploer.slx without the GUI (e.g. matlab -batch run_pwm_velocity_test)
% and waits until the auto-save + speed noise analysis are finished.
%   PWM 0/25/50/75/100 %, 3 trials each (10 s rest, 2 s settle, 5 s record), ~257 s
% Board must be on USB + 24 V, motor unloaded. Log: run_pwm_velocity_test.log

here = fileparts(mfilename('fullpath'));
cd(here);
logFile = fullfile(here, 'run_pwm_velocity_test.log');
if isfile(logFile), delete(logFile); end
diary(logFile); diary on;
fprintf('=== PWM velocity test  %s ===\n', string(datetime('now')));

mdl = 'MotorXploer';
load_system(fullfile(here, [mdl '.slx']));
fprintf('Host Serial port: %s | Auto Mode = %s | PWM Test Mode = %s\n', ...
    get_param([mdl '/Host Serial Rx1'], 'port'), ...
    get_param([mdl '/Auto Mode'], 'Value'), get_param([mdl '/PWM Test Mode'], 'Value'));
s = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/PWM LPF Test']).Script;
fprintf('%s | %s | %s\n', regexp(s, 'NTRIAL     = [0-9]+', 'match', 'once'), ...
    regexp(s, 'REST       = [0-9]+', 'match', 'once'), regexp(s, 'REST_TRIAL = [0-9]+', 'match', 'once'));
if ~strcmp(get_param([mdl '/Auto Mode'], 'Value'), '0') || ~strcmp(get_param([mdl '/PWM Test Mode'], 'Value'), '1')
    error('Set Auto Mode = 0 and PWM Test Mode = 1 first.');
end

before = dir(fullfile(here, 'PWMlowpass', 'run_*'));
evalin('base', 'clear out');
t0 = tic;
fprintf('Starting simulation (about 257 s)...\n');
out = sim(mdl);                                        %#ok<NASGU>  StopFcn starts the auto-save
assignin('base', 'out', out);
fprintf('Simulation finished after %.1f s (sim time %.1f s)\n', toc(t0), out.tout(end));

% wait for pwm_lpf_autosave (timer) -> analyze_pwm_lpf -> analyze_velocity_noise
found = '';
t1 = tic;
while toc(t1) < 300
    pause(1);
    after = dir(fullfile(here, 'PWMlowpass', 'run_*'));
    nw = setdiff({after.name}, {before.name});
    if ~isempty(nw) && isfile(fullfile(here, 'PWMlowpass', nw{end}, 'velocity_noise', 'report.txt'))
        found = fullfile(here, 'PWMlowpass', nw{end});
        break;
    end
end
if isempty(found)
    fprintf(2, 'No finished result folder after waiting. Check PWMlowpass/.\n');
else
    fprintf('\nRESULT FOLDER: %s\n', found);
end
close_system(mdl, 0);
fprintf('=== done %s ===\n', string(datetime('now')));
diary off;
