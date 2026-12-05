function build_pwm_lpf_test(mdlFile, doSave)
%BUILD_PWM_LPF_TEST  Add an automatic PWM-only test (MATLAB Function block) to MotorXploer.slx
%
%   PWM 0, 25, 50, 75, 100 %  (frequency stays at the "Motor Frequency" constant)
%   each PWM, each of 3 trials: rest 10 s (PWM = 0) -> settle 2 s -> record 5 s
%   (every trial starts from standstill = independent repeat), then the sim stops by itself (~257 s) and the data are saved automatically to
%   PWMlowpass/run_<time>/ : one CSV + MAT file per PWM per trial, summary.csv, plots.
%   All timing settings are at the top of the "PWM LPF Test" block code.
%
%   Blocks added:
%     "PWM Test Mode" constant  1 = this test drives PWM, 0 = off
%     "PWM LPF Test"  MATLAB Function (t, en, auto) -> pwm, duty, trial, rec, done
%     "Sw PWM Test"   Switch: test PWM or the "PWM Range" constant -> "Sw PWM" input 3
%     "PWM Test Stop", "PWM Test Mux", "PWM Test Status"
%   Priority: Auto Mode = 1 (no-load sequencer) wins; this test only runs when Auto Mode = 0.
%   This script sets Auto Mode = 0 and PWM Test Mode = 1.
%
%   build_pwm_lpf_test            % open model (keeps unsaved edits) or load it, then save
%   build_pwm_lpf_test(f, false)  % do not save
%   Safe to run again.

if nargin < 1 || isempty(mdlFile)
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'MotorXploer.slx');
end
if nargin < 2, doSave = true; end
[~, mdl] = fileparts(mdlFile);
if ~bdIsLoaded(mdl), load_system(mdlFile); end
b = @(n) [mdl '/' n];

%% Remove an older copy
old = {'PWM Test Mode', 'PWM LPF Test', 'Sw PWM Test', 'PWM Test Stop', 'PWM Test Mux', 'PWM Test Status'};
for k = 1:numel(old)
    if getSimulinkBlockHandle(b(old{k})) > 0
        lh = get_param(b(old{k}), 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(b(old{k}));
    end
end
% "PWM Range" straight into "Sw PWM" input 3 before we start
ph = get_param(b('Sw PWM'), 'PortHandles');
ln = get_param(ph.Inport(3), 'Line');
if ln > 0, delete_line(ln); end
add_line(mdl, 'PWM Range/1', 'Sw PWM/3', 'autorouting', 'smart');

%% Add blocks
add_block('simulink/Sources/Constant', b('PWM Test Mode'), ...
    'Value', '1', 'OutDataTypeStr', 'single', 'Position', [-420 1360 -340 1390]);
add_block('simulink/User-Defined Functions/MATLAB Function', b('PWM LPF Test'), ...
    'Position', [-280 1300 -60 1480]);
add_block('simulink/Signal Routing/Switch', b('Sw PWM Test'), ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'Position', [330 585 360 645]);
add_block('simulink/Sinks/Stop Simulation', b('PWM Test Stop'), 'Position', [-510 1450 -480 1480]);
add_block('simulink/Signal Routing/Mux', b('PWM Test Mux'), 'Inputs', '3', 'Position', [40 1310 45 1390]);
add_block('simulink/Sinks/Display', b('PWM Test Status'), 'Position', [90 1320 240 1380]);

%% MATLAB Function code
code = strjoin({
'function [pwm, duty, trial, rec, done] = pwm_lpf_seq(t, en, auto)'
'% Automatic PWM-only test (frequency = "Motor Frequency" constant)'
'%   for each PWM value: rest REST s (PWM = 0) -> settle SETTLE s -> record REC s x NTRIAL'
'%   rec = 1 while recording. The data are saved by pwm_lpf_autosave when the sim stops.'
'%   ---- edit the settings here ----'
'DUTIES     = [0 25 50 75 100];  % percent (5 values, 0-100 %)'
'NTRIAL     = 3;                 % recordings (trials) per PWM value, for repeatability'
'REC        = 5;                 % s, one recording'
'REST       = 10;                % s, PWM = 0 before every new PWM value'
'SETTLE     = 2;                 % s, wait after the PWM changes, before recording'
'REST_TRIAL = 10;                % s, PWM = 0 before every trial too (independent repeats; 0 = back to back)'
'TAIL       = 2;                 % s, PWM = 0 at the end, then the sim stops'
'FULL       = 65535;             % PWM Range value for 100 %'
'% ---------------------------------'
'pwm = single(0); duty = single(0); trial = single(0); rec = single(0);'
'done = false;                   % boolean for Stop Simulation'
''
'if en < 0.5 || auto > 0.5'
'    return;                     % test off, or the no-load sequencer has priority'
'end'
''
't0 = 0;'
'for i = 1:numel(DUTIES)'
'    for j = 1:NTRIAL'
'        if j == 1'
'            off = REST;       st = SETTLE;'
'        else'
'            off = REST_TRIAL; st = SETTLE * (REST_TRIAL > 0);'
'        end'
'        tEnd = t0 + off + st + REC;'
'        if t < tEnd'
'            duty  = single(DUTIES(i));'
'            trial = single(j);'
'            if t >= t0 + off'
'                pwm = single(round(DUTIES(i) / 100 * FULL));'
'                if t >= t0 + off + st'
'                    rec = single(1);'
'                end'
'            end'
'            return;'
'        end'
'        t0 = tEnd;'
'    end'
'end'
'if t >= t0 + TAIL'
'    done = true;                % finished -> stop the sim'
'end'
}, newline);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('PWM LPF Test'));
ch.Script = code;

%% Wiring
L = @(a, c) add_line(mdl, a, c, 'autorouting', 'smart');
delete_line(mdl, 'PWM Range/1', 'Sw PWM/3');

L('Seq Clock/1',     'PWM LPF Test/1');
L('PWM Test Mode/1', 'PWM LPF Test/2');
L('Auto Mode/1',     'PWM LPF Test/3');

L('PWM LPF Test/1',  'Sw PWM Test/1');
L('PWM Test Mode/1', 'Sw PWM Test/2');
L('PWM Range/1',     'Sw PWM Test/3');
L('Sw PWM Test/1',   'Sw PWM/3');

h2 = L('PWM LPF Test/2', 'PWM Test Mux/1');
h3 = L('PWM LPF Test/3', 'PWM Test Mux/2');
h4 = L('PWM LPF Test/4', 'PWM Test Mux/3');
L('PWM Test Mux/1', 'PWM Test Status/1');
L('PWM LPF Test/5', 'PWM Test Stop/1');

set_param(h2, 'Name', 'pt_duty');
set_param(h3, 'Name', 'pt_trial');
set_param(h4, 'Name', 'pt_rec');
fp = get_param(b('PWM LPF Test'), 'PortHandles');
for k = 2:4
    set_param(fp.Outport(k), 'DataLogging', 'on');
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');

%% Auto-save on stop (keeps the no-load auto-save too)
sf = strtrim(get_param(mdl, 'StopFcn'));
if ~contains(sf, 'pwm_lpf_autosave')
    if ~isempty(sf) && ~endsWith(sf, ';'), sf = [sf ';']; end
    set_param(mdl, 'StopFcn', strtrim([sf ' pwm_lpf_autosave(bdroot);']));
end

%% Modes: this test on, no-load sequencer off
set_param(b('Auto Mode'), 'Value', '0');
set_param(b('PWM Test Mode'), 'Value', '1');

fprintf('Added "PWM LPF Test" (PWM 0/25/50/75/100 %%, 3 trials x 5 s, 10 s rest before each). Auto Mode = 0, PWM Test Mode = 1.\n');
if doSave
    save_system(mdl);
    fprintf('Saved %s.slx\n', mdl);
end
end
