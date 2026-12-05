%% build_noload_model.m
% Adds an automatic no-load test sequencer (MATLAB Function block) to MotorXploer.slx
%
% What it adds:
%   Clock -> [NoLoad Sequencer] (MATLAB Function) -> PWM Range / Motor Frequency
%   "Auto Mode" constant + 2 Switch blocks:
%        Auto Mode = 1 -> commands come from the sequencer
%        Auto Mode = 0 -> commands come from the original PWM Range / Motor Frequency constants
%   Stop Simulation block: stops the sim when the whole sequence has finished
%   Signal logging on the board signals + sequencer status (seq_round, seq_freq, seq_duty, seq_rec)
%
% A backup of the original model is saved first as MotorXploer_backup.slx.
% Run this file once. Running it again rebuilds the sequencer from scratch.

mdl = 'MotorXploer';
here = fileparts(mfilename('fullpath'));
src  = fullfile(here, [mdl '.slx']);
bak  = fullfile(here, [mdl '_backup.slx']);
if ~isfile(bak)
    copyfile(src, bak);
    fprintf('Backup saved: %s\n', bak);
end

load_system(src);
b = @(n) [mdl '/' n];

%% Remove an older copy of the sequencer (so this script can be re-run)
old = {'NoLoad Sequencer','Seq Clock','Auto Mode','Sw PWM','Sw Freq', ...
       'Seq Stop','Seq Mux','Seq Status'};
for k = 1:numel(old)
    if getSimulinkBlockHandle(b(old{k})) > 0
        lh = get_param(b(old{k}), 'LineHandles');
        delete_line([lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)]);
        delete_block(b(old{k}));
    end
end
% Make sure the original constants are wired straight to the converters before we start
reconnect(mdl, 'PWM Range', 'Data Type Conversion6');
reconnect(mdl, 'Motor Frequency', 'Data Type Conversion7');

%% Add blocks
add_block('simulink/Sources/Clock', b('Seq Clock'), ...
    'Position', [-420 700 -390 730]);
add_block('simulink/Sources/Constant', b('Auto Mode'), ...
    'Value', '1', 'OutDataTypeStr', 'single', 'Position', [-420 790 -340 820]);
add_block('simulink/User-Defined Functions/MATLAB Function', b('NoLoad Sequencer'), ...
    'Position', [-280 660 -60 880]);
add_block('simulink/Signal Routing/Switch', b('Sw PWM'), ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'Position', [440 610 470 690]);
add_block('simulink/Signal Routing/Switch', b('Sw Freq'), ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'Position', [440 700 470 780]);
add_block('simulink/Sinks/Stop Simulation', b('Seq Stop'), ...
    'Position', [60 950 90 980]);
add_block('simulink/Signal Routing/Mux', b('Seq Mux'), ...
    'Inputs', '4', 'Position', [40 1000 45 1100]);
add_block('simulink/Sinks/Display', b('Seq Status'), ...
    'Position', [90 1020 240 1080]);

%% MATLAB Function code
code = strjoin({
'function [pwm, freq, rnd, freqHz, duty, rec, done] = noload_seq(t, auto)'
'% Automatic no-load sequence for the DC motor'
'%   5 PWM frequencies (200 Hz - 20 kHz), duty 0:10:100 %, 7 rounds'
'%   each step: settle SETTLE s, then record REC s (rec = 1 during recording)'
'%   ---- edit the settings here ----'
'FREQS  = [200 630 2000 6300 20000];  % Hz (low, low, mid, high, high)'
'DUTIES = 0:10:100;                   % percent'
'NR     = 7;                          % rounds'
'SETTLE = 2;                          % s, wait for speed to settle (not used in stats)'
'REC    = 5;                          % s, recording window per point'
'REST   = 2;                          % s, PWM = 0 at the start of every run'
'FULL   = 65535;                      % PWM Range value for 100 % duty'
'% ---------------------------------'
'nF   = numel(FREQS);'
'nD   = numel(DUTIES);'
'TP   = SETTLE + REC;'
'TRUN = REST + nD*TP;                 % one run = one frequency in one round'
''
'pwm = single(0); freq = single(FREQS(1));'
'rnd = single(0); freqHz = single(0); duty = single(0);'
'rec = single(0); done = false;       % done must be boolean for Stop Simulation'
''
'if auto < 0.5'
'    return;                          % manual mode: sequencer does nothing'
'end'
''
'k = floor(t / TRUN);                 % run index, 0-based'
'if k >= NR*nF'
'    done = true;                     % whole sequence finished -> stop sim'
'    return;'
'end'
''
'r  = floor(k / nF) + 1;'
'fi = mod(k, nF) + 1;'
'tr = t - k*TRUN;                     % time inside this run'
'rnd = single(r);'
'freqHz = single(FREQS(fi));'
'freq   = single(FREQS(fi));'
''
'if tr >= REST'
'    j = min(floor((tr - REST) / TP), nD - 1);'
'    tin = tr - REST - j*TP;'
'    duty = single(DUTIES(j + 1));'
'    pwm  = single(round(DUTIES(j + 1) / 100 * FULL));'
'    if tin >= SETTLE'
'        rec = single(1);'
'    end'
'end'
}, newline);

ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('NoLoad Sequencer'));
ch.Script = code;

%% Wiring
L = @(a, c) add_line(mdl, a, c, 'autorouting', 'smart');

delete_line(mdl, 'PWM Range/1', 'Data Type Conversion6/1');
delete_line(mdl, 'Motor Frequency/1', 'Data Type Conversion7/1');

L('Seq Clock/1', 'NoLoad Sequencer/1');
L('Auto Mode/1', 'NoLoad Sequencer/2');

L('NoLoad Sequencer/1', 'Sw PWM/1');
L('Auto Mode/1',        'Sw PWM/2');
L('PWM Range/1',        'Sw PWM/3');
L('Sw PWM/1',           'Data Type Conversion6/1');

L('NoLoad Sequencer/2', 'Sw Freq/1');
L('Auto Mode/1',        'Sw Freq/2');
L('Motor Frequency/1',  'Sw Freq/3');
L('Sw Freq/1',          'Data Type Conversion7/1');

h3 = L('NoLoad Sequencer/3', 'Seq Mux/1');
h4 = L('NoLoad Sequencer/4', 'Seq Mux/2');
h5 = L('NoLoad Sequencer/5', 'Seq Mux/3');
h6 = L('NoLoad Sequencer/6', 'Seq Mux/4');
L('Seq Mux/1', 'Seq Status/1');
L('NoLoad Sequencer/7', 'Seq Stop/1');

%% Signal names + logging
set_param(h3, 'Name', 'seq_round');
set_param(h4, 'Name', 'seq_freq');
set_param(h5, 'Name', 'seq_duty');
set_param(h6, 'Name', 'seq_rec');

ph = get_param(b('NoLoad Sequencer'), 'PortHandles');
for k = 3:6
    set_param(ph.Outport(k), 'DataLogging', 'on');
end
rx = get_param(b('Host Serial Rx1'), 'PortHandles');
for k = 2:numel(rx.Outport)
    set_param(rx.Outport(k), 'DataLogging', 'on');
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
               'ReturnWorkspaceOutputs', 'on');

% Auto-save the data when the sim stops (only when Auto Mode = 1)
set_param(mdl, 'StopFcn', 'noload_autosave(bdroot);');

save_system(mdl);
fprintf('Done. %s.slx now has the NoLoad Sequencer (Auto Mode = 1).\n', mdl);

%% ------------------------------------------------------------
function reconnect(mdl, from, to)
% Ensure 'from/1' -> 'to/1' is a direct line (used when re-running this script)
ph = get_param([mdl '/' to], 'PortHandles');
ln = get_param(ph.Inport(1), 'Line');
if ln > 0
    srcBlk = get_param(get_param(ln, 'SrcBlockHandle'), 'Name');
    if strcmp(srcBlk, from), return; end
    delete_line(ln);
end
add_line(mdl, [from '/1'], [to '/1'], 'autorouting', 'smart');
end
