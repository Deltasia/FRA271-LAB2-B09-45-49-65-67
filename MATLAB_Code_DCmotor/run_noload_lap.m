function run_noload_lap(mode)
%RUN_NOLOAD_LAP  No-load test of MotorXploer.slx with the MD20A in LOCKED ANTI-PHASE mode.
%
%   run_noload_lap          full test: 7 rounds x 5 PWM freq (200/630/2000/6300/20000 Hz)
%                           x duty 0:10:100 %, 2 s settle + 5 s record per point (~47 min)
%   run_noload_lap('quick') ~25 s wiring check at 2 kHz: duty 50 -> 40 -> 60 %
%
%   Wiring (MD20A control terminal): PWM pin = 3V3 (HIGH), DIR pin = PC7 (PWM out), PC6 unused.
%   In this mode duty 50 % = stop, 0 % and 100 % = full speed in opposite directions.
%
%   Why a separate runner: the normal NoLoad Sequencer sends PWM = 0 during the rest
%   periods and before/after the test. In Locked Anti-Phase, 0 % is FULL SPEED, so this
%   runner replaces the sequencer code IN MEMORY ONLY (MotorXploer.slx is not changed):
%     - rest periods, start and end send 50 % (motor stopped)
%     - after the last point it holds 50 % for TAIL s before stopping, so the last
%       command the board receives is 50 %
%
%   Results go to  NoLoad_LockedAntiPhase/noload_LAP_<time>/  (quick: check_LAP_<time>/)
%   Log: NoLoad_LockedAntiPhase/run_noload_lap.log

if nargin < 1, mode = 'full'; end
quick = strcmpi(mode, 'quick');

here = fileparts(mfilename('fullpath'));
cd(here);
setDir = fullfile(here, 'NoLoad_LockedAntiPhase');
if ~isfolder(setDir), mkdir(setDir); end
logFile = fullfile(setDir, 'run_noload_lap.log');
diary(logFile); diary on;
fprintf('\n=== No-load test, LOCKED ANTI-PHASE (%s)  %s ===\n', mode, string(datetime('now')));

% ---- sequence settings ----
if quick
    S = struct('FREQS', '[2000]', 'DUTIES', '[40 60]', 'NR', 1, 'SETTLE', 2, 'REC', 5, 'REST', 3, 'TAIL', 3);
else
    S = struct('FREQS', '[200 630 2000 6300 20000]', 'DUTIES', '0:10:100', 'NR', 7, 'SETTLE', 2, 'REC', 5, 'REST', 2, 'TAIL', 3);
end

code = strjoin({
'function [pwm, freq, rnd, freqHz, duty, rec, done] = noload_seq(t, auto)'
'% Automatic no-load sequence, LOCKED ANTI-PHASE version (written by run_noload_lap.m)'
'%   duty 50 % = stop. Rest periods, start and end send 50 %.'
sprintf('FREQS  = %s;  %% Hz', S.FREQS)
sprintf('DUTIES = %s;  %% percent (50 = stop)', S.DUTIES)
sprintf('NR     = %d;  %% rounds', S.NR)
sprintf('SETTLE = %g;  %% s', S.SETTLE)
sprintf('REC    = %g;  %% s', S.REC)
sprintf('REST   = %g;  %% s, 50 %% (stopped) at the start of every run', S.REST)
sprintf('TAIL   = %g;  %% s, 50 %% (stopped) after the last point', S.TAIL)
'STOPD  = 50;   % percent, stop in locked anti-phase'
'FULL   = 65535;'
'nF   = numel(FREQS);'
'nD   = numel(DUTIES);'
'TP   = SETTLE + REC;'
'TRUN = REST + nD*TP;'
''
'pwm = single(round(STOPD / 100 * FULL)); freq = single(FREQS(1));'
'rnd = single(0); freqHz = single(0); duty = single(STOPD);'
'rec = single(0); done = false;'
''
'if auto < 0.5'
'    return;'
'end'
''
'k = floor(t / TRUN);'
'if k >= NR*nF'
'    done = t >= NR*nF*TRUN + TAIL;   % hold 50 % for TAIL s, then stop the sim'
'    return;'
'end'
''
'r  = floor(k / nF) + 1;'
'fi = mod(k, nF) + 1;'
'tr = t - k*TRUN;'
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

mdl = 'MotorXploer';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(here, [mdl '.slx']));
set_param([mdl '/Auto Mode'], 'Value', '1');
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/NoLoad Sequencer']);
ch.Script = code;
L = strsplit(code, newline);
fprintf('%s\n', strjoin(L(4:11), newline));

nRun = S.NR * numel(eval(S.FREQS));
Ttot = nRun * (S.REST + numel(eval(S.DUTIES)) * (S.SETTLE + S.REC)) + S.TAIL;
fprintf('Expected length: %.0f s (%.1f min)\n', Ttot, Ttot/60);

before = dir(fullfile(here, 'noload_*'));
beforeRaw = dir(fullfile(here, 'noload_raw_*.mat'));
evalin('base', 'clear out');
t0 = tic;
fprintf('Starting simulation %s ...\n', string(datetime('now')));
out = sim(mdl, 'CaptureErrors', 'on');
assignin('base', 'out', out);
if ~isempty(out.ErrorMessage)
    fprintf(2, 'Simulation STOPPED BY ERROR at %s: %s\n', string(datetime('now')), out.ErrorMessage);
end
fprintf('Simulation finished %s after %.1f min (sim time %.1f s of %.0f s)\n', ...
    string(datetime('now')), toc(t0)/60, out.tout(end), Ttot);

% wait for noload_autosave (timer) -> analyze_noload, then move the result into the set folder
found = ''; rawFile = '';
t1 = tic;
while toc(t1) < 600
    pause(2);
    after = dir(fullfile(here, 'noload_*'));
    nw = setdiff({after([after.isdir]).name}, {before([before.isdir]).name});
    if ~isempty(nw) && isfile(fullfile(here, nw{end}, 'noload_plots.png'))
        found = fullfile(here, nw{end}); break;
    end
    afterRaw = dir(fullfile(here, 'noload_raw_*.mat'));
    nr = setdiff({afterRaw.name}, {beforeRaw.name});
    if ~isempty(nr), rawFile = fullfile(here, nr{end}); break; end
end
close_system(mdl, 0);      % model file is not saved (sequencer edit was in memory only)

stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
if quick, name = "check_LAP_" + stamp; else, name = "noload_LAP_" + stamp; end
dest = fullfile(setDir, name);
if ~isempty(found)
    pause(3);
    movefile(found, dest);
elseif ~isempty(rawFile)
    mkdir(dest); movefile(rawFile, fullfile(dest, 'raw_out.mat'));
else
    mkdir(dest); save(fullfile(dest, 'raw_out.mat'), 'out', '-v7.3');
    fprintf(2, 'Auto-save did not finish; saved out directly.\n');
end
fid = fopen(fullfile(dest, 'settings.txt'), 'w');
fprintf(fid, 'Drive mode: LOCKED ANTI-PHASE (MD20A PWM pin = 3V3, DIR pin = PC7)\n');
fprintf(fid, 'Duty 50 %% = stop, 0 %% / 100 %% = full speed opposite directions\n');
fprintf(fid, 'Run: %s, started %s\n\nSequencer code used:\n%s\n', mode, string(datetime('now') - seconds(toc(t0))), code);
fclose(fid);
fprintf('\nRESULT FOLDER: %s\n', dest);
fprintf('=== done %s ===\n', string(datetime('now')));
diary off;
end
