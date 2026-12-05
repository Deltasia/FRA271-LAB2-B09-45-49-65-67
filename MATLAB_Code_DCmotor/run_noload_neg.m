function run_noload_neg(mode)
%RUN_NOLOAD_NEG  Run MotorXploer_NoLoadNeg.slx (no-load test, duty 0 -> -100 %) without the GUI.
%
%   run_noload_neg           full test: 7 rounds x 5 freq x duty 0:-10:-100 % (~46 min)
%   run_noload_neg('quick')  ~17 s check at 2 kHz, duty 0 / -30 / -60 % (sequencer changed
%                            in memory only), result renamed to NoLoad_Neg/check_<time>
%
%   Results: NoLoad_Neg/noload_<time>/  (saved by the model's StopFcn -> noload_autosave)
%   Log:     NoLoad_Neg/run_noload_neg.log

if nargin < 1, mode = 'full'; end
quick = strcmpi(mode, 'quick');
here = fileparts(mfilename('fullpath'));
cd(here);
setDir = fullfile(here, 'NoLoad_Neg');
if ~isfolder(setDir), mkdir(setDir); end
diary(fullfile(setDir, 'run_noload_neg.log')); diary on;
fprintf('\n=== No-load test, duty 0 to -100 %% (%s)  %s ===\n', mode, string(datetime('now')));

mdl = 'MotorXploer_NoLoadNeg';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(here, [mdl '.slx']));
set_param([mdl '/Auto Mode'], 'Value', '1');
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/NoLoad Sequencer']);
if quick
    s = ch.Script;
    s = regexprep(s, 'FREQS  = [^;]*;', 'FREQS  = [2000];');
    s = regexprep(s, 'DUTIES = [^;]*;', 'DUTIES = [0 -30 -60];');
    s = regexprep(s, 'NR     = [^;]*;', 'NR     = 1;');
    s = regexprep(s, 'REC    = [^;]*;', 'REC    = 3;');
    ch.Script = s;
end
L = strsplit(ch.Script, newline);
fprintf('%s\n', strjoin(L(startsWith(strtrim(L), {'FREQS', 'DUTIES', 'NR ', 'SETTLE', 'REC ', 'REST'})), newline));

before = dir(fullfile(setDir, 'noload_*'));
evalin('base', 'clear out');
t0 = tic;
fprintf('Starting simulation %s ...\n', string(datetime('now')));
out = sim(mdl, 'CaptureErrors', 'on');
assignin('base', 'out', out);
if ~isempty(out.ErrorMessage)
    fprintf(2, 'Simulation STOPPED BY ERROR at %s: %s\n', string(datetime('now')), out.ErrorMessage);
end
fprintf('Simulation finished %s after %.1f min (sim time %.1f s)\n', string(datetime('now')), toc(t0)/60, out.tout(end));

found = '';
t1 = tic;
while toc(t1) < 600
    pause(2);
    after = dir(fullfile(setDir, 'noload_*'));
    nw = setdiff({after.name}, {before.name});
    if ~isempty(nw) && (endsWith(nw{end}, '.mat') || isfile(fullfile(setDir, nw{end}, 'noload_plots.png')))
        found = fullfile(setDir, nw{end}); break;
    end
end
close_system(mdl, 0);     % not saved: the quick-check sequencer edit stays in memory only
if isempty(found)
    found = fullfile(setDir, "noload_direct_" + string(datetime('now','Format','yyyyMMdd_HHmmss')));
    mkdir(found); save(fullfile(found, 'raw_out.mat'), 'out', '-v7.3');
    fprintf(2, 'Auto-save did not finish; saved out directly.\n');
end
if quick && isfolder(found)
    pause(2);
    [~, nm] = fileparts(found);
    dest = fullfile(setDir, strrep(nm, 'noload_', 'check_'));
    movefile(found, dest); found = dest;
end
fprintf('\nRESULT: %s\n=== done %s ===\n', found, string(datetime('now')));
diary off;
end
