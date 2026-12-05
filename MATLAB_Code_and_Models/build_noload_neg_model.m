function build_noload_neg_model
%BUILD_NOLOAD_NEG_MODEL  Make MotorXploer_NoLoadNeg.slx: the automatic no-load test with
%   duty 0 % -> -100 % (step -10 %) instead of 0 -> 100 %.
%
%   Copies MotorXploer.slx (MotorXploer.slx itself is not changed). In the copy:
%     - NoLoad Sequencer: DUTIES = 0:-10:-100 (negative PWM Range = other direction,
%       the board sets DIR from the sign; the Saturation block allows -65535..65535)
%     - Auto Mode = 1, so pressing Run starts the no-load sequence
%     - results are saved in NoLoad_Neg/noload_<time>/ (see noload_autosave.m)
%   Everything else (5 frequencies, 7 rounds, 2 s settle + 5 s record, 2 s rest) is the same.

here = fileparts(mfilename('fullpath'));
src  = fullfile(here, 'MotorXploer.slx');
dst  = fullfile(here, 'MotorXploer_NoLoadNeg.slx');
mdl  = 'MotorXploer_NoLoadNeg';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if bdIsLoaded('MotorXploer'), error('Close MotorXploer.slx first (it is open).'); end

load_system(src);
save_system('MotorXploer', dst);          % "save as": the model in memory is now MotorXploer_NoLoadNeg

ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/NoLoad Sequencer']);
s = ch.Script;
s = regexprep(s, 'DUTIES = [^;]*;[^\n]*', 'DUTIES = 0:-10:-100;                % percent, negative = reverse direction');
s = regexprep(s, '(%   5 PWM frequencies \(200 Hz - 20 kHz\), duty )0:10:100 %', '$10:-10:-100 %');
assert(contains(s, 'DUTIES = 0:-10:-100;'), 'DUTIES line not found in NoLoad Sequencer');
ch.Script = s;

set_param([mdl '/Auto Mode'], 'Value', '1');
set_param(mdl, 'Description', ['No-load test, duty 0 to -100 % (reverse direction). ' ...
    'Built by build_noload_neg_model.m from MotorXploer.slx. Results: NoLoad_Neg/']);

save_system(mdl);
fprintf('Saved %s\n', dst);
close_system(mdl, 0);
end
