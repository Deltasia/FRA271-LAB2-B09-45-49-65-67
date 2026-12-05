function add_current_block(mdlFile, doSave)
%ADD_CURRENT_BLOCK  Add an "ADC to Current" MATLAB Function block to MotorXploer.slx
%
%   Host Serial Rx1 'Current (PA1)' (raw ADC) -> [ADC to Current] -> Display 'Current (A)'
%   Formula from CalibrateCurrent/calibrate_current.m (WCS1700, 0-5.1 A, R^2 = 0.999996):
%       I [A] = 0.031405 * ADC - 66.0045
%   The output signal 'Current (A)' is logged to logsout.
%
%   add_current_block            % works on the model that is open (or loads it), then saves
%   add_current_block(f, false)  % do not save
%
%   Safe to run again: it removes the old block first.

if nargin < 1 || isempty(mdlFile)
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'MotorXploer.slx');
end
if nargin < 2, doSave = true; end

[~, mdl] = fileparts(mdlFile);
if ~bdIsLoaded(mdl)
    load_system(mdlFile);      % if it is already open, use the open copy (keeps unsaved edits)
end
b  = @(n) [mdl '/' n];
rx = b('Host Serial Rx1');

%% Remove an older copy
for n = {'ADC to Current', 'Current (A)'}
    if getSimulinkBlockHandle(b(n{1})) > 0
        lh = get_param(b(n{1}), 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(b(n{1}));
    end
end

%% Find the Rx1 output named 'Current (PA1)' (port 4 in the original model)
ph = get_param(rx, 'PortHandles');
cur = 4;
for k = 1:numel(ph.Outport)
    l = get_param(ph.Outport(k), 'Line');
    if l > 0 && strcmp(get_param(l, 'Name'), 'Current (PA1)')
        cur = k; break;
    end
end

%% Add blocks (to the right of Display2)
add_block('simulink/User-Defined Functions/MATLAB Function', b('ADC to Current'), ...
    'Position', [730 420 850 460]);
add_block('simulink/Sinks/Display', b('Current (A)'), ...
    'Position', [900 425 990 455], 'Format', 'short');

code = strjoin({
'function I = adc2current(adc)'
'% WCS1700 current from raw ADC (Current PA1)'
'% Calibration: CalibrateCurrent/calibrate_current.m, 0 - 5.1 A, R^2 = 0.999996'
'%   I [A] = A*ADC + B   (zero current = 2101.7 counts, 31.84 counts per A)'
'A = 0.031405;    % A per count'
'B = -66.0045;    % A'
'I = A*double(adc) + B;'
}, newline);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('ADC to Current'));
ch.Script = code;

%% Wiring: branch from the existing Current (PA1) line
add_line(mdl, sprintf('Host Serial Rx1/%d', cur), 'ADC to Current/1', 'autorouting', 'smart');
h = add_line(mdl, 'ADC to Current/1', 'Current (A)/1', 'autorouting', 'smart');
set_param(h, 'Name', 'Current (A)');
fp = get_param(b('ADC to Current'), 'PortHandles');
set_param(fp.Outport(1), 'DataLogging', 'on');

fprintf('Added "ADC to Current" (Rx1 out %d -> I = 0.031405*ADC - 66.0045 -> Display "Current (A)", logged).\n', cur);

%% Save (only if the COM port is still COM9, so a failed MEX load cannot reset it)
if doSave
    ports = cellfun(@(n) get_param(b(n), 'port'), ...
        {'Host Serial Rx1', 'Host Serial Tx', 'Host Serial Setup'}, 'UniformOutput', false);
    if all(strcmp(ports, 'COM9'))
        save_system(mdl);
        fprintf('Saved %s.slx (port COM9 checked).\n', mdl);
    else
        warning('Port is %s, not COM9. Model NOT saved. Fix the port in Host Serial blocks, then save.', ...
            strjoin(ports, '/'));
    end
end
end
