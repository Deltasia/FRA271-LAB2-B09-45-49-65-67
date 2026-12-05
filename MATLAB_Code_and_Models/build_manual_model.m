function build_manual_model
%BUILD_MANUAL_MODEL  Make MotorXploer_Manual.slx: manual PWM duty (%) + frequency (Hz) control.
%
%   Copies MotorXploer.slx (MotorXploer.slx itself is not changed) and in the copy:
%     - removes the automatic parts (NoLoad Sequencer, PWM LPF Test, their switches,
%       stops, displays, Auto Mode / PWM Test Mode) and the auto-save StopFcn
%     - replaces the "PWM Range" / "Motor Frequency" constants with
%         "Duty (%)"           constant, -100 .. 100 %  (sign = direction)
%         "PWM Frequency (Hz)" constant, 1 .. 20000 Hz  (Cytron MDD20A max 20 kHz)
%       -> [Manual PWM] (MATLAB Function) -> PWM Range (0..+/-65535) and Motor Frequency
%     - binds the Slider to "Duty (%)" (-100 .. 100)
%     - "Manual Status" display: duty used (%), frequency used (Hz), PWM Range sent
%   Everything else stays: Host Serial blocks, stepper constants, ADC to Current,
%   Velocity LPF / Current LPF (Filter Designer), displays and signal logging.
%
%   Run again any time to rebuild MotorXploer_Manual.slx from MotorXploer.slx.

here = fileparts(mfilename('fullpath'));
src  = fullfile(here, 'MotorXploer.slx');
dst  = fullfile(here, 'MotorXploer_Manual.slx');
mdl  = 'MotorXploer_Manual';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if bdIsLoaded('MotorXploer'), error('Close MotorXploer.slx first (it is open).'); end

load_system(src);
save_system('MotorXploer', dst);          % "save as": the model in memory is now MotorXploer_Manual
b = @(n) [mdl '/' n];

%% Remove the automatic parts
auto = {'NoLoad Sequencer', 'Seq Clock', 'Auto Mode', 'Sw PWM', 'Sw Freq', 'Seq Stop', ...
        'Seq Mux', 'Seq Status', 'PWM Test Mode', 'PWM LPF Test', 'Sw PWM Test', ...
        'PWM Test Stop', 'PWM Test Mux', 'PWM Test Status', 'PWM Range', 'Motor Frequency'};
for k = 1:numel(auto)
    p = b(auto{k});
    if getSimulinkBlockHandle(p) > 0
        lh = get_param(p, 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(p);
    end
end
% delete dangling line pieces left by the removed blocks
L = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
for k = 1:numel(L)
    if ishandle(L(k)) && (get_param(L(k), 'SrcBlockHandle') < 0 || ...
            all(get_param(L(k), 'DstBlockHandle') < 0))
        delete_line(L(k));
    end
end
set_param(mdl, 'StopFcn', '');

%% Manual inputs + conversion block
add_block('simulink/Sources/Constant', b('Duty (%)'), 'Value', '0', ...
    'Position', [235 650 325 680]);
add_block('simulink/Sources/Constant', b('PWM Frequency (Hz)'), 'Value', '2000', ...
    'Position', [235 720 325 750]);
add_block('simulink/User-Defined Functions/MATLAB Function', b('Manual PWM'), ...
    'Position', [360 635 480 765]);
code = strjoin({
'function [pwm, freq, duty_used, freq_used] = manual_pwm(duty_pct, freq_hz)'
'% Manual motor command for MotorXploer'
'%   duty_pct : duty cycle in %, -100 .. 100 (negative = reverse direction)'
'%   freq_hz  : PWM frequency in Hz, 1 .. 20000 (Cytron MDD20A max 20 kHz)'
'%   pwm      : PWM Range value sent to the board (100 % = 65535)'
'FULL = 65535;       % PWM Range for 100 % duty'
'FMIN = 1;           % Hz'
'FMAX = 20000;       % Hz, motor driver limit'
'd = min(max(double(duty_pct), -100), 100);'
'f = min(max(double(freq_hz), FMIN), FMAX);'
'pwm       = single(round(d / 100 * FULL));'
'freq      = single(f);'
'duty_used = single(d);'
'freq_used = single(f);'
}, newline);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('Manual PWM'));
ch.Script = code;

add_block('simulink/Signal Routing/Mux', b('Manual Mux'), 'Inputs', '3', ...
    'Position', [-250 670 -245 760]);
add_block('simulink/Sinks/Display', b('Manual Status'), 'Position', [-220 685 -60 745]);
set_param(b('Manual Status'), 'Description', 'Rows: duty used (%), PWM frequency used (Hz), PWM Range sent');

A = @(x, y) add_line(mdl, x, y, 'autorouting', 'smart');
hd = A('Duty (%)/1', 'Manual PWM/1');
hf = A('PWM Frequency (Hz)/1', 'Manual PWM/2');
hp = A('Manual PWM/1', 'Data Type Conversion6/1');
hq = A('Manual PWM/2', 'Data Type Conversion7/1');
h3 = A('Manual PWM/3', 'Manual Mux/1');
h4 = A('Manual PWM/4', 'Manual Mux/2');
A('Manual PWM/1', 'Manual Mux/3');
A('Manual Mux/1', 'Manual Status/1');
set_param(hp, 'Name', 'pwm_cmd');
set_param(hq, 'Name', 'pwm_freq_cmd');
set_param(h3, 'Name', 'duty_pct');
set_param(h4, 'Name', 'pwm_freq_hz');
fp = get_param(b('Manual PWM'), 'PortHandles');
for k = 1:4, set_param(fp.Outport(k), 'DataLogging', 'on'); end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');

%% Slider -> Duty (%)
if getSimulinkBlockHandle(b('Slider')) > 0
    try
        ps = Simulink.HMI.ParamSourceInfo;
        ps.BlockPath = Simulink.BlockPath(b('Duty (%)'));
        ps.ParamName = 'Value';
        set_param(b('Slider'), 'Binding', ps, 'Limits', [-100 100]);
    catch e
        warning('Could not bind the Slider to Duty (%%): %s', e.message);
    end
end

save_system(mdl);
fprintf('Saved %s\n', dst);
close_system(mdl, 0);
end
