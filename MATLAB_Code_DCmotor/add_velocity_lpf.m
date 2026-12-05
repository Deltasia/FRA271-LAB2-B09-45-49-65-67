function add_velocity_lpf(mdlFile, doSave, fc0, order0)
%ADD_VELOCITY_LPF  Add a "Velocity LPF" filter-designer block to MotorXploer.slx
%
%   Host Serial Rx1 'Motor Angular Velocity' (raw encoder speed)
%       -> [Velocity LPF] -> Display "Velocity LPF (rad per s)"   (output signal 'Velocity LPF' logged)
%   The raw 'Motor Angular Velocity' stays logged and unchanged.
%
%   "Velocity LPF" is a masked subsystem (filter designer). Double-click it and set
%     - Cutoff frequency fc (Hz)
%     - Filter order 1-4 (Butterworth)
%     - Sample time Ts (s)
%   The mask designs the filter itself: Butterworth, Tustin (bilinear) prewarped at fc,
%   identical to lpf_design.m. No Signal Processing / DSP toolbox needed.
%   The input is converted to double first (the encoder speed arrives as single).
%
%   add_velocity_lpf                       % open model (keeps unsaved edits) or load it, save
%   add_velocity_lpf(f, false)             % do not save
%   add_velocity_lpf(f, true, 20, 2)       % initial fc / order (default: 20 Hz, order 2,
%                                          %  from analyze_velocity_noise on run_20261119_221833)
%   Safe to run again: the old block is removed first.

if nargin < 1 || isempty(mdlFile)
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'MotorXploer.slx');
end
if nargin < 2 || isempty(doSave), doSave = true; end
if nargin < 3 || isempty(fc0), fc0 = 20; end
if nargin < 4 || isempty(order0), order0 = 2; end
[~, mdl] = fileparts(mdlFile);
if ~bdIsLoaded(mdl), load_system(mdlFile); end
b = @(n) [mdl '/' n];

%% Remove an older copy
for n = {'Velocity LPF', 'Velocity LPF (rad per s)'}
    if getSimulinkBlockHandle(b(n{1})) > 0
        lh = get_param(b(n{1}), 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(b(n{1}));
    end
end

%% Find the Rx1 output named 'Motor Angular Velocity' (port 2 in the original model)
rx = b('Host Serial Rx1');
ph = get_param(rx, 'PortHandles');
vp = 2;
for k = 1:numel(ph.Outport)
    l = get_param(ph.Outport(k), 'Line');
    if l > 0 && strcmp(get_param(l, 'Name'), 'Motor Angular Velocity')
        vp = k; break;
    end
end

%% Subsystem: In -> double -> Discrete Transfer Fcn (num, den from the mask) -> Out
lpf = b('Velocity LPF');
add_block('simulink/Ports & Subsystems/Subsystem', lpf, 'Position', [730 335 840 375]);
delete_line(lpf, 'In1/1', 'Out1/1');
set_param([lpf '/In1'],  'Name', 'w_raw', 'Position', [20 43 50 57]);
set_param([lpf '/Out1'], 'Name', 'w_lpf', 'Position', [380 43 410 57]);
add_block('simulink/Signal Attributes/Data Type Conversion', [lpf '/to double'], ...
    'OutDataTypeStr', 'double', 'Position', [90 35 150 65]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [lpf '/LPF'], ...
    'Numerator', 'num', 'Denominator', 'den', 'SampleTime', 'Ts', ...
    'Position', [200 25 320 75]);
add_line(lpf, 'w_raw/1', 'to double/1');
add_line(lpf, 'to double/1', 'LPF/1');
add_line(lpf, 'LPF/1', 'w_lpf/1');

%% Mask = filter designer
mk = Simulink.Mask.create(lpf);
mk.Type = 'Motor speed low-pass filter designer';
mk.Description = sprintf([ ...
    'Butterworth low-pass filter for the encoder speed (Motor Angular Velocity).\n' ...
    'Discretized with Tustin (bilinear), prewarped at fc, so the -3 dB point is exactly fc.\n' ...
    'Same design as lpf_design.m. Run analyze_velocity_noise to choose fc from measured data.\n' ...
    'Rule of thumb from the data: filter rise time <= 1/2 of the motor rise time (~39 ms)\n' ...
    '-> order 2, fc >= ~20 Hz. Lower fc (e.g. 5 Hz) is smoother but slower (steady state only).']);
mk.addParameter('Name', 'fc', 'Prompt', 'Cutoff frequency fc (Hz)', 'Type', 'edit', 'Value', num2str(fc0));
mk.addParameter('Name', 'order', 'Prompt', 'Filter order (Butterworth)', 'Type', 'popup', ...
    'TypeOptions', {'1', '2', '3', '4'}, 'Value', num2str(order0), 'Evaluate', 'off');
mk.addParameter('Name', 'Ts', 'Prompt', 'Sample time Ts (s)', 'Type', 'edit', 'Value', '0.001');
mk.Initialization = strjoin({
'% ---- Butterworth design, Tustin with prewarp at fc (same as lpf_design.m) ----'
'if fc <= 0 || fc >= 0.5/Ts'
'    error(''fc must be between 0 and %g Hz (Nyquist)'', 0.5/Ts);'
'end'
'N = str2double(order);'
'K = tan(pi*fc*Ts);'
'num = 1; den = 1;'
'if mod(N, 2) == 1'
'    num = conv(num, [K K] / (1 + K));'
'    den = conv(den, [1 (K - 1)/(1 + K)]);'
'end'
'for k = 1:floor(N/2)'
'    if mod(N, 2) == 0, th = pi*(2*k - 1)/(2*N); else, th = pi*k/N; end'
'    Q = 1/(2*cos(th));'
'    d = 1 + K/Q + K^2;'
'    num = conv(num, [K^2 2*K^2 K^2] / d);'
'    den = conv(den, [1 2*(K^2 - 1)/d (1 - K/Q + K^2)/d]);'
'end'
}, newline);
mk.Display = 'disp(sprintf(''Velocity LPF\nfc = %g Hz\norder %s'', fc, order));';
mk.IconOpaque = 'opaque';

%% Display + wiring
add_block('simulink/Sinks/Display', b('Velocity LPF (rad per s)'), ...
    'Position', [880 340 970 370], 'Format', 'short');
add_line(mdl, sprintf('Host Serial Rx1/%d', vp), 'Velocity LPF/1', 'autorouting', 'smart');
h = add_line(mdl, 'Velocity LPF/1', 'Velocity LPF (rad per s)/1', 'autorouting', 'smart');
set_param(h, 'Name', 'Velocity LPF');
op = get_param(lpf, 'PortHandles');
set_param(op.Outport(1), 'DataLogging', 'on');

fprintf('Added "Velocity LPF" (Butterworth order %d, fc = %g Hz) on Rx1 output %d. Double-click it to change fc / order.\n', ...
    order0, fc0, vp);
if doSave
    save_system(mdl);
    fprintf('Saved %s.slx\n', mdl);
end
end
