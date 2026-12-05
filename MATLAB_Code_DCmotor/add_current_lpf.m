function add_current_lpf(mdlFile, doSave)
%ADD_CURRENT_LPF  Add a "Current LPF" filter-designer block to MotorXploer.slx
%
%   [ADC to Current] -> [Current LPF] -> Display "Current LPF (A)"   (signal logged)
%
%   "Current LPF" is a masked subsystem: double-click it and set
%     - Cutoff frequency fc (Hz)        (default 20 Hz)
%     - Filter order 1 or 2             (default 2 = Butterworth)
%     - Sample time Ts (s)              (default 0.001 = model step)
%   The mask designs the filter itself (bilinear/Tustin with prewarp at fc, the same
%   as c2d(...,'tustin') in CalibrateCurrent/fft_lowpass_current.m), so no
%   Signal Processing / DSP toolbox is needed. The block icon shows fc and the order.
%
%   Also makes "ADC to Current" output 0 A while ADC = 0 (before the board sends
%   data), so the filter does not start with a -66 A jump.
%
%   add_current_lpf             % open model (or load it), add, save
%   add_current_lpf(f, false)   % do not save
%   Safe to run again: the old block is removed first.

if nargin < 1 || isempty(mdlFile)
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'MotorXploer.slx');
end
if nargin < 2, doSave = true; end
[~, mdl] = fileparts(mdlFile);
if ~bdIsLoaded(mdl), load_system(mdlFile); end
b = @(n) [mdl '/' n];

if getSimulinkBlockHandle(b('ADC to Current')) <= 0
    error('Run add_current_block first (no "ADC to Current" block).');
end

%% Remove an older copy
for n = {'Current LPF', 'Current LPF (A)'}
    if getSimulinkBlockHandle(b(n{1})) > 0
        lh = get_param(b(n{1}), 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(b(n{1}));
    end
end

%% ADC to Current: 0 A while the board has not sent data yet (ADC = 0)
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('ADC to Current'));
if ~contains(ch.Script, 'adc < 1')
    ch.Script = strrep(ch.Script, 'I = A*double(adc) + B;', ...
        sprintf('I = A*double(adc) + B;\nif adc < 1\n    I = 0;          %% no data from the board yet\nend'));
end

%% Subsystem: In -> Discrete Transfer Fcn (b, a from the mask) -> Out
lpf = b('Current LPF');
add_block('simulink/Ports & Subsystems/Subsystem', lpf, 'Position', [880 478 990 522]);
delete_line(lpf, 'In1/1', 'Out1/1');
set_param([lpf '/In1'],  'Name', 'I_raw', 'Position', [30 43 60 57]);
set_param([lpf '/Out1'], 'Name', 'I_lpf', 'Position', [300 43 330 57]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [lpf '/LPF'], ...
    'Numerator', 'num', 'Denominator', 'den', 'SampleTime', 'Ts', ...
    'Position', [120 25 220 75]);
add_line(lpf, 'I_raw/1', 'LPF/1');
add_line(lpf, 'LPF/1', 'I_lpf/1');

%% Mask = the filter designer
mk = Simulink.Mask.create(lpf);
mk.Type = 'Current low-pass filter designer';
mk.Description = sprintf(['Low-pass filter for the motor current (Current (A)).\n' ...
    'Order 2 = Butterworth, order 1 = first-order RC.\n' ...
    'Discretized with Tustin (bilinear) prewarped at fc, so the -3 dB point is exactly fc.\n' ...
    'Calibration data: fc = 20 Hz -> noise 81 -> 29 mA SD, rise time 17 ms.']);
mk.addParameter('Name', 'fc', 'Prompt', 'Cutoff frequency fc (Hz)', 'Type', 'edit', 'Value', '20');
mk.addParameter('Name', 'order', 'Prompt', 'Filter order', 'Type', 'popup', ...
    'TypeOptions', {'2 (Butterworth)', '1 (first order)'}, 'Value', '2 (Butterworth)', ...
    'Evaluate', 'off');   % keep the text, not the index
mk.addParameter('Name', 'Ts', 'Prompt', 'Sample time Ts (s)', 'Type', 'edit', 'Value', '0.001');
mk.Initialization = strjoin({
'% ---- design the filter (Tustin with prewarp at fc) ----'
'if fc <= 0 || fc >= 0.5/Ts'
'    error(''fc must be between 0 and %g Hz (Nyquist)'', 0.5/Ts);'
'end'
'K = tan(pi*fc*Ts);'
'if strncmp(order, ''2'', 1)'
'    d   = 1 + sqrt(2)*K + K^2;'
'    num = [K^2, 2*K^2, K^2] / d;'
'    den = [1, 2*(K^2 - 1)/d, (1 - sqrt(2)*K + K^2)/d];'
'else'
'    num = [K, K] / (1 + K);'
'    den = [1, (K - 1)/(1 + K)];'
'end'


}, newline);
mk.Display = 'disp(sprintf(''Current LPF\nfc = %g Hz\norder %s'', fc, order(1)));';
mk.IconOpaque = 'opaque';

%% Display + wiring
add_block('simulink/Sinks/Display', b('Current LPF (A)'), ...
    'Position', [900 548 990 578], 'Format', 'short');
add_line(mdl, 'ADC to Current/1', 'Current LPF/1', 'autorouting', 'smart');
h = add_line(mdl, 'Current LPF/1', 'Current LPF (A)/1', 'autorouting', 'smart');
set_param(h, 'Name', 'Current LPF (A)');
ph = get_param(lpf, 'PortHandles');
set_param(ph.Outport(1), 'DataLogging', 'on');

fprintf('Added "Current LPF" (fc = 20 Hz, 2nd-order Butterworth) after "ADC to Current". Double-click it to change fc.\n');

if doSave
    save_system(mdl);
    fprintf('Saved %s.slx\n', mdl);
end
end
