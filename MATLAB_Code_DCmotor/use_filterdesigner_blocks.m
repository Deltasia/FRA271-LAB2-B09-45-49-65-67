function use_filterdesigner_blocks(mdlFile, doSave, velFc, velOrder, curFc, curOrder)
%USE_FILTERDESIGNER_BLOCKS  Replace the two low-pass filters in MotorXploer.slx with
%   DSP System Toolbox "Digital Filter Design" blocks (they open Filter Designer).
%
%   Motor Angular Velocity -> [Velocity to double] -> [Velocity LPF]  (Digital Filter Design)
%   ADC to Current         ->                         [Current LPF]   (Digital Filter Design)
%   The output signals keep their names ('Velocity LPF', 'Current LPF (A)') and stay logged,
%   so analyze_velocity_noise / analyze_pwm_lpf keep working.
%
%   Each block is preloaded with a Butterworth low-pass designed by
%       fdesign.lowpass('N,F3dB', order, fc, 1000) + design(...,'butter')
%   so double-clicking it opens Filter Designer already set to
%   Response Type Lowpass, IIR Butterworth, Specify order, Fs = 1000 Hz, Fc = fc.
%   Change the design there and click "Design Filter" -> the block updates.
%
%   use_filterdesigner_blocks                     % velocity 20 Hz / 2, current 20 Hz / 2, save
%   use_filterdesigner_blocks(f, false)           % do not save
%   use_filterdesigner_blocks(f, true, 20, 2, 20, 2)
%   Safe to run again.

if nargin < 1 || isempty(mdlFile)
    mdlFile = fullfile(fileparts(mfilename('fullpath')), 'MotorXploer.slx');
end
if nargin < 2 || isempty(doSave), doSave = true; end
if nargin < 3 || isempty(velFc),    velFc = 20;   end
if nargin < 4 || isempty(velOrder), velOrder = 2; end
if nargin < 5 || isempty(curFc),    curFc = 20;   end
if nargin < 6 || isempty(curOrder), curOrder = 2; end
Fs = 1000;   % model fixed step 1 ms

[~, mdl] = fileparts(mdlFile);
if ~bdIsLoaded(mdl), load_system(mdlFile); end
load_system('dspfdesign');
b = @(n) [mdl '/' n];

%% Velocity: Rx1 'Motor Angular Velocity' (single) -> double -> Digital Filter Design
rx = get_param(b('Host Serial Rx1'), 'PortHandles');
vp = 2;
for k = 1:numel(rx.Outport)
    l = get_param(rx.Outport(k), 'Line');
    if l > 0 && strcmp(get_param(l, 'Name'), 'Motor Angular Velocity'), vp = k; end
end
removeBlocks(mdl, {'Velocity LPF', 'Velocity to double'});
add_block('simulink/Signal Attributes/Data Type Conversion', b('Velocity to double'), ...
    'OutDataTypeStr', 'double', 'Position', [720 342 760 368], 'ShowName', 'off');
addFD(b('Velocity LPF'), [780 330 860 380], velFc, velOrder, Fs, 'motor speed (rad/s)');
add_line(mdl, sprintf('Host Serial Rx1/%d', vp), 'Velocity to double/1', 'autorouting', 'smart');
add_line(mdl, 'Velocity to double/1', 'Velocity LPF/1', 'autorouting', 'smart');
connectOut(mdl, 'Velocity LPF', 'Velocity LPF (rad per s)', 'Velocity LPF');

%% Current: ADC to Current (double) -> Digital Filter Design
removeBlocks(mdl, {'Current LPF'});
addFD(b('Current LPF'), [880 475 970 525], curFc, curOrder, Fs, 'motor current (A)');
add_line(mdl, 'ADC to Current/1', 'Current LPF/1', 'autorouting', 'smart');
connectOut(mdl, 'Current LPF', 'Current LPF (A)', 'Current LPF (A)');

fprintf(['Velocity LPF: Digital Filter Design, Butterworth order %d, Fc = %g Hz\n' ...
         'Current LPF : Digital Filter Design, Butterworth order %d, Fc = %g Hz\n' ...
         'Double-click a block to open Filter Designer.\n'], velOrder, velFc, curOrder, curFc);
if doSave
    save_system(mdl);
    fprintf('Saved %s.slx\n', mdl);
end
end

%% ------------------------------------------------------------------------
function addFD(blk, pos, fc, order, Fs, what)
add_block('dspfdesign/Digital Filter Design', blk, 'Position', pos);
setFilterDesign(blk, fc, order, Fs);
set_param(blk, 'Description', sprintf(['Low-pass filter for the %s.\n' ...
    'Designed in Filter Designer: Lowpass, IIR Butterworth, order %d, Fs = %g Hz, Fc = %g Hz.\n' ...
    'Double-click to change the design.'], what, order, Fs, fc));
end

function setFilterDesign(blk, fc, order, Fs)
% Put a Butterworth design into the block the same way Filter Designer does
h  = fdesign.lowpass('N,F3dB', order, fc, Fs);
Hd = design(h, 'butter', 'FilterStructure', 'df2sos', 'SystemObject', false);
ud = struct('current_filt', Hd, 'currentFs', Fs, ...
    'DesignMetaData', struct('DesignSpecification', get(getfdesign(Hd)), ...
                             'DesignMethod', get(getfmethod(Hd))));
set_param(blk, 'UserData', ud);
set_param(blk, 'UserDataPersistent', 'on');
Simulink.Block.eval(blk);               % mask init rebuilds the filter inside the block
end

function removeBlocks(mdl, names)
for n = names
    p = [mdl '/' n{1}];
    if getSimulinkBlockHandle(p) > 0
        lh = get_param(p, 'LineHandles');
        h  = [lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)];
        if ~isempty(h), delete_line(h); end
        delete_block(p);
    end
end
end

function connectOut(mdl, src, dst, sigName)
if getSimulinkBlockHandle([mdl '/' dst]) <= 0
    error('Display block "%s" not found.', dst);
end
ph = get_param([mdl '/' dst], 'PortHandles');
l  = get_param(ph.Inport(1), 'Line');
if l > 0, delete_line(l); end
h = add_line(mdl, [src '/1'], [dst '/1'], 'autorouting', 'smart');
set_param(h, 'Name', sigName);
op = get_param([mdl '/' src], 'PortHandles');
set_param(op.Outport(1), 'DataLogging', 'on');
end
