function mdlFile = build_MotorXploer_Auto(target)
%BUILD_MOTORXPLOER_AUTO  Create the automated stepper model from MotorXploer.slx.
%   build_MotorXploer_Auto('hardware')  -> Automation/MotorXploer_Auto.slx
%   build_MotorXploer_Auto('emulator')  -> Automation/MotorXploer_Auto_Emu.slx
%
%   What is changed compared with the original MotorXploer.slx:
%     - Constants "Stepper Frequency, M0, M1, M2, DIR, EN" are replaced by the
%       "Stepper Command Generator" MATLAB Function (driven by parameter struct P).
%     - "Stepper Data Processing" MATLAB Function added (positions, error, loss step,
%       speed, acceleration, f at loss step) + 4 Scopes + To Workspace "logStep".
%     - Default P is stored in the Model Workspace, so the model also runs by
%       pressing Run (default = Full step, 200 Hz).
%     - Hardware: real-time pacing ON.  Emulator: Host Serial blocks replaced
%       by "Plant Emulator" so everything can be tested without the board.
%   The original MotorXploer.slx is never modified.

if nargin < 1, target = 'hardware'; end
cfg  = stepper_lab_config(target);
here = cfg.dir_auto;
root = fileparts(here);
mdl  = cfg.model;
src  = fullfile(root, 'MotorXploer.slx');
mdlFile = fullfile(here, [mdl '.slx']);
mlfbDir = fullfile(here, 'mlfb');

if bdIsLoaded(mdl), close_system(mdl, 0); end
try
    copyfile(src, mdlFile, 'f');
catch ME
    error(['Cannot overwrite %s (%s).\nClose this model in every MATLAB window ' ...
           '(close_system(''%s'',0)) and run build_MotorXploer_Auto(''%s'') again.'], ...
           mdlFile, ME.message, mdl, cfg.target);
end
fileattrib(mdlFile, '+w');
load_system(mdlFile);

rx = [mdl '/Host Serial Rx1'];
tx = [mdl '/Host Serial Tx'];

%% 1) remove manual stepper constants
for b = {'Stepper Frequency','M0','M1','M2','DIR','EN'}
    deleteBlockAndLines([mdl '/' b{1}]);
end

% explicit types = same as Host Serial Tx port types (single x3, int16 x5)
for k = 1:5
    set_param(sprintf('%s/Data Type Conversion%d', mdl, k), 'OutDataTypeStr', 'int16');
end
for k = 6:8
    set_param(sprintf('%s/Data Type Conversion%d', mdl, k), 'OutDataTypeStr', 'single');
end

%% 1b) PWM Range (integer counts) -> PWM Duty (%) input
%   PWM Duty (%) [-100..100] -> Duty Limit (%) -> x P.pwmFull/100 -> Data Type Conversion6
%   -> Saturation (+-65535) -> Host Serial Tx in1 (board still receives counts)
pwmOld = [mdl '/PWM Range'];
lh = get_param(pwmOld, 'LineHandles');
delete_line(lh.Outport(lh.Outport > 0));
set_param(pwmOld, 'Name', 'PWM Duty (%)', 'Value', '0', 'OutDataTypeStr', 'double');
add_block('simulink/Discontinuities/Saturation', [mdl '/Duty Limit (%)'], ...
    'UpperLimit', '100', 'LowerLimit', '-100', 'Position', [410 657 440 683]);
add_block('simulink/Math Operations/Gain', [mdl '/Duty to PWM Range'], ...
    'Gain', 'P.pwmFull/100', 'Position', [455 655 500 685]);
add_line(mdl, 'PWM Duty (%)/1', 'Duty Limit (%)/1');
h = add_line(mdl, 'Duty Limit (%)/1', 'Duty to PWM Range/1');  set_param(h, 'Name', 'Duty (%)');
h = add_line(mdl, 'Duty to PWM Range/1', 'Data Type Conversion6/1');  set_param(h, 'Name', 'PWM Range');
sl = [mdl '/Slider'];
set_param(sl, 'ScaleMin', '-100', 'ScaleMax', '100');
try
    bnd = get_param(sl, 'Binding');
    bnd.BlockPath = Simulink.BlockPath([mdl '/PWM Duty (%)']);
    bnd.ParamName = 'Value';
    set_param(sl, 'Binding', bnd);
catch ME
    warning('Slider re-binding failed (%s). Bind it to "PWM Duty (%%)" manually.', ME.message);
end

%% 2) emulator: replace Host Serial Rx/Tx/Setup by plant model
isEmu = strcmp(cfg.target, 'emulator');
if isEmu
    deleteBlockAndLines(rx);
    deleteBlockAndLines(tx);
    deleteBlockAndLines([mdl '/Host Serial Setup']);
    emu = [mdl '/Plant Emulator'];
    add_block('simulink/User-Defined Functions/MATLAB Function', emu, ...
        'Position', [295 261 460 569]);
    setMLFB(emu, fullfile(mlfbDir, 'mlfb_plant_emulator.m'));
    add_block('simulink/Sinks/Terminator', [mdl '/TermReady'], 'Position', [500 270 520 290]);
    rx = emu;  tx = emu;
    add_line(mdl, 'Plant Emulator/1', 'TermReady/1');
    srcTx = {'Saturation/1','Saturation1/1','Saturation2/1', ...
             'Data Type Conversion1/1','Data Type Conversion2/1','Data Type Conversion3/1', ...
             'Data Type Conversion4/1','Data Type Conversion5/1'};
    for k = 1:8
        add_line(mdl, srcTx{k}, sprintf('Plant Emulator/%d', k), 'autorouting', 'smart');
    end
    disp_ = {'Display','Display1','Display2','Display3','Display4'};
    for k = 2:6
        add_line(mdl, sprintf('Plant Emulator/%d', k), [disp_{k-1} '/1'], 'autorouting', 'smart');
    end
end
rxName = get_param(rx, 'Name');

%% 3) command generator + clock
add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], ...
    'SampleTime', num2str(cfg.Ts), 'Position', [240 1230 290 1260]);
gen = [mdl '/Stepper Command Generator'];
add_block('simulink/User-Defined Functions/MATLAB Function', gen, ...
    'Position', [330 780 450 1190]);
setMLFB(gen, fullfile(mlfbDir, 'mlfb_command_generator.m'));
add_line(mdl, 'Clock/1', 'Stepper Command Generator/1', 'autorouting', 'smart');
genDst = {'Data Type Conversion8','Data Type Conversion1','Data Type Conversion2', ...
          'Data Type Conversion3','Data Type Conversion4','Data Type Conversion5'};
genNames = {'Stepper Frequency','M0','M1','M2','DIR','EN'};
for k = 1:6
    h = add_line(mdl, sprintf('Stepper Command Generator/%d', k), [genDst{k} '/1'], ...
        'autorouting', 'smart');
    set_param(h, 'Name', genNames{k});
end

%% 4) data processing
proc = [mdl '/Stepper Data Processing'];
add_block('simulink/User-Defined Functions/MATLAB Function', proc, ...
    'Position', [1180 300 1400 900]);
setMLFB(proc, fullfile(mlfbDir, 'mlfb_data_processing.m'));
c = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
c([rxName '/2'], 'Stepper Data Processing/1');    % Motor Angular Velocity
c([rxName '/6'], 'Stepper Data Processing/2');    % Stepper Frequency (echo)
c([rxName '/3'], 'Stepper Data Processing/3');    % Load Cell
c([rxName '/4'], 'Stepper Data Processing/4');    % Current
c('Stepper Command Generator/1', 'Stepper Data Processing/5');   % f_cmd
c('Stepper Command Generator/9', 'Stepper Data Processing/6');   % a_cmd
c('Stepper Command Generator/7', 'Stepper Data Processing/7');   % rst
c('Stepper Command Generator/8', 'Stepper Data Processing/8');   % phase
c('Stepper Command Generator/5', 'Stepper Data Processing/9');   % DIR
c('Stepper Command Generator/6', 'Stepper Data Processing/10');  % EN
c('Clock/1',                     'Stepper Data Processing/11');  % t
c('Duty Limit (%)/1',            'Stepper Data Processing/12');  % duty command [%]
c([rxName '/5'],                 'Stepper Data Processing/13');  % PWM Range (echo)

%% 5) logging + scopes + displays
add_block('simulink/Sinks/To Workspace', [mdl '/logStep'], ...
    'VariableName', 'logStep', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf', ...
    'Position', [1500 290 1580 320]);
c('Stepper Data Processing/1', 'logStep/1');

scopes = {'Scope Speed (w_cmd vs w_act)', [2 3], {'w_cmd [rad/s]','w_act [rad/s]'};
          'Scope Position (th_cmd vs th_act)', [4 5], {'theta_cmd [deg]','theta_act [deg]'};
          'Scope Error (err deg, loss full-steps)', [6 7], {'err [deg]','loss [full steps]'};
          'Scope Accel (acc_cmd vs acc_act)', [8 9], {'acc_cmd [rad/s2]','acc_act [rad/s2]'}};
ph = get_param(proc, 'PortHandles');
for k = 1:size(scopes,1)
    y = 380 + (k-1)*110;
    sc = [mdl '/' scopes{k,1}];
    add_block('simulink/Sinks/Scope', sc, 'NumInputPorts', '2', ...
        'Position', [1520 y 1570 y+60]);
    for j = 1:2
        h = add_line(mdl, sprintf('Stepper Data Processing/%d', scopes{k,2}(j)), ...
            sprintf('%s/%d', scopes{k,1}, j), 'autorouting', 'smart');
        set_param(h, 'Name', scopes{k,3}{j});
        set_param(ph.Outport(scopes{k,2}(j)), 'DataLogging', 'on');
    end
end
add_block('simulink/Sinks/Display', [mdl '/Display Loss Flag'], 'Position', [1500 840 1590 870]);
add_block('simulink/Sinks/Display', [mdl '/Display f at Loss'], 'Position', [1500 890 1590 920]);
h = c('Stepper Data Processing/10', 'Display Loss Flag/1');  set_param(h, 'Name', 'lossFlag');
h = c('Stepper Data Processing/11', 'Display f at Loss/1');  set_param(h, 'Name', 'f_loss [Hz]');

try
    a = Simulink.Annotation(mdl, 'Automation & Data Processing (LAB 2.2 Stepper)');
    a.AnnotationType  = 'area_annotation';
    a.Position        = [1120 168 1700 1301];
    a.BackgroundColor = '[1.0 0.92 0.8]';
    a.ForegroundColor = '[1.0 0.92 0.8]';
    a.DropShadow = 'on';
catch
end

%% 6) default parameters in model workspace + model settings
spec = struct('exp','A','modeIdx',1,'value',200,'rep',1);
P0 = stepper_make_params(cfg, spec);
mws = get_param(mdl, 'ModelWorkspace');
assignin(mws, 'P', P0);
set_param(mdl, 'StopTime', num2str(P0.t_end));
if isEmu
    set_param(mdl, 'EnablePacing', 'off');
else
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', '1');
end

%% 7) callbacks + one-click buttons
%  - PreLoadFcn : put Automation + mlfb on the MATLAB path when the model opens
%  - StopFcn    : after a normal Run, export that case to Workspace + Excel
%  - Buttons    : "RUN ALL" (Cal + A + B, 3 repeats) and "PILOT (Quick)"
pathCode = sprintf(['addpath(fileparts(get_param(bdroot,''FileName'')), ' ...
    'fullfile(fileparts(get_param(bdroot,''FileName'')),''mlfb''));']);
set_param(mdl, 'PreLoadFcn', ['try, ' strrep(pathCode, 'bdroot', 'gcs') ' catch, end']);
set_param(mdl, 'InitFcn', ['try, ' pathCode ' catch, end']);
set_param(mdl, 'StopFcn', 'stepper_manual_export(bdroot);');
set_param(mdl, 'ReturnWorkspaceOutputs', 'off');   % logStep -> base workspace on Run

btn = {'RUN ALL EXPERIMENTS (Cal + A + B)', sprintf('run_stepper_experiments(''Target'',''%s'');', cfg.target), [1120 60 1400 110];
       'PILOT RUN (Quick)',                 sprintf('run_stepper_experiments(''Target'',''%s'',''Quick'',true);', cfg.target), [1420 60 1640 110]};
for k = 1:size(btn,1)
    b = sprintf('%s/Button%d', mdl, k);
    load_system('simulink_hmi_blocks');
    add_block('simulink_hmi_blocks/Callback Button', b, 'Position', btn{k,3});
    set_param(b, 'ButtonText', btn{k,1}, 'ClickFcn', [pathCode ' ' btn{k,2}], 'ShowName', 'off');
end

save_system(mdl, mdlFile);
fprintf('Built %s\n', mdlFile);

% compile check (hardware model needs Waijung; does not open the COM port)
try
    set_param(mdl, 'SimulationCommand', 'update');
    fprintf('Model update OK.\n');
catch ME
    warning('Model update failed: %s', ME.message);
end
end

% -------------------------------------------------------------------------
function deleteBlockAndLines(blk)
lh = get_param(blk, 'LineHandles');
all = [lh.Inport(:); lh.Outport(:)];
all = all(all > 0);
for k = 1:numel(all)
    try, delete_line(all(k)); catch, end
end
delete_block(blk);
end

function setMLFB(blk, codeFile)
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = fileread(codeFile);
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
d.Scope = 'Parameter';
end
