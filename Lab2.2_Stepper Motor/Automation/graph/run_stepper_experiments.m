function [T, cfg, outDir] = run_stepper_experiments(varargin)
%RUN_STEPPER_EXPERIMENTS  Automated Data Gathering for LAB 2.2 Stepper Motor.
%
%   run_stepper_experiments                         % real board, Cal + A + B
%   run_stepper_experiments('Target','emulator')    % test without board
%   run_stepper_experiments('Experiments',{'A'})    % only Exp A
%   run_stepper_experiments('Quick',true)           % short test set
%
%   Sequence (follows the Process Plan, Data Gathering Process):
%     0. Calibration (Full step): encoder sign, velocity lag tauMeas, noise, drift
%     A. for each Drive Mode -> for each Pulse Frequency -> repeat 3x
%          homing -> constant f -> stop/hold -> disable -> save -> cool down
%     B. fixed Drive Mode -> for each Acceleration Rate -> repeat 3x
%          homing -> ramp f_start..f_max -> hold -> stop -> disable -> save
%   Every run is saved as Data/<timestamp>/<Exp>/<Mode>/<value>_r<k>.mat
%   Summary table: Data/<timestamp>/summary.mat and summary.csv
%   Then stepper_analyze_results() makes all figures in Data/<timestamp>/Figures

ip = inputParser;
ip.addParameter('Target', 'hardware');
ip.addParameter('Experiments', {'Cal','A','B'});
ip.addParameter('Quick', false);
ip.addParameter('Config', []);
ip.parse(varargin{:});
opt = ip.Results;

if isempty(opt.Config), cfg = stepper_lab_config(opt.Target); else, cfg = opt.Config; end
addpath(cfg.dir_auto, fullfile(cfg.dir_auto, 'mlfb'));
if opt.Quick
    cfg.repeats = 2;
    cfg.cal.freqHz = [200 500];
    cfg.expA.modes = [1 2 5];
    cfg.expA.freqHz = [100 300 500];
    cfg.expB.accelHz = [4000 16000 32000];
end

mdlFile = fullfile(cfg.dir_auto, [cfg.model '.slx']);
if ~isfile(mdlFile)
    build_MotorXploer_Auto(cfg.target);
end
load_system(mdlFile);

outDir = fullfile(cfg.dataRoot, [datestr(now, 'yyyymmdd_HHMMSS') '_' cfg.target]); %#ok<TNOW1,DATST>
mkdir(outDir);

if cfg.confirmBeforeStart
    msg = sprintf(['CHECK BEFORE START\n' ...
        ' - 24V adapter connected, 5V_SEL = E5V\n' ...
        ' - DRV8825 current limit set (Vref) and recorded\n' ...
        ' - Encoder A/B -> PA7/PA6\n' ...
        ' - DRV8825 STEP/DIR/EN/M0/M1/M2 -> PC8/PB2/PB1/PB15/PB14/PB13\n' ...
        '   (M0-M2 must go to the STM32, not to fixed 3V3/GND)\n' ...
        ' - Mechanical load / lever arm the same for all runs']);
    if usejava('desktop')
        if ~strcmp(questdlg(msg, 'Stepper automation', 'Start', 'Cancel', 'Cancel'), 'Start')
            fprintf('Cancelled.\n');  T = table();  return;
        end
    else
        fprintf('\n%s\n', msg);
        input('Press Enter to start the automated runs (Ctrl+C to abort) ... ', 's');
    end
end

setappdata(0, 'stepperAutoRunning', true);              % disables the manual-Run export
cleanupFlag = onCleanup(@() setappdata(0, 'stepperAutoRunning', false));
assignin('base', 'StepperData', struct());

rows = {};
exps = opt.Experiments;
rowFn = @(spec, M, f) [struct2table(spec, 'AsArray', true), struct2table(M, 'AsArray', true), ...
                       table(string(f), 'VariableNames', {'file'})];

%% ---- 0) Calibration ----
if any(strcmp(exps, 'Cal')) && cfg.cal.enable
    fprintf('\n--- Calibration ---\n');
    cfg.encSign = 1;  cfg.tauMeas = 0;
    calM = [];
    for f = cfg.cal.freqHz
        spec = struct('exp','Cal','modeIdx',cfg.cal.mode,'value',f,'rep',1);
        file = fullfile(outDir, 'Cal', sprintf('f%d.mat', f));
        [D, M] = stepper_run_single(cfg, spec, file);
        rows{end+1} = rowFn(spec, M, file); %#ok<AGROW>
        ss = D.phase == 1 & D.t >= cfg.tHome + cfg.expA.tSettle;
        c.sign  = sign(mean(D.w_raw(ss)) / M.w_cmd_th);
        c.scale = abs(mean(D.w_raw(ss)) / M.w_cmd_th);
        c.err   = mean(deg2rad(D.th_cmd(ss) - c.sign*D.th_act(ss)));   % [rad]
        c.w     = M.w_cmd_th;
        c.tau   = c.err / c.w;
        c.noise = M.noise_w_std;
        calM = [calM; c]; %#ok<AGROW>
        fprintf('  f=%4d Hz  sign=%+d  scale=%.3f  tau=%.4f s  noise=%.4f rad/s  pace=%.2f\n', ...
            f, c.sign, c.scale, c.tau, c.noise, M.paceRatio);
        pause(cfg.coolDown);
    end
    good = abs([calM.scale] - 1) < 0.2;          % ignore stalled / wrong runs
    if any(good)
        cfg.encSign = mode([calM(good).sign]);
        if nnz(good) >= 2
            % err = e0 + tau*w : slope = measurement lag, intercept = static offset
            p = polyfit([calM(good).w], [calM(good).err], 1);
            cfg.tauMeas = max(p(1), 0);
        else
            cfg.tauMeas = median([calM(good).tau]);
        end
        fprintf('  -> encSign = %+d, tauMeas = %.4f s (from %d valid runs)\n', ...
            cfg.encSign, cfg.tauMeas, nnz(good));
    else
        warning(['Calibration: no valid run (measured/commanded speed ratio = %s). ' ...
                 'Motor stalled, wrong Nfs, wrong M0-M2 wiring or missing samples. ' ...
                 'Keeping encSign = %+d, tauMeas = %.4f.'], mat2str([calM.scale],3), cfg.encSign, cfg.tauMeas);
    end
    save(fullfile(outDir, 'calibration.mat'), 'calM', 'cfg');
end

%% ---- A) Drive Mode / Pulse Frequency ----
if any(strcmp(exps, 'A'))
    fprintf('\n--- Experiment A ---\n');
    for m = cfg.expA.modes
        for f0 = cfg.expA.freqHz
            f = f0;
            if cfg.expA.scaleByMicrostep, f = f0*cfg.modes.mu(m); end
            for r = 1:cfg.repeats
                spec = struct('exp','A','modeIdx',m,'value',f,'rep',r);
                file = fullfile(outDir, 'ExpA', cfg.modes.tag{m}, sprintf('f%d_r%d.mat', f, r));
                [~, M] = stepper_run_single(cfg, spec, file);
                rows{end+1} = rowFn(spec, M, file); %#ok<AGROW>
                fprintf('  %-5s f=%5d Hz r%d | w=%7.3f/%7.3f rad/s  err=%6.2f deg  loss=%3d  pace=%.2f\n', ...
                    cfg.modes.name{m}, f, r, M.w_act_mean, M.w_cmd_th, M.err_ss_mean, M.lossSteps, M.paceRatio);
                pause(cfg.coolDown);
            end
        end
    end
end

%% ---- B) Acceleration and Loss Step ----
if any(strcmp(exps, 'B'))
    fprintf('\n--- Experiment B (%s) ---\n', cfg.modes.name{cfg.expB.mode});
    for a = cfg.expB.accelHz
        for r = 1:cfg.repeats
            spec = struct('exp','B','modeIdx',cfg.expB.mode,'value',a,'rep',r);
            file = fullfile(outDir, 'ExpB', cfg.modes.tag{cfg.expB.mode}, sprintf('a%d_r%d.mat', a, r));
            [~, M] = stepper_run_single(cfg, spec, file);
            rows{end+1} = rowFn(spec, M, file); %#ok<AGROW>
            fprintf('  a=%6d Hz/s r%d | f_loss=%6.0f Hz  loss run/total=%4d/%4d  a_act=%7.1f/%7.1f rad/s2  pace=%.2f\n', ...
                a, r, M.f_at_loss, M.lossSteps_run, M.lossSteps, M.accel_act, M.accel_cmd, M.paceRatio);
            pause(cfg.coolDown);
        end
    end
end

T = vertcat(rows{:});
T.modeName = reshape(string(cfg.modes.name(T.modeIdx)), [], 1);
save(fullfile(outDir, 'summary.mat'), 'T', 'cfg');
writetable(T, fullfile(outDir, 'summary.csv'));
writetable(T, fullfile(outDir, 'summary.xlsx'), 'Sheet', 'AllRuns');
assignin('base', 'StepperSummary', T);
fprintf('\nSaved %d runs to %s\n', height(T), outDir);

stepper_analyze_results(outDir);
end
