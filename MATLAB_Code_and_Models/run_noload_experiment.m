%% run_noload_experiment.m
% Automated no-load test for the DC motor (Cytron MDD20A) with MotorXploer.slx
%
%   - PWM frequency : 5 values, 200 Hz - 20 kHz (log-spaced: low / mid / high)
%   - Duty cycle    : 0:10:100 %
%   - Each point    : settle SETTLE_S s, then record RECORD_S s
%   - Repeats       : 7 rounds
%
% Each (round, frequency) is one Simulink run. Every run is saved to its own
% .mat file right away, so a failure halfway does not lose finished data.
%
% Before you run it:
%   1. Flash motorxplorer.bin to the board and connect USB + 24V (5V_SEL = E5V)
%   2. Remove all load from the motor shaft (no-load)
%   3. Check that the COM port in Host Serial Setup/Rx/Tx matches your machine
%   4. Run this file from the folder that holds MotorXploer.slx
%
% Estimated time: 35 runs x ~85 s = about 50 minutes

clear; clc;

%% ---------------- Settings ----------------
cfg.model      = 'MotorXploer';
cfg.freqs      = [200 630 2000 6300 20000];          % Hz (log-spaced 200-20k)
cfg.bandName   = ["Low" "Low" "Mid" "High" "High"];  % frequency band label
cfg.duties     = 0:10:100;                           % percent
cfg.nRounds    = 7;
cfg.SETTLE_S   = 2;     % wait for speed to settle after each step (not used in stats)
cfg.RECORD_S   = 5;     % recording window per point (used in stats)
cfg.REST_S     = 2;     % PWM = 0 at the start of every run so the motor stops
cfg.PWM_FULL   = 65535; % PWM Range value that means 100 % duty
cfg.outDir     = fullfile(pwd, "noload_" + string(datetime('now','Format','yyyyMMdd_HHmmss')));

% Signal names as they are labelled in the model (Host Serial Rx1 outputs 2..6)
cfg.sig.vel  = 'Motor Angular Velocity';
cfg.sig.cur  = 'Current (PA1)';
cfg.sig.load = 'Load Cell (PA0)';
cfg.sig.echo = 'PWM Range (echo)';

mkdir(cfg.outDir);
save(fullfile(cfg.outDir, 'config.mat'), 'cfg');

%% ---------------- Prepare the model (nothing is saved to the .slx) ----------------
load_system(cfg.model);
mdl = cfg.model;
blk = @(n) [mdl '/' n];

% Turn on logging for the received signals
rx = get_param(blk('Host Serial Rx1'), 'PortHandles');
for k = 2:numel(rx.Outport)
    set_param(rx.Outport(k), 'DataLogging', 'on');
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
               'ReturnWorkspaceOutputs', 'on', 'StopTime', 'inf');

% Disable the stepper so it does not heat up during the test (EN = 1 -> disabled)
set_param(blk('EN'), 'Value', '1');
set_param(blk('PWM Range'), 'Value', '0');

% Safety: whatever happens (error / Ctrl+C) set PWM = 0 and stop the sim
cleanupObj = onCleanup(@() safeStop(mdl, blk('PWM Range')));

%% ---------------- Main loop ----------------
nRuns   = cfg.nRounds * numel(cfg.freqs);
summary = table();
runIdx  = 0;
tAll    = tic;

for r = 1:cfg.nRounds
    for fi = 1:numel(cfg.freqs)
        runIdx = runIdx + 1;
        f = cfg.freqs(fi);
        fprintf('\n=== Run %d/%d | Round %d | f = %d Hz (%s) ===\n', ...
                runIdx, nRuns, r, f, cfg.bandName(fi));

        set_param(blk('Motor Frequency'), 'Value', num2str(f));
        set_param(blk('PWM Range'), 'Value', '0');

        set_param(mdl, 'SimulationCommand', 'start');
        waitStatus(mdl, 'running', 20);

        % Let the motor rest at 0 % first
        t0 = waitSimTime(mdl, getSimTime(mdl) + cfg.REST_S);

        win = zeros(numel(cfg.duties), 2);   % [tStart tEnd] of each recording window
        for di = 1:numel(cfg.duties)
            d = cfg.duties(di);
            set_param(blk('PWM Range'), 'Value', num2str(round(d/100 * cfg.PWM_FULL)));
            tStep = getSimTime(mdl);
            tRec  = waitSimTime(mdl, tStep + cfg.SETTLE_S);
            tEnd  = waitSimTime(mdl, tRec  + cfg.RECORD_S);
            win(di,:) = [tRec tEnd];
            fprintf('  duty %3d %%  recorded %.1f-%.1f s\n', d, tRec, tEnd);
        end

        % Stop the motor, then stop the sim
        set_param(blk('PWM Range'), 'Value', '0');
        pause(0.5);
        set_param(mdl, 'SimulationCommand', 'stop');
        waitStatus(mdl, 'stopped', 30);

        % ---- Pull the logged data ----
        out = evalin('base', 'out');
        raw = struct();
        raw.vel  = getSig(out, cfg.sig.vel);
        raw.cur  = getSig(out, cfg.sig.cur);
        raw.load = getSig(out, cfg.sig.load);
        raw.echo = getSig(out, cfg.sig.echo);

        if isempty(raw.vel.Time)
            error('No data received from the board. Check the COM port / USB and press Reset on the Nucleo.');
        end

        % ---- Stats for each duty point (recording window only) ----
        for di = 1:numel(cfg.duties)
            m = @(s) s.Time >= win(di,1) & s.Time <= win(di,2);
            v = double(raw.vel.Data(m(raw.vel)));
            c = double(raw.cur.Data(m(raw.cur)));
            e = double(raw.echo.Data(m(raw.echo)));
            row = table(r, f, cfg.bandName(fi), cfg.duties(di), ...
                        mean(v), std(v), mean(c), std(c), median(e), numel(v), ...
                'VariableNames', {'Round','Freq_Hz','Band','Duty_pct', ...
                                  'Vel_mean','Vel_std','Cur_raw_mean','Cur_raw_std', ...
                                  'PWM_echo','N'});
            summary = [summary; row]; %#ok<AGROW>
        end

        % ---- Save this run ----
        fname = sprintf('R%d_f%05d.mat', r, f);
        meta = struct('round', r, 'freq', f, 'band', cfg.bandName(fi), ...
                      'duties', cfg.duties, 'windows', win);
        save(fullfile(cfg.outDir, fname), 'raw', 'meta');
        writetable(summary, fullfile(cfg.outDir, 'summary_all.csv'));
        fprintf('  saved %s | elapsed %.1f min\n', fname, toc(tAll)/60);

        pause(1);   % short gap before the next run (serial port re-open)
    end
end

fprintf('\nDone. Total time %.1f min. Data in:\n  %s\n', toc(tAll)/60, cfg.outDir);

%% ---------------- Mean of the 7 rounds + plots ----------------
G = groupsummary(summary, {'Freq_Hz','Duty_pct'}, {'mean','std'}, ...
                 {'Vel_mean','Cur_raw_mean'});
writetable(G, fullfile(cfg.outDir, 'summary_mean_over_rounds.csv'));

fig = figure('Name','No-load result','Color','w','Position',[100 100 1100 450]);
tiledlayout(1,2);
nexttile; hold on; grid on;
for f = cfg.freqs
    g = G(G.Freq_Hz == f, :);
    errorbar(g.Duty_pct, g.mean_Vel_mean, g.std_Vel_mean, '-o', 'DisplayName', sprintf('%d Hz', f));
end
xlabel('Duty cycle (%)'); ylabel('Angular velocity (rad/s)');
title('No-load speed vs duty (mean \pm SD, 7 rounds)'); legend('Location','northwest');

nexttile; hold on; grid on;
for f = cfg.freqs
    g = G(G.Freq_Hz == f, :);
    errorbar(g.Duty_pct, g.mean_Cur_raw_mean, g.std_Cur_raw_mean, '-o', 'DisplayName', sprintf('%d Hz', f));
end
xlabel('Duty cycle (%)'); ylabel('Current (raw ADC)');
title('No-load current vs duty (raw ADC, convert with your WCS1700 calibration)');
legend('Location','northwest');

savefig(fig, fullfile(cfg.outDir, 'noload_plots.fig'));
exportgraphics(fig, fullfile(cfg.outDir, 'noload_plots.png'), 'Resolution', 200);

%% =================== Local functions ===================
function t = getSimTime(mdl)
    t = get_param(mdl, 'SimulationTime');
end

function t = waitSimTime(mdl, target)
    % Wait until the simulation clock reaches 'target' (pacing is on, so ~real time)
    while true
        st = get_param(mdl, 'SimulationStatus');
        if ~strcmp(st, 'running') && ~strcmp(st, 'paused')
            error('Simulation stopped unexpectedly (status: %s).', st);
        end
        t = get_param(mdl, 'SimulationTime');
        if t >= target, return; end
        pause(0.02);
    end
end

function waitStatus(mdl, want, timeout)
    t = tic;
    while ~strcmp(get_param(mdl, 'SimulationStatus'), want)
        if toc(t) > timeout
            error('Timeout waiting for simulation status "%s".', want);
        end
        pause(0.05);
    end
end

function ts = getSig(out, name)
    el = out.logsout.getElement(name);
    if isempty(el)
        ts = timeseries([], []);
    else
        ts = el.Values;
    end
end

function safeStop(mdl, pwmBlk)
    try
        set_param(pwmBlk, 'Value', '0');
        if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            pause(0.5);
            set_param(mdl, 'SimulationCommand', 'stop');
        end
    catch
    end
end
