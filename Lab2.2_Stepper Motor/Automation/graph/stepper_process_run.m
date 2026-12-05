function M = stepper_process_run(D, P)
%STEPPER_PROCESS_RUN  Reduce one logged run to the numbers used in the report.
%
%   Steady window (Exp A / Cal) : phase==1 and t >= t_home + t_settle
%   Hold window                  : second half of phase==2 (motor stopped, still energised)
%
%   Outputs (all angles in degrees, speeds in rad/s unless named rpm):
%     f_nom, f_echo_mean, w_cmd_th (theory = f*2pi/(Nfs*mu)), w_act_mean, w_act_std,
%     rpm_cmd, rpm_act, speedErr_pct, err_ss_mean, err_ss_rms, err_max,
%     err_final, lossSteps_final (full steps, signed), lossSteps (|round|),
%     lossDetected, f_at_loss, t_at_loss, accel_cmd, accel_act (fit),
%     noise_w_std (during homing, rotor locked), drift check.

fullS_deg = 360/P.Nfs;
alpha     = 2*pi/(P.Nfs*P.mu);
t = D.t;
run  = D.phase == 1;
hold = D.phase == 2;
home = D.phase == 0;

M.mu    = P.mu;
M.f_nom = P.f_max;
M.accel_cmd_Hz = P.accel * (P.expType == 2);

% ---- steady-state speed (Exp A / Cal) ----
t2 = P.t_home + P.t_run;                        % end of constant-speed part
ss = run & t >= P.t_home + P.t_settle & t < t2;
if P.expType == 2   % Exp B: steady part = hold at f_max
    ss = run & D.a_cmd_Hz == 0 & t > P.t_home + 0.2 & t < t2;
end
M.f_echo_mean = mean(D.f_echo(ss));
M.w_cmd_th    = (1-2*P.dir) * P.f_max * alpha;
M.w_act_mean  = mean(D.w_raw(ss));
M.w_act_std   = std(D.w_raw(ss));
M.rpm_cmd     = M.w_cmd_th*60/(2*pi);
M.rpm_act     = M.w_act_mean*60/(2*pi);
M.speedErr_pct = (M.w_act_mean - M.w_cmd_th)/M.w_cmd_th*100;

% ---- position error ----
M.err_ss_mean = mean(D.err_deg(ss));
M.err_ss_rms  = sqrt(mean(D.err_deg(ss).^2));
M.err_max     = max([abs(D.err_deg(run | hold)); NaN]);   % NaN if no samples
hIdx = find(hold);
if numel(hIdx) > 4
    hIdx = hIdx(round(numel(hIdx)/2):end);
end
M.err_final       = mean(D.err_raw_deg(hIdx));      % stopped -> no measurement lag
M.lossSteps_final = M.err_final/fullS_deg;          % [full steps], signed
% |error| < lossThr (2 full steps) = static error / pulse quantisation, not a lost step.
% Beyond that the rotor has slipped to another stable point (multiples of 4 full steps).
if abs(M.lossSteps_final) >= P.lossThr
    M.lossSteps = abs(round(M.lossSteps_final));
else
    M.lossSteps = 0;
end
M.poleSlips = round(abs(M.lossSteps_final)/4);      % number of 7.2 deg slips (1.8 deg motor)

% loss already present while still running at constant speed (before decel/stop),
% lag-compensated -> separates "loss from acceleration/speed" from "loss at stop"
pre = run & t >= t2 - 0.2 & t < t2;
M.lossSteps_run_signed = mean(D.loss_fs(pre));
if abs(M.lossSteps_run_signed) >= P.lossThr
    M.lossSteps_run = abs(round(M.lossSteps_run_signed));
else
    M.lossSteps_run = 0;
end
M.lossSteps_stop = max(M.lossSteps - M.lossSteps_run, 0);   % added by decel / stop

% ---- loss-step detection ----
k = find(D.lossFlag > 0.5, 1, 'first');
M.lossDetected = ~isempty(k) || M.lossSteps >= P.lossThr;
if ~isempty(k)
    M.f_at_loss = D.f_cmd(k);
    M.t_at_loss = t(k) - P.t_home;
else
    M.f_at_loss = NaN;
    M.t_at_loss = NaN;
end

% ---- actual acceleration (linear fit of speed during the ramp) ----
ramp = run & D.a_cmd_Hz > 0;
if ~isempty(k), ramp = ramp & t < t(k); end
ri = find(ramp);
if numel(ri) > 20
    ri = ri(round(0.1*numel(ri))+1 : end);       % skip start transient
    pfit = polyfit(t(ri), D.w_raw(ri), 1);
    M.accel_act = pfit(1);                        % [rad/s^2]
else
    M.accel_act = NaN;
end
M.accel_cmd = M.accel_cmd_Hz*alpha;               % [rad/s^2]

% ---- signal quality ----
M.noise_w_std = std(D.w_raw(home));               % rotor locked -> should be ~0
M.echoMismatch_Hz = mean(abs(D.f_echo(run) - D.f_cmd(run)));

% ---- data validity: log must cover >= 95 % of the expected samples ----
M.nSamples = numel(t);
M.valid = M.nSamples >= 0.95*round(P.t_end/P.Ts);
if ~M.valid
    M.lossSteps = NaN;  M.lossSteps_run = NaN;  M.lossSteps_stop = NaN;
    M.poleSlips = NaN;  M.lossDetected = false;
end
end
