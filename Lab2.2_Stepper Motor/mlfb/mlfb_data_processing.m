function [logvec, w_cmd, w_act, th_cmd_deg, th_act_deg, err_deg, loss_fs, acc_cmd, acc_act, lossFlag, f_loss] = ...
    mlfb_data_processing(w_meas, f_echo, loadcell, current, f_cmd, a_cmd, rst, phase, DIR, EN, t, duty_cmd, pwm_echo, P)
%MLFB_DATA_PROCESSING  Code of the "Stepper Data Processing" MATLAB Function block.
%
%   Board gives only Motor Angular Velocity [rad/s] and Stepper Frequency (echo) [Hz],
%   so both positions are obtained by discrete integration (forward Euler, Ts):
%     alpha      = 2*pi/(Nfs*mu)                 angle per STEP pulse   [rad]
%     w_cmd      = s * f_echo * alpha            command speed          [rad/s]
%     theta_cmd  = sum(w_cmd*Ts)                 command position (= pulse count * alpha)
%     theta_act  = sum(encSign*w_meas*Ts)        actual position (encoder)
%     err        = theta_cmd - w_cmd*tauMeas - theta_act   (lag-compensated)
%     loss_fs    = err / (2*pi/Nfs)              position error in FULL steps
%     w_act      = LPF(w_meas)                   actual speed
%     acc_act    = LPF(d w_act / dt)             actual acceleration
%     lossFlag   = |loss_fs| >= lossThr while running   -> f_loss latched (first time)
%
%   logvec column order (keep in sync with stepper_log_columns.m):
%    1 t        2 phase    3 f_cmd     4 f_echo     5 a_cmd[Hz/s] 6 mu
%    7 DIR      8 EN       9 w_raw     10 w_cmd     11 w_act      12 rpm_cmd
%   13 rpm_act 14 th_cmd  15 th_act   16 err_deg   17 err_raw    18 loss_fs
%   19 acc_cmd 20 acc_act 21 lossFlag 22 f_loss    23 loadcell   24 current  25 rst

persistent th_c th_a wf wf_prev af latched fL
if isempty(th_c)
    th_c = 0; th_a = 0; wf = 0; wf_prev = 0; af = 0; latched = 0; fL = 0;
end

Ts    = P.Ts;
alpha = 2*pi/(P.Nfs*P.mu);
fullS = 2*pi/P.Nfs;
s     = 1 - 2*double(double(DIR) > 0.5);

w_raw = P.encSign*double(w_meas);
if P.useEcho > 0
    f_use = double(f_echo);
else
    f_use = double(f_cmd);
end
w_cmd = s*f_use*alpha;

% ---- position integration with homing reset ----
if rst > 0.5
    th_c = 0; th_a = 0; latched = 0; fL = 0;
else
    th_c = th_c + w_cmd*Ts;
    th_a = th_a + w_raw*Ts;
end

% ---- speed / acceleration filtering (1st-order LPF) ----
k  = Ts/(Ts + 1/(2*pi*P.fcLPF));
wf = wf + k*(w_raw - wf);
a_raw = (wf - wf_prev)/Ts;
wf_prev = wf;
af = af + k*(a_raw - af);

w_act   = wf;
acc_act = af;
acc_cmd = s*double(a_cmd)*alpha;

% ---- position error & loss step ----
err_raw = th_c - th_a;
err     = err_raw - w_cmd*P.tauMeas;
loss_fs = err/fullS;

lossFlag = 0;
if (phase > 0.5) && (phase < 2.5) && (abs(loss_fs) >= P.lossThr)
    lossFlag = 1;
    if latched < 0.5
        latched = 1;
        fL = double(f_cmd);
    end
end
f_loss = fL;

th_cmd_deg = th_c*180/pi;
th_act_deg = th_a*180/pi;
err_deg    = err*180/pi;
rpm_cmd    = w_cmd*60/(2*pi);
rpm_act    = w_act*60/(2*pi);

logvec = zeros(1,27);
logvec(1)  = t;            logvec(2)  = phase;      logvec(3)  = double(f_cmd);
logvec(4)  = double(f_echo); logvec(5) = double(a_cmd); logvec(6) = P.mu;
logvec(7)  = double(DIR);  logvec(8)  = double(EN); logvec(9)  = w_raw;
logvec(10) = w_cmd;        logvec(11) = w_act;      logvec(12) = rpm_cmd;
logvec(13) = rpm_act;      logvec(14) = th_cmd_deg; logvec(15) = th_act_deg;
logvec(16) = err_deg;      logvec(17) = err_raw*180/pi; logvec(18) = loss_fs;
logvec(19) = acc_cmd;      logvec(20) = acc_act;    logvec(21) = lossFlag;
logvec(22) = f_loss;       logvec(23) = double(loadcell); logvec(24) = double(current);
logvec(25) = double(rst);
logvec(26) = double(duty_cmd);
logvec(27) = double(pwm_echo)*100/P.pwmFull;
end
