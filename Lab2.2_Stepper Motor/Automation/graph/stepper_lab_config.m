function cfg = stepper_lab_config(target)
%STEPPER_LAB_CONFIG  All experiment settings for LAB 2.2 Stepper Motor automation.
%   cfg = stepper_lab_config('hardware')  -> runs MotorXploer_Auto.slx on the real board
%   cfg = stepper_lab_config('emulator')  -> runs MotorXploer_Auto_Emu.slx (no board needed)
%
%   Edit the values in this file only. Every other script reads from here.

if nargin < 1, target = 'hardware'; end
cfg.target = lower(target);
here = fileparts(mfilename('fullpath'));
cfg.dir_auto = here;

switch cfg.target
    case 'hardware', cfg.model = 'MotorXploer_Auto';
    case 'emulator', cfg.model = 'MotorXploer_Auto_Emu';
    otherwise, error('target must be ''hardware'' or ''emulator''');
end
cfg.dataRoot = fullfile(here, 'Data');

%% ---- Model timing ------------------------------------------------------
cfg.Ts = 0.001;              % fixed-step of MotorXploer.slx [s]

%% ---- Motor / sensor constants (check the datasheet!) --------------------
cfg.motor.Nfs = 200;         % full steps per revolution (1.8 deg motor)
cfg.encoder.cpr = 8192;      % AMT103-V 2048 PPR x4 (only used by the emulator)

%% ---- DC motor PWM input (Lab 2.1 part of the same board) ---------------
cfg.pwm.fullScale = 65535;   % PWM Range count that equals 100 % duty (= Saturation limit in MotorXploer.slx)

%% ---- DRV8825 drive modes (M0 M1 M2) -------------------------------------
cfg.modes.name  = {'Full','Half','1/4','1/8','1/16','1/32'};
cfg.modes.tag   = {'Full','Half','M4','M8','M16','M32'};    % file-safe names
cfg.modes.mu    = [1 2 4 8 16 32];
cfg.modes.Mcode = [0 0 0;    % Full   M0 M1 M2
                   1 0 0;    % Half
                   0 1 0;    % 1/4
                   1 1 0;    % 1/8
                   0 0 1;    % 1/16
                   1 0 1];   % 1/32

%% ---- Common run settings ------------------------------------------------
cfg.dir       = 0;           % DIR pin (controlled variable)
cfg.repeats   = 3;           % repeat each condition 3 times (Process Plan)
cfg.coolDown  = 2.0;         % pause between runs [s] (driver/motor heat)
cfg.tHome     = 1.0;         % homing: driver enabled at f = 0, integrators reset [s]
cfg.tTail     = 1.0;         % stop & hold after the run -> static (true) loss step [s]
cfg.tDisable  = 0.2;         % EN = 1 (disable) at the end of every run [s]
cfg.confirmBeforeStart = true;   % ask once to confirm V_supply / I_limit set

%% ---- Signal conditioning / processing ----------------------------------
cfg.encSign  = -1;           % +1/-1, overwritten by calibration (board measured -1 on 2026-11-20)
cfg.tauMeas  = 0;            % velocity-measurement lag [s], overwritten by calibration
cfg.proc.fcLPF   = 10;       % LPF cut-off for speed / acceleration [Hz]
cfg.proc.lossThr = 2;        % loss-step detection threshold [full steps]
cfg.proc.useEcho = 1;        % 1 = integrate Stepper Frequency (echo), 0 = command

%% ---- Exp 0 : calibration (encoder sign, lag, noise) -------------------
cfg.cal.enable = true;
cfg.cal.mode   = 1;                  % index into cfg.modes (Full)
cfg.cal.freqHz = [100 300 500];
cfg.cal.tRun   = 3.0;

%% ---- Exp A : Drive Mode / Pulse Frequency ------------------------------
cfg.expA.modes   = 1:6;                    % which drive modes
cfg.expA.freqHz  = [100 200 300 400 500];  % STEP pulse frequency list
cfg.expA.scaleByMicrostep = false;  % true -> f = freqHz * mu (same RPM in every mode)
cfg.expA.tRun    = 3.0;             % constant-frequency run time [s]
cfg.expA.tSettle = 0.5;             % ignore first part of the run for steady-state [s]
cfg.expA.softStartAccel = 0;        % 0 = step start/stop (Process Plan); >0 = ramp up & down [Hz/s]

%% ---- Exp B : Acceleration and Loss Step --------------------------------
cfg.expB.mode     = 1;                          % fixed drive mode (Full)
cfg.expB.fStart   = 100;                        % start frequency [Hz]
cfg.expB.fMax     = 2000;                       % maximum frequency [Hz]
cfg.expB.accelHz  = [2000 4000 8000 16000 32000];% acceleration list [Hz/s] (tune by pilot run)
cfg.expB.tHold    = 1.0;                        % hold at fMax [s]
cfg.expB.decelHz  = [];   % [] = decelerate with the same rate; 0 = instant stop [Hz/s]

%% ---- Plant emulator (only for MotorXploer_Auto_Emu) -------------------
% (tuned so pull-in is 500-800 Hz full step and ramps >= 16000 Hz/s lose steps)
cfg.emu.J     = 6e-5;    % rotor + shaft + coupling inertia [kg m^2]
cfg.emu.Th    = 0.30;    % holding torque [N m]
cfg.emu.wc    = 12;      % torque roll-off corner speed [rad/s]
cfg.emu.b     = 3e-4;    % viscous damping [N m s/rad]
cfg.emu.Tc    = 0.01;    % Coulomb friction [N m]
cfg.emu.Td    = 0.005;   % detent torque [N m]
cfg.emu.Nr    = 50;      % rotor teeth (Nfs = 4*Nr)
cfg.emu.cpr   = cfg.encoder.cpr;
cfg.emu.velWin = 10;     % velocity = count difference over velWin samples
cfg.emu.nSub  = 20;      % integration sub-steps per Ts

if strcmp(cfg.target,'emulator')
    cfg.confirmBeforeStart = false;
    cfg.coolDown = 0;
end
end
