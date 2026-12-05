function [f_cmd, M0, M1, M2, DIR, EN, rst, phase, a_cmd] = mlfb_command_generator(t, P)
%MLFB_COMMAND_GENERATOR  Code of the "Stepper Command Generator" MATLAB Function block.
%   Timeline of one automated run (all times from parameter struct P):
%     phase 0  0      <= t < t1 : HOMING  - EN=0 (driver on), f=0, rst=1
%                                   rotor locks on the current step, integrators reset
%     phase 1  t1     <= t < t2 : RUN     - constant f (Exp A) or linear ramp (Exp B)
%              t2     <= t < t2d: DECEL   - linear ramp down with P.decel [Hz/s] (0 = instant stop)
%     phase 2  t2d    <= t < t3 : HOLD    - f=0, driver still on -> static position error
%     phase 3  t3     <= t      : DISABLE - EN=1 (driver off, no heating)
%   t1 = t_home, t2 = t1 + t_run, t2d = t2 + t_dec, t3 = t2d + t_tail

t1  = P.t_home;
t2  = t1 + P.t_run;
t2d = t2 + P.t_dec;
t3  = t2d + P.t_tail;

M0  = P.Mcode(1);
M1  = P.Mcode(2);
M2  = P.Mcode(3);
DIR = P.dir;

f_cmd = 0;  a_cmd = 0;  EN = 0;  rst = 0;  phase = 0;

if t < t1
    rst = 1;  phase = 0;
elseif t < t2
    phase = 1;
    if P.accel > 0
        f = P.f_start + P.accel*(t - t1);
        if f >= P.f_max
            f = P.f_max;
        else
            a_cmd = P.accel;          % [Hz/s]
        end
        f_cmd = f;
    else
        f_cmd = P.f_max;              % step to constant frequency
    end
elseif t < t2d
    phase = 1;
    f_cmd = max(P.f_max - P.decel*(t - t2), 0);
    if f_cmd > 0
        a_cmd = -P.decel;
    end
elseif t < t3
    phase = 2;
else
    phase = 3;  EN = 1;
end
end
