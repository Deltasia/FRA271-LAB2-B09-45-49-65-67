function P = stepper_make_params(cfg, spec)
%STEPPER_MAKE_PARAMS  Build the parameter struct P used by the 3 MATLAB Function blocks.
%   spec.exp     : 'Cal' | 'A' | 'B'
%   spec.modeIdx : index into cfg.modes
%   spec.value   : pulse frequency [Hz] (Cal/A) or acceleration [Hz/s] (B)
%   spec.rep     : repeat number

m = spec.modeIdx;
P.Ts      = cfg.Ts;
P.Nfs     = cfg.motor.Nfs;
P.mu      = cfg.modes.mu(m);
P.Mcode   = cfg.modes.Mcode(m,:);
P.dir     = cfg.dir;
P.encSign = cfg.encSign;
P.tauMeas = cfg.tauMeas;
P.fcLPF   = cfg.proc.fcLPF;
P.lossThr = cfg.proc.lossThr;
P.useEcho = cfg.proc.useEcho;
P.t_home  = cfg.tHome;
P.t_tail  = cfg.tTail;
P.pwmFull = cfg.pwm.fullScale;

switch spec.exp
    case {'Cal','A'}
        P.expType = 1;
        P.f_max   = spec.value;
        P.accel   = cfg.expA.softStartAccel;
        P.f_start = 0;
        if strcmp(spec.exp,'Cal'), P.t_run = cfg.cal.tRun; else, P.t_run = cfg.expA.tRun; end
        P.t_settle = cfg.expA.tSettle;
        P.decel    = cfg.expA.softStartAccel;
        if P.accel > 0
            P.t_settle = P.t_settle + P.f_max/P.accel;
        end
    case 'B'
        P.expType = 2;
        P.f_start = cfg.expB.fStart;
        P.f_max   = cfg.expB.fMax;
        P.accel   = spec.value;
        P.t_run   = (P.f_max - P.f_start)/P.accel + cfg.expB.tHold;
        P.t_settle = 0;
        if isempty(cfg.expB.decelHz), P.decel = P.accel; else, P.decel = cfg.expB.decelHz; end
    otherwise
        error('Unknown experiment %s', spec.exp);
end
if P.decel > 0, P.t_dec = P.f_max/P.decel; else, P.t_dec = 0; end
P.t_end = P.t_home + P.t_run + P.t_dec + P.t_tail + cfg.tDisable;
P.emu   = cfg.emu;
end
