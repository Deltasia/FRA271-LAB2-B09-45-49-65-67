function [ready, w_meas, loadcell, current, pwm_echo, f_echo] = ...
    mlfb_plant_emulator(pwm, fmot, fstep, M0, M1, M2, DIR, EN, P)
%MLFB_PLANT_EMULATOR  Simple hybrid-stepper + encoder model that replaces the
%   Host Serial Rx/Tx blocks in MotorXploer_Auto_Emu.slx, so the automation and
%   data processing can be tested without the board. NOT a substitute for data.
%
%   J*dw/dt = T(w)*sin(Nr*(th_cmd - th)) - b*w - Tc*tanh(w/0.05) - Td*sin(4*Nr*th)
%   T(w)    = Th/sqrt(1 + (w/wc)^2)        (torque falls with speed -> loss step)
%   encoder : counts = floor(th/(2pi)*cpr), w_meas = count difference over velWin samples

persistent th w nsteps buf idx
E = P.emu;
if isempty(th)
    th = 0; w = 0; nsteps = 0; buf = zeros(1,64); idx = 1;
end

code = double(M0) + 2*double(M1) + 4*double(M2);
mus  = [1 2 4 8 16 32 32 32];
mu   = mus(min(max(round(code),0),7) + 1);
s    = 1 - 2*double(double(DIR) > 0.5);
en   = double(EN) < 0.5;
fs   = max(double(fstep), 0);

h = P.Ts/E.nSub;
a_step = 2*pi/(4*E.Nr*mu);
for k = 1:E.nSub
    nsteps = nsteps + s*fs*h;              % STEP pulses (timer is continuous)
    th_cmd = fix(nsteps)*a_step;
    Tav = E.Th/sqrt(1 + (w/E.wc)^2);
    if en
        Tm = Tav*sin(E.Nr*(th_cmd - th));
    else
        Tm = 0;
    end
    Tl = E.b*w + E.Tc*tanh(w/0.05) + E.Td*sin(4*E.Nr*th);
    w  = w + h*(Tm - Tl)/E.J;
    th = th + h*w;
end

N   = min(max(round(E.velWin),1),63);
cnt = floor(th/(2*pi)*E.cpr);
old = buf(mod(idx - 1 - N, 64) + 1);
buf(idx) = cnt;
idx = mod(idx, 64) + 1;
w_meas = single((cnt - old)/(N*P.Ts)*2*pi/E.cpr);

ready    = 1;
loadcell = single(0);
current  = single(0);
pwm_echo = single(pwm);
f_echo   = single(fs);
dummy = fmot; %#ok<NASGU>
end
