function [b, a] = lpf_design(fc, order, Ts)
%LPF_DESIGN  Discrete Butterworth low-pass filter (Tustin, prewarped at fc).
%   [b, a] = lpf_design(fc, order, Ts)
%     fc    cutoff frequency (Hz), -3 dB point (exact, thanks to prewarping)
%     order 1..4 (any positive integer works)
%     Ts    sample time (s)
%   Use with  y = filter(b, a, x)  or a Discrete Transfer Fcn block (Numerator b, Denominator a).
%   Same formulas as the mask of the "Velocity LPF" / "Current LPF" blocks in MotorXploer.slx.
%   No Signal Processing / DSP toolbox needed.

if fc <= 0 || fc >= 0.5/Ts
    error('fc must be between 0 and %g Hz (Nyquist).', 0.5/Ts);
end
N = round(order);
K = tan(pi*fc*Ts);
b = 1; a = 1;
if mod(N, 2) == 1                       % one real pole
    b = conv(b, [K K] / (1 + K));
    a = conv(a, [1 (K - 1)/(1 + K)]);
end
for k = 1:floor(N/2)                    % complex pole pairs (2nd-order sections)
    if mod(N, 2) == 0
        th = pi*(2*k - 1)/(2*N);
    else
        th = pi*k/N;
    end
    Q = 1/(2*cos(th));
    d = 1 + K/Q + K^2;
    b = conv(b, [K^2 2*K^2 K^2] / d);
    a = conv(a, [1 2*(K^2 - 1)/d (1 - K/Q + K^2)/d]);
end
end
