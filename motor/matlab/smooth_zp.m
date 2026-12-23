function ys = smooth_zp(y, T, Ts)
%SMOOTH_ZP  Zero-phase low-pass (filter forward, then backward).
%   Used only to measure settling time / overshoot on noisy encoder data:
%   it removes noise without adding the lag a normal (causal) filter adds.
%   Not usable inside the real-time loop. Default T = 0.015 s (small,
%   because the motor rises with tau ~ 0.05 s).
if nargin < 2 || isempty(T), T = 0.015; end
a = (2*T - Ts)/(2*T + Ts); b = Ts/(2*T + Ts);
y = y(:);
y1 = filter([b b], [1 -a], y, (a + b)*y(1));             % start in steady state
ys = flipud(filter([b b], [1 -a], flipud(y1), (a + b)*y1(end)));
end
