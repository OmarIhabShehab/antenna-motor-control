function [yf, Gz] = lp_filter(y, T, Ts)
%LP_FILTER  Low-pass filter 1/(T s + 1) discretised with Tustin (same as
%   the Simulink "filter" block of Lab 4 and the filter in speed_lab.ino).
%   Example: T = 0.4, Ts = 0.1 -> G(z) = (0.111 z + 0.111)/(z - 0.778).
if T <= 0, yf = y; Gz = tf(1,1,Ts); return; end
Gz = c2d(tf(1,[T 1]), Ts, 'tustin');
[b, a] = tfdata(Gz, 'v');
yf = filter(b, a, y);
end
