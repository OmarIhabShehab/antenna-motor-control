function [K, sp] = find_zeta_gain(p, zeta)
%FIND_ZETA_GAIN  Gain K where the root locus of the uncompensated system
%   G(s) = c*K/(s(s+am)(s+a)) crosses the constant damping-ratio line.
%   The point is found from the angle condition (sum of pole angles = 180 deg)
%   and K from the magnitude condition.
%   [K, sp] = find_zeta_gain(p, zeta) returns the gain and the upper pole.

th  = acos(zeta);                          % angle of the zeta line from the negative real axis
dir = exp(1j*(pi - th));                   % unit vector along the zeta line
f   = @(r) angle(r*dir) + angle(r*dir + p.am) + angle(r*dir + p.a) - pi;
r   = fzero(f, [1e-3 100]);
sp  = r*dir;
K   = abs(sp)*abs(sp + p.am)*abs(sp + p.a)/p.c;
end
