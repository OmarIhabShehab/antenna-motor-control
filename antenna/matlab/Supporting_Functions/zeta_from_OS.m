function zeta = zeta_from_OS(OS)
%ZETA_FROM_OS  Damping ratio of a second-order system for a percent overshoot.
%   zeta = -ln(OS/100) / sqrt(pi^2 + ln^2(OS/100))
L = log(OS/100);
zeta = -L./sqrt(pi^2 + L.^2);
end
