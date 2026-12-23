function M = hw_metrics(P, D, target)
%HW_METRICS  Step metrics of a hardware PI run (averaged over rising edges).
%   The raw speed is smoothed with a zero-phase filter before measuring.
%   One encoder count per sample is 60/(CPR*T) rpm, so the 2 % band is
%   widened to at least one count, otherwise quantisation alone would
%   keep the speed "outside" the band.
q = 60/(P.CPR*P.Ts);
band = max(0.02, q/max(D.ref));
M = edge_metrics(D.t, smooth_zp(D.rpm, [], P.Ts), D.ref, band);
M.band = 100*band; M.target = target;
M.sat = 100*mean(D.u >= 254.5);
end
