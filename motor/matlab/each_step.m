function [Ts, OS] = each_step(P, D)
%EACH_STEP  Settling time and overshoot of every complete step in a run.
%   Settled means that the smoothed speed stays within 2 % or one encoder
%   count of its final value, whichever is larger.
%
%   edge_metrics.m gives the averages in the report. It differs in two ways:
%   it leaves out the first step when the recording ends on a rising edge,
%   and it takes the first sample, not zero, as the speed before that step.
y = smooth_zp(D.rpm, [], P.Ts);
band = max(0.02*max(D.ref), 60/(P.CPR*P.Ts));        % [rpm]
rise = [1; find(diff(D.ref) > 0) + 1];
fall = find(diff(D.ref) < 0) + 1;
Ts = []; OS = [];
for k0 = rise.'
    k1 = fall(find(fall > k0, 1));
    if isempty(k1), continue; end                    % incomplete step
    idx = k0:k1-1-round(0.1*(k1 - k0));
    yy = y(idx); t = D.t(idx) - D.t(k0);
    final = mean(yy(end-round(0.2*numel(idx))+1:end));
    last = find(abs(yy - final) > band, 1, 'last');
    Ts(end+1) = t(last+1);                           %#ok<AGROW>
    OS(end+1) = 100*(max(yy) - final)/final;         %#ok<AGROW>
end
end
