function M = edge_metrics(t, y, ref, band)
%EDGE_METRICS  Step metrics of the speed after every rising edge of ref.
%   M.Ts  settling time (band, default 2 % of the step size) [s]
%   M.OS  percent overshoot, M.ess steady-state error [% of setpoint],
%   M.final mean speed over the last 20 % of the high window.
%   Values are averaged over all complete rising edges.
if nargin < 4, band = 0.02; end
rise = find(diff(ref) > 0) + 1;
fall = find(diff(ref) < 0) + 1;
if ref(1) > ref(end) && ref(1) > min(ref), rise = [1; rise]; end
Ts = []; OS = []; ess = []; fin = [];
for i = 1:numel(rise)
    k0 = rise(i); k1 = fall(find(fall > k0, 1));
    if isempty(k1), continue; end                    % incomplete window
    guard = round(0.1*(k1 - k0));                    % skip the last 10 % of the window
    idx = k0:k1-1-guard; tt = t(idx) - t(k0); yy = y(idx);
    r = ref(k0); y0 = mean(y(max(1,k0-3):max(1,k0-1)));
    nT = max(3, round(0.2*numel(idx)));
    yfin = mean(yy(end-nT+1:end));
    step = r - y0;
    out = find(abs(yy - yfin) > band*abs(step));
    if isempty(out), Ts(end+1) = 0; else, Ts(end+1) = tt(min(out(end)+1, numel(tt))); end %#ok<AGROW>
    OS(end+1)  = max(0, (max(yy) - yfin)/(yfin - y0)*100); %#ok<AGROW>
    ess(end+1) = (r - yfin)/r*100;                          %#ok<AGROW>
    fin(end+1) = yfin;                                      %#ok<AGROW>
end
M.Ts = mean(Ts); M.OS = mean(OS); M.ess = mean(ess); M.final = mean(fin);
M.n = numel(Ts);
end
