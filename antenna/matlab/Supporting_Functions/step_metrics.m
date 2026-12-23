function m = step_metrics(t, y, yfinal, band)
%STEP_METRICS  Time-domain specifications of a step response.
%   m = step_metrics(t, y)               uses the last sample as final value
%   m = step_metrics(t, y, yfinal)       uses the given final value
%   m = step_metrics(t, y, yfinal, band) settling band (default 0.02 = 2 %)
%
%   Output fields:
%     m.yfinal  final value
%     m.OS      percent overshoot                    [%]
%     m.Tp      peak time                            [s]
%     m.Ts      settling time (last exit from band)  [s]
%     m.Tr      rise time 10 % -> 90 %               [s]
%   The same definitions as MATLAB stepinfo are used. The function is
%   written here so that the scripts also run in GNU Octave.

if nargin < 4 || isempty(band),   band = 0.02; end
t = t(:);  y = y(:);
if nargin < 3 || isempty(yfinal), yfinal = y(end); end

[ymax, ipk] = max(y);
m.yfinal = yfinal;
m.OS = max(0, (ymax - yfinal)/abs(yfinal)*100);
m.Tp = t(ipk);

% settling time: first time after which |y - yfinal| stays inside the band
outside = abs(y - yfinal) > band*abs(yfinal);
idx = find(outside, 1, 'last');
if isempty(idx)
    m.Ts = 0;
elseif idx == numel(t)
    m.Ts = NaN;                       % not settled inside the time window
else
    % linear interpolation of the band crossing
    y1 = abs(y(idx) - yfinal);  y2 = abs(y(idx+1) - yfinal);  lim = band*abs(yfinal);
    m.Ts = t(idx) + (y1 - lim)/(y1 - y2)*(t(idx+1) - t(idx));
end

% rise time 10 % -> 90 % with linear interpolation
m.Tr = cross_time(t, y, 0.9*yfinal) - cross_time(t, y, 0.1*yfinal);
end

function tc = cross_time(t, y, level)
k = find(y >= level, 1, 'first');
if isempty(k) || k == 1
    tc = t(max(k, 1));
else
    tc = t(k-1) + (level - y(k-1))/(y(k) - y(k-1))*(t(k) - t(k-1));
end
end
