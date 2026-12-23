function S = step4_system_id(P)
%STEP4_SYSTEM_ID  Estimate the motor transfer function (rpm / PWM), orders 1 to 3.
%
%   With ENA = 0 the L298N switches the bridge off, so on a falling PWM edge
%   the motor only coasts (no electrical braking) and slows down much more
%   slowly than it speeds up. One linear model cannot fit both. The PI
%   controller drives the motor, so the models are fitted on the rising
%   windows (PWM 0 -> 255, motor driven). A first-order fit on the full
%   record is kept for comparison.
%
%   Least-squares fit with fminsearch (base MATLAB). If the System
%   Identification Toolbox is installed, tfest is also run on the same data.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 4: system identification =====\n');
D = load_run(P, 'openloop_square');
u = D.u; y = D.rpm;
t = (0:numel(u)-1)'*P.Ts;     % nominal sample times (the millis() stamps jitter by 1 ms)

% rising windows: from each rising edge to the next falling edge
rise = find(diff([0; u]) > 0); fall = find(diff(u) < 0) + 1;
seg = {};
for k0 = rise.'
    k1 = fall(find(fall > k0, 1)); if isempty(k1), k1 = numel(u) + 1; end
    if k1 - k0 >= round(1/P.Ts), seg{end+1} = k0:k1-1; end   %#ok<AGROW> skip incomplete windows
end
fitp = @(yy, yh) 100*(1 - norm(yy - yh)/norm(yy - mean(yy)));
simseg = @(G, idx) lsim(G, u(idx), t(idx) - t(idx(1)));
cost = @(G) sum(cellfun(@(idx) sum((y(idx) - simseg(G, idx)).^2), seg));
% fit % is computed on the first 0.5 s after each edge (the transient);
% over the whole window it would mostly measure encoder noise
nTr = round(0.5/P.Ts);
tr  = cellfun(@(idx) idx(1:min(nTr, end)), seg, 'UniformOutput', false);
yr  = cell2mat(cellfun(@(idx) y(idx), tr, 'UniformOutput', false).');

% initial guess from the first rising window
w = seg{1}; hi = u(w(1)); nT = round(0.3*numel(w));
yss = mean(y(w(end-nT+1:end)));
K0 = yss/hi; k63 = find(y(w) >= 0.632*yss, 1); tau0 = max((k63-1)*P.Ts, P.Ts);

opts = optimset('MaxFunEvals', 6000, 'MaxIter', 6000, 'TolX', 1e-9, 'TolFun', 1e-10);
S.models = cell(3,1); S.fit = zeros(3,1);
for n = 1:3
    p0 = log([K0, tau0, tau0*0.2*ones(1,n-1)]);
    p = fminsearch(@(p) cost(mk(p)), p0, opts);
    S.models{n} = mk(p);
    yh = cell2mat(cellfun(@(idx) simseg(S.models{n}, idx), tr, 'UniformOutput', false).');
    S.fit(n) = fitp(yr, yh);
end
S.method = 'fminsearch on the rising (driven) windows';

% comparison: first-order fit on the whole record (rising + coasting)
pF = fminsearch(@(p) sum((y - lsim(mk(p), u, t)).^2), log([K0 tau0]), opts);
S.fullG1 = mk(pF); S.fullFit = fitp(y, lsim(S.fullG1, u, t));
[~, dF] = tfdata(S.fullG1, 'v'); S.fullTau = dF(1)/dF(2);

% coasting time constant from the falling edges
fz = []; ys = smooth_zp(y, [], P.Ts);
for k = fall.'
    y0 = ys(k-1); i37 = find(ys(k:end) <= 0.368*y0, 1);
    if ~isempty(i37), fz(end+1) = (i37-1)*P.Ts; end %#ok<AGROW>
end
S.tauCoast = mean(fz);

S.tfest = {};
if exist('tfest', 'file') == 2 && exist('iddata', 'file') == 2
    data = merge(iddata(y(seg{1}), u(seg{1}), P.Ts), iddata(y(seg{end}), u(seg{end}), P.Ts));
    for n = 1:3
        try
            m = tfest(data, n, 0); S.tfest{n} = tf(m);
            fprintf('   tfest order %d: fit %s %%\n', n, mat2str(m.Report.Fit.FitPercent', 4));
        catch err
            fprintf('   tfest order %d failed: %s\n', n, err.message);
        end
    end
else
    fprintf('   System Identification Toolbox not found: using the fminsearch fit only.\n');
end

for n = 1:3
    [~, den] = tfdata(S.models{n}, 'v');
    fprintf('   order %d:  K = %.4f rpm/PWM, poles = %s,  fit (first 0.5 s after rising edges) = %.2f %%\n', ...
        n, dcgain(S.models{n}), mat2str(roots(den).', 4), S.fit(n));
end
fprintf('   full-record 1st-order fit: tau = %.4f s, fit = %.2f %%\n', S.fullTau, S.fullFit);
fprintf('   coasting (PWM 0) time constant: %.3f s\n', S.tauCoast);

% first-order model used for the PI design
[num, den] = tfdata(S.models{1}, 'v');
S.K   = num(end)/den(end);
S.tau = den(1)/den(end);
S.G1  = tf(S.K, [S.tau 1]);
S.wmax_meas  = yss;
S.wmax_model = S.K * P.pwmMax;
S.Ts_ol      = 4*S.tau;
mOL = edge_metrics(t, smooth_zp(y, [], P.Ts), u);
S.Ts_ol_meas = mOL.Ts;
fprintf('   First-order model G1(s) = %.4f / (%.4f s + 1)\n', S.K, S.tau);
fprintf('   Open loop: wmax = %.1f rpm (measured), %.1f rpm (model);  Ts = 4 tau = %.3f s (measured on rising edges %.3f s)\n', ...
    S.wmax_meas, S.wmax_model, S.Ts_ol, S.Ts_ol_meas);

% figure 1: whole record, driven-fit model vs full-record fit
fig = figure('Color','w','Position',[100 100 950 450]);
plot(t, y, 'Color', [0.65 0.65 0.65]); hold on
plot(t, lsim(S.G1, u, t), 'LineWidth', 1.4);
plot(t, lsim(S.fullG1, u, t), '--', 'LineWidth', 1.4);
grid on; xlabel('time [s]'); ylabel('speed [rpm]');
legend('measured', sprintf('1st order fitted on rising windows (\\tau = %.3f s)', S.tau), ...
    sprintf('1st order fitted on the whole record (\\tau = %.3f s, fit %.1f %%)', S.fullTau, S.fullFit), ...
    'Location', 'best');
title('Identified first-order models: the motor coasts down when PWM = 0');
save_png(fig, P, 'step4_system_id');

% figure 2: zoom on the first rising edge, orders 1-3
fig = figure('Color','w','Position',[100 100 950 450]);
w = seg{1}(1:min(end, round(1/P.Ts))); tw = t(w) - t(w(1));
plot(tw, y(w), 'o-', 'Color', [0.6 0.6 0.6], 'MarkerSize', 3); hold on
c = lines(3);
for n = 1:3, plot(tw, simseg(S.models{n}, w), 'LineWidth', 1.4, 'Color', c(n,:)); end
grid on; xlabel('time after the rising edge [s]'); ylabel('speed [rpm]');
legend('measured', sprintf('1st order (fit %.1f %%)', S.fit(1)), sprintf('2nd order (fit %.1f %%)', S.fit(2)), ...
    sprintf('3rd order (fit %.1f %%)', S.fit(3)), 'Location', 'southeast');
title('Identified models - first rising edge');
save_png(fig, P, 'step4_system_id_zoom');

save(res_file(P, 'sysid_models.mat'), 'S');
end

function G = mk(p)
q = exp(p); den = 1;
for i = 2:numel(q), den = conv(den, [q(i) 1]); end
G = tf(q(1), den);
end
