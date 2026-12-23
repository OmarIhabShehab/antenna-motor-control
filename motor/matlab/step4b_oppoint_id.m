function S = step4b_oppoint_id(P)
%STEP4B_OPPOINT_ID  First-order model around the operating point.
%   Uses the small steps of step 2c (motor always driven). The first period
%   is skipped (it starts from rest). Model:
%       y(t) = y_lo + G(s) (u - u_lo),   G(s) = K_op/(tau_op s + 1)
%   The result is stored as S.op in sysid_models.mat.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 4b: operating-point model =====\n');
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
D = load_run(P, 'openloop_oppoint');
k0 = find(D.t >= 2 - 1e-9, 1);                 % start of the 2nd period (rising edge)
u = D.u(k0:end); y = D.rpm(k0:end);
t = (0:numel(u)-1)'*P.Ts;
ulo = min(u); uhi = max(u);
ylo = mean(D.rpm(k0-round(0.4/P.Ts):k0-1));      % steady speed at PWM lo
yhi = mean(y(round(0.6/P.Ts):round(0.95/P.Ts)));
K0 = (yhi - ylo)/(uhi - ulo); tau0 = 0.05;
cost = @(p) sum((y - ylo - lsim(tf(exp(p(1)), [exp(p(2)) 1]), u - ulo, t)).^2);
p = fminsearch(cost, log([max(K0,1e-3) tau0]), optimset('MaxFunEvals', 4000, 'TolX', 1e-9));
op.K = exp(p(1)); op.tau = exp(p(2));
yh = ylo + lsim(tf(op.K, [op.tau 1]), u - ulo, t);
op.fit = 100*(1 - norm(y - yh)/norm(y - mean(y)));
op.ulo = ulo; op.uhi = uhi; op.ylo = ylo; op.yhi = yhi;
op.Ts_ol = 4*op.tau;
S.op = op;
fprintf('   PWM %d -> %d: speed %.1f -> %.1f rpm\n', ulo, uhi, ylo, yhi);
fprintf('   G_op(s) = %.4f / (%.4f s + 1),  fit = %.1f %%\n', op.K, op.tau, op.fit);
fprintf('   compare large-signal model: K = %.4f, tau = %.4f\n', S.K, S.tau);

fig = figure('Color','w','Position',[100 100 900 420]);
plot(t, y, 'Color', [0.6 0.6 0.6]); hold on; plot(t, yh, 'LineWidth', 1.5);
grid on; xlabel('time [s]'); ylabel('speed [rpm]');
legend('measured', sprintf('G_{op}(s) = %.3f/(%.4f s + 1), fit %.1f %%', op.K, op.tau, op.fit), 'Location', 'best');
title('Operating-point model (small steps around 70 % of \omega_{max})');
save_png(fig, P, 'step4b_oppoint_model');
save(res_file(P, 'sysid_models.mat'), 'S');
end
