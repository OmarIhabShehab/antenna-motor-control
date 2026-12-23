function plot_pi_run(P, D, M, label, name)
%PLOT_PI_RUN  Full-run figure and a zoom on one rising and one falling edge.
fig = figure('Color','w','Position',[100 100 950 600]);
subplot(2,1,1);
plot(D.t, D.rpm, 'Color', [0 0.45 0.74], 'LineWidth', 1); hold on
stairs(D.t, D.ref, 'k--', 'LineWidth', 1.2); grid on; ylabel('speed [rpm]');
legend('\omega (measured)', 'reference', 'Location', 'best');
title(sprintf('PI speed control (%s): Ts target %.3f s, measured %.3f s', label, M.target, M.Ts));
subplot(2,1,2);
stairs(D.t, D.u, 'LineWidth', 1.2); yline(255, 'r:'); yline(0, 'k:'); grid on
xlabel('time [s]'); ylabel('control u [PWM]');
save_png(fig, P, ['step6_' name]);

fig = figure('Color','w','Position',[100 100 950 420]);
k0 = find(D.t >= P.sqPeriod - 1e-9, 1);
k = max(1, k0-5) : min(numel(D.t), k0 + round((P.sqHigh + 0.4)/P.Ts));
tt = D.t(k) - D.t(k0);
yyaxis left; plot(tt, D.rpm(k), '.-', 'MarkerSize', 6, 'LineWidth', 1); hold on
stairs(tt, D.ref(k), 'k--'); ylabel('speed [rpm]');
yyaxis right; stairs(tt, D.u(k), 'LineWidth', 1); ylabel('u [PWM]'); ylim([-270 270]);
grid on; xlabel('time after the rising edge [s]');
xlim([-0.05 0.4]);
title(sprintf('Rising edge (%s)', label));
save_png(fig, P, ['step6_' name '_zoom']);
end
