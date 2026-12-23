%% Q7 - Gain K for 10 % steady-state error
% The system is type 1 (one pole at s = 0 in G(s)), so the steady-state
% error for a step input is zero for every stable K. A finite 10 % error is
% therefore only possible for a ramp input: e(inf) = 1/Kv = 0.1 -> Kv = 10.

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
s = tf('s');

fprintf('\n================ Q7: Steady-state error ================\n');
KvPerK = p.c/(p.a*p.am);              % Kv = lim s G(s) = c K/(a am)
ess    = 0.10;
K7     = 1/(ess*KvPerK);
fprintf('Kv = %.5f K ; for e_ramp = %.2f -> Kv = %.1f -> K = %.4f\n', KvPerK, ess, 1/ess, K7);

T7 = feedback(p.c*K7/(s*(s + p.am)*(s + p.a)), 1);
pk = pole(T7);
fprintf('Closed-loop poles at K = %.3f: %s (stable)\n', K7, mat2str(pk.', 4));

t  = (0:0.001:20)';
yr = lsim(T7, t, t);
e  = t - yr;
fprintf('Simulated ramp error at t = 20 s: %.5f rad (theory %.5f)\n', e(end), ess);
ys = step(T7, t);
fprintf('Step error at t = 20 s: %.2e (type 1 system)\n', 1 - ys(end));
m7 = step_metrics(t, ys, 1);
fprintf('Step response at this K: OS = %.1f %%, Ts = %.2f s\n', m7.OS, m7.Ts);

f = new_fig();
subplot(2, 1, 1); set(gca, 'Position', [0.14 0.56 0.81 0.33]);
plot(t, t, 'k--', t, yr, 'b-');
ylabel('\theta (rad)');
title(sprintf('Unit-ramp response with K = %.2f', K7));
hl = legend('Input \theta_i = t', 'Output \theta_o(t)', 'Location', 'northwest');
set(hl, 'FontSize', 8);
subplot(2, 1, 2); set(gca, 'Position', [0.14 0.13 0.81 0.33]);
plot(t, e, 'r-'); hold on
plot([0 20], [ess ess], 'k:', 'LineWidth', 1.0); hold off
ylim([-0.1 0.4]);
xlabel('Time (s)'); ylabel('e(t) (rad)');
hl = legend('Error e(t) = \theta_i - \theta_o', 'e(\infty) = 1/K_v = 0.1 rad', 'Location', 'northeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q7_ramp_error', P.plots, [6.4 5.2]);

R.Q7 = struct('KvPerK', KvPerK, 'K7', K7, 'poles', pk, 'ess_sim', e(end), 'step_metrics', m7);
