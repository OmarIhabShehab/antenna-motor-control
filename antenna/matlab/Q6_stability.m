%% Q6 - Range of preamplifier gain K for stability (Routh-Hurwitz)
% Characteristic equation: s^3 + (a+am) s^2 + a*am s + c*K = 0

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
s = tf('s');

fprintf('\n================ Q6: Stability range ================\n');
a2 = p.a + p.am;  a1 = p.a*p.am;
fprintf('Routh table:\n');
fprintf('  s^3 | 1                          %.2f\n', a1);
fprintf('  s^2 | %.2f                     %.4f K\n', a2, p.c);
fprintf('  s^1 | (%.2f - %.4f K)/%.2f    0\n', a2*a1, p.c, a2);
fprintf('  s^0 | %.4f K\n', p.c);
Kmax = a2*a1/p.c;
w0   = sqrt(a1);
fprintf('Stable for 0 < K < %.4f; at K = Kmax the poles are at s = +/- j%.4f rad/s\n', Kmax, w0);

% ---- numerical check with the closed-loop poles
Ktest = [0.5 0.999 1.001 1.1]*Kmax;
for k = 1:numel(Ktest)
    pk = roots([1 a2 a1 p.c*Ktest(k)]);
    fprintf('  K = %8.2f : max real part of poles = %+.5f\n', Ktest(k), max(real(pk)));
end

% ---- root locus (full view) with the j-omega crossing
Kv = [linspace(0, 1, 200) logspace(0, 4.6, 3000)];
RL = rlocus_branches(p.c, [1 a2 a1 0], Kv);
f = new_fig();
plot(real(RL.'), imag(RL.'), 'b-', 'LineWidth', 1.3); hold on
plot([0 -p.am -p.a], [0 0 0], 'kx', 'MarkerSize', 9, 'LineWidth', 1.6);
plot([0 0], [w0 -w0], 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 5);
sigA = (0 - p.am - p.a)/3;
La = 200;                                   % length of the drawn asymptotes
plot([sigA sigA + La*cosd(60)], [0 La*sind(60)], 'k--', 'LineWidth', 0.8);
plot([sigA sigA + La*cosd(60)], [0 -La*sind(60)], 'k--', 'LineWidth', 0.8);
hold off
axis([-210 60 -130 130]);
xlabel('Real axis (s^{-1})'); ylabel('Imaginary axis (s^{-1})');
title('Root locus of G(s) = 76.39K/(s(s+1.48)(s+150))');
text(-6, w0 + 12, sprintf('j%.2f at K = %.1f', w0, Kmax), 'FontSize', 8, 'HorizontalAlignment', 'right');
text(sigA - 45, -16, sprintf('\\sigma_a = %.2f', sigA), 'FontSize', 8);
save_fig(f, 'Q6_root_locus_full', P.plots);

% ---- step responses below, at and above the limit
t = (0:0.001:4)';
f = new_fig();
Ks = [0.5 1 1.1]*Kmax;  sty = {'b-', 'k-', 'r-'};
hold on
for k = 1:3
    yk = step(feedback(p.c*Ks(k)/(s*(s + p.am)*(s + p.a)), 1), t);
    plot(t, yk, sty{k}, 'LineWidth', 1.0);
end
hold off; box on
ylim([-1.5 4.5]);
xlabel('Time (s)'); ylabel('\theta_o (rad)');
title('Step responses near the stability limit');
hl = legend(sprintf('K = %.0f (0.5 K_{max}), stable', Ks(1)), ...
       sprintf('K = %.1f (K_{max}), marginal', Ks(2)), ...
       sprintf('K = %.0f (1.1 K_{max}), unstable', Ks(3)), 'Location', 'northwest');
set(hl, 'FontSize', 8);
save_fig(f, 'Q6_stability_step_test', P.plots);

R.Q6 = struct('Kmax', Kmax, 'w0', w0, 'sigma_a', sigA);
