%% Q8 - Root locus: preamplifier gain for 25 % overshoot

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
s = tf('s');

fprintf('\n================ Q8: Root locus design for 25 %% OS ================\n');
denOL = [1 (p.a + p.am) p.a*p.am 0];

% ---- root-locus sketch data
sigA = (0 - p.am - p.a)/3;
bp   = roots(polyder(denOL));                  % dK/ds = 0 -> breakaway candidates
bp   = bp(bp > -p.am & bp < 0);
Kbp  = -polyval(denOL, bp)/p.c;
fprintf('Asymptotes: centroid %.3f, angles 60, 180, 300 deg\n', sigA);
fprintf('Breakaway point s = %.4f at K = %.4f\n', bp, Kbp);

% ---- point on the 25 % overshoot line
zeta = zeta_from_OS(25);
[K8, sp] = find_zeta_gain(p, zeta);
fprintf('zeta = %.4f (line at %.2f deg from the negative real axis)\n', zeta, acosd(zeta));
fprintf('Root locus crosses the zeta line at s = %.4f +/- j%.4f\n', real(sp), imag(sp));
fprintf('Gain from magnitude condition: K = %.4f\n', K8);

T8 = feedback(p.c*K8/(s*(s + p.am)*(s + p.a)), 1);
pk = pole(T8);
fprintf('Closed-loop poles: %s\n', mat2str(pk.', 5));
wn = abs(sp);
Tp_th = pi/imag(sp);  Ts_th = 4/abs(real(sp));
t  = (0:0.0005:10)';
y  = step(T8, t);
m8 = step_metrics(t, y, 1);
fprintf('2nd-order estimate: Tp = %.4f s, Ts = %.4f s, OS = 25 %%\n', Tp_th, Ts_th);
fprintf('Simulation        : Tp = %.4f s, Ts = %.4f s, OS = %.2f %%, Tr = %.4f s\n', m8.Tp, m8.Ts, m8.OS, m8.Tr);
Kv8 = p.c*K8/(p.a*p.am);
fprintf('Velocity constant at this gain: Kv = %.4f (ramp error %.4f)\n', Kv8, 1/Kv8);

% ---- zoomed root locus with the zeta line
Kv = [linspace(0, 1, 400) logspace(0, 2, 1500)];
RL = rlocus_branches(p.c, denOL, Kv);
f = new_fig();
h1 = plot(real(RL.'), imag(RL.'), 'b-', 'LineWidth', 1.3); hold on
h2 = plot([0 -p.am], [0 0], 'kx', 'MarkerSize', 9, 'LineWidth', 1.6);
r  = linspace(0, 5, 2);
h3 = plot(-r*zeta, r*sqrt(1 - zeta^2), 'r--', 'LineWidth', 1.0);
plot(-r*zeta, -r*sqrt(1 - zeta^2), 'r--', 'LineWidth', 1.0);
h4 = plot(real(sp)*[1 1], imag(sp)*[1 -1], 'ko', 'MarkerFaceColor', [0 0.6 0], 'MarkerSize', 6);
hold off
axis([-3.5 2.5 -4 4]);
xlabel('Real axis (s^{-1})'); ylabel('Imaginary axis (s^{-1})');
title('Root locus near the origin, 25% OS line');
hl = legend([h1(1) h2 h3 h4], {'Root locus', 'Open-loop poles', ...
       sprintf('\\zeta = %.3f line', zeta), sprintf('K = %.3f', K8)}, 'Location', 'northeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q8_root_locus_zoom', P.plots);

f = new_fig();
plot(t, y, 'b-'); hold on
plot([0 10], [1.25 1.25], 'r:', 'LineWidth', 1.0);
plot([0 10], [1.02 1.02], 'k:', [0 10], [0.98 0.98], 'k:', 'LineWidth', 0.8);
hold off
xlabel('Time (s)'); ylabel('\theta_o (rad)');
title(sprintf('Step response, K = %.3f (%%OS %.1f%%, T_s %.2f s)', K8, m8.OS, m8.Ts));
hl = legend('\theta_o(t)', '25% overshoot level', '\pm2% band', 'Location', 'southeast');
set(hl, 'FontSize', 8);
ylim([0 1.4]);
save_fig(f, 'Q8_step_response', P.plots);

R.Q8 = struct('zeta', zeta, 'sp', sp, 'K8', K8, 'poles', pk, 'Tp_th', Tp_th, 'Ts_th', Ts_th, ...
              'metrics', m8, 'Kv', Kv8, 'sigma_a', sigA, 'breakaway', bp, 'Kbreak', Kbp, 'wn', wn);
