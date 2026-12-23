%% Q5 - Closed-loop transfer function and transient response
% (a) closed-loop TF theta_o/theta_i of the full model
% (b) power amplifier replaced by unit gain, K = 1000: Tp, %OS, Ts
% (c) simplified model: K for 10 % overshoot

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
s = tf('s');

fprintf('\n================ Q5: Closed-loop response ================\n');
% ---- (a)
fprintf('(a) T(s) = %.4f K / (s^3 + %.2f s^2 + %.2f s + %.4f K)\n', p.c, p.a + p.am, p.a*p.am, p.c);

% ---- (b) simplified second-order model
K = 1000;
G2 = p.c2*K/(s*(s + p.am));
T2 = feedback(G2, 1);
wn   = sqrt(p.c2*K);
zeta = p.am/(2*wn);
OS = 100*exp(-zeta*pi/sqrt(1 - zeta^2));
Tp = pi/(wn*sqrt(1 - zeta^2));
Ts = 4/(zeta*wn);
t  = (0:0.0005:8)';
y2 = step(T2, t);
mb = step_metrics(t, y2, 1);
fprintf('(b) G2(s) = %.4f K/(s(s+%.2f)); K = %d -> T(s) = %.2f/(s^2 + %.2f s + %.2f)\n', ...
        p.c2, p.am, K, p.c2*K, p.am, p.c2*K);
fprintf('    wn = %.4f rad/s, zeta = %.5f\n', wn, zeta);
fprintf('    formulas  : Tp = %.4f s, OS = %.2f %%, Ts = %.4f s\n', Tp, OS, Ts);
fprintf('    simulation: Tp = %.4f s, OS = %.2f %%, Ts = %.4f s\n', mb.Tp, mb.OS, mb.Ts);
Tfull = feedback(p.c*K/(s*(s + p.am)*(s + p.a)), 1);
pf = pole(Tfull);
fprintf('    full 3rd-order model at K = %d: poles = %s -> ', K, mat2str(pf.', 4));
if any(real(pf) > 0), fprintf('UNSTABLE\n'); else, fprintf('stable\n'); end

f = new_fig();
h1 = plot(t, y2, 'b-', 'LineWidth', 1.0); hold on
env = 1 + exp(-zeta*wn*t);
h2 = plot(t, env, 'r--', 'LineWidth', 1.0);
plot(t, 2 - env, 'r--', 'LineWidth', 1.0);
h3 = plot([0 8], [1.02 1.02], 'k:', 'LineWidth', 0.8);
plot([0 8], [0.98 0.98], 'k:', 'LineWidth', 0.8);
h4 = plot(mb.Tp, max(y2), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4);
hold off
xlim([0 8]); ylim([0 2]);
xlabel('Time (s)'); ylabel('\theta_o (rad)');
title('Simplified model, K = 1000, unit step input');
hl = legend([h1 h2 h3 h4], {'\theta_o(t)', 'Envelope 1 \pm e^{-\zeta\omega_n t}', '\pm2% band', ...
       sprintf('Peak: T_p = %.3f s, %%OS = %.1f%%', mb.Tp, mb.OS)}, 'Location', 'northeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q5b_simplified_K1000', P.plots);

% ---- (c) K for 10 % overshoot (simplified model)
z10  = zeta_from_OS(10);
wn10 = p.am/(2*z10);
K10  = wn10^2/p.c2;
T2c  = feedback(p.c2*K10/(s*(s + p.am)), 1);
Tfc  = feedback(p.c*K10/(s*(s + p.am)*(s + p.a)), 1);
tc   = (0:0.001:12)';
yc2  = step(T2c, tc);  yf = step(Tfc, tc);
mc2  = step_metrics(tc, yc2, 1);  mcf = step_metrics(tc, yf, 1);
fprintf('(c) zeta = %.4f, wn = %.4f rad/s, K = %.4f\n', z10, wn10, K10);
fprintf('    simplified model: OS = %.2f %%, Tp = %.3f s, Ts = %.3f s\n', mc2.OS, mc2.Tp, mc2.Ts);
fprintf('    full model      : OS = %.2f %%, Tp = %.3f s, Ts = %.3f s\n', mcf.OS, mcf.Tp, mcf.Ts);

f = new_fig();
plot(tc, yc2, 'b-', tc, yf, 'r--'); hold on
plot([0 12], [1.1 1.1], 'k:', 'LineWidth', 0.8); hold off
xlabel('Time (s)'); ylabel('\theta_o (rad)');
title(sprintf('Step response with K = %.3f', K10));
hl = legend(sprintf('Simplified model (%%OS = %.2f%%)', mc2.OS), ...
       sprintf('Full model (%%OS = %.2f%%)', mcf.OS), '10% overshoot level', ...
       'Location', 'southeast');
set(hl, 'FontSize', 8);
ylim([0 1.2]);
save_fig(f, 'Q5c_K_for_10pct_OS', P.plots);

R.Q5 = struct('K', K, 'wn', wn, 'zeta', zeta, 'Tp', Tp, 'OS', OS, 'Ts', Ts, 'sim_b', mb, ...
              'poles_full_K1000', pf, 'z10', z10, 'wn10', wn10, 'K10', K10, ...
              'sim_c_simplified', mc2, 'sim_c_full', mcf);
