%% Q9b - Lag-lead design with sisotool (Control System Designer)
% 1) In MATLAB (with a desktop), the script opens sisotool with the plant
%    seen by the controller, Gloop(s) = Kpot*P(s), and the hand-designed
%    compensator from Q9a as the starting point.
% 2) Inside sisotool: add the design requirements (25 % overshoot,
%    2 s settling time), then move the lead pole, the lag zero/pole and the
%    gain on the root locus until the step response meets all limits.
%    Kv is read from the loop gain (see README / report, Section 9b).
% 3) The final compensator from that tuning is stored in
%    compensator_designs.m (D.refined). This script evaluates it, plots the
%    compensated root locus and the Bode diagram, and compares it with the
%    hand design.
% sisotool is a MATLAB GUI. In GNU Octave the GUI part is skipped and only
% the numerical evaluation runs.

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
D = compensator_designs(p);
s = tf('s');

OPEN_SISOTOOL = true;          % set false to skip the GUI
isOctave = exist('OCTAVE_VERSION', 'builtin') > 0;
if OPEN_SISOTOOL && ~isOctave && usejava('desktop') && exist('sisotool', 'file')
    Gloop = p.Gloop;           %#ok<NASGU>  plant for sisotool (unity feedback)
    C0    = D.hand.C;          %#ok<NASGU>  starting compensator
    sisotool({'rlocus', 'bode'}, p.Gloop, D.hand.C);
    fprintf('sisotool opened with Gloop = Kpot*P(s) and C = hand design.\n');
end

fprintf('\n================ Q9b: Refined design (sisotool) ================\n');
F = D.refined;
fprintf('Gc(s) = %.2f (s+%.2f)(s+%.2f) / ((s+%.2f)(s+%.4f))\n', F.K, F.zc, F.zl, F.pc, F.pl);

t  = (0:0.0005:15)';
rh = loop_responses(p, D.hand.C, t, 1);
rf = loop_responses(p, F.C, t, 1);
[K8, sp8] = find_zeta_gain(p, D.spec.zeta);
ru = loop_responses(p, K8*tf(1, 1), t, 1);

[GMh, PMh, Wgh, Wph] = margin(rh.L);
[GMf, PMf, Wgf, Wpf] = margin(rf.L);
fprintf('                 OS(%%)   Tp(s)   Ts(s)   Tr(s)    Kv      PM(deg)  GM(dB)\n');
fprintf('Uncompensated  %7.2f %7.3f %7.3f %7.3f %7.3f\n', ru.m.OS, ru.m.Tp, ru.m.Ts, ru.m.Tr, ru.Kv);
fprintf('Hand design    %7.2f %7.3f %7.3f %7.3f %7.3f %8.2f %8.2f\n', rh.m.OS, rh.m.Tp, rh.m.Ts, rh.m.Tr, rh.Kv, PMh, 20*log10(GMh));
fprintf('sisotool design%7.2f %7.3f %7.3f %7.3f %7.3f %8.2f %8.2f\n', rf.m.OS, rf.m.Tp, rf.m.Ts, rf.m.Tr, rf.Kv, PMf, 20*log10(GMf));
fprintf('Closed-loop poles (sisotool design): %s\n', mat2str(rf.poles.', 4));
fprintf('Closed-loop zeros (sisotool design): %s\n', mat2str(zero(rf.T).', 4));

% ---- compensated root locus with the design region (refined design)
[nC, dC] = tfdata(F.C/F.K, 'v');
numL = conv(nC, p.c);
denL = conv(dC, [1 (p.a + p.am) p.a*p.am 0]);
Kv   = [linspace(0, 1, 300) logspace(0, 2.3, 2500)];
RL   = rlocus_branches(numL, denL, Kv);
pcl  = rf.poles;
zeta = D.spec.zeta;
f = new_fig();
h1 = plot(real(RL.'), imag(RL.'), 'b-', 'LineWidth', 1.2); hold on
r  = [0 8];
h2 = plot(-r*zeta, r*sqrt(1 - zeta^2), 'r--', 'LineWidth', 1.0);
plot(-r*zeta, -r*sqrt(1 - zeta^2), 'r--', 'LineWidth', 1.0);
h3 = plot([-2 -2], [-8 8], 'm-.', 'LineWidth', 1.0);
h4 = plot([0 -p.am -F.pc -F.pl], [0 0 0 0], 'kx', 'MarkerSize', 9, 'LineWidth', 1.6);
h5 = plot([-F.zc -F.zl], [0 0], 'ko', 'MarkerSize', 7, 'LineWidth', 1.3);
h6 = plot(real(pcl), imag(pcl), 'ks', 'MarkerFaceColor', [0 0.6 0], 'MarkerSize', 7);
hold off
axis([-6 1 -7 7]);
xlabel('Real axis (s^{-1})'); ylabel('Imaginary axis (s^{-1})');
title('Root locus with lag-lead compensator');
hl = legend([h1(1) h2 h3 h4 h5 h6], {'Root locus', '25% OS line', 'T_s = 2 s line', ...
       'Open-loop poles', 'Zeros', sprintf('CL poles, K = %g', F.K)}, 'Location', 'eastoutside');
set(hl, 'FontSize', 8);
save_fig(f, 'Q9b_root_locus_compensated', P.plots, [6.8 4.0]);

% ---- Bode diagram of the loop gain (refined design)
w = logspace(-3, 3, 600)';
[magF, phF] = bode(rf.L, w);   magF = squeeze(magF);  phF = squeeze(phF);
[magU, phU] = bode(ru.L, w);   magU = squeeze(magU);  phU = squeeze(phU);
f = new_fig();
subplot(2, 1, 1); set(gca, 'Position', [0.14 0.56 0.81 0.33]);
semilogx(w, 20*log10(magU), 'k--', w, 20*log10(magF), 'b-'); hold on
semilogx([1e-3 1e3], [0 0], 'k:', 'LineWidth', 0.8); hold off
ylabel('Magnitude (dB)'); xlim([1e-3 1e3]);
title(sprintf('Loop gain: PM = %.1f deg, GM = %.1f dB', PMf, 20*log10(GMf)));
hl = legend(sprintf('Uncompensated, K = %.2f', K8), 'Lag-lead compensated', 'Location', 'southwest');
set(hl, 'FontSize', 8);
subplot(2, 1, 2); set(gca, 'Position', [0.14 0.13 0.81 0.33]);
semilogx(w, phU, 'k--', w, phF, 'b-'); hold on
semilogx([1e-3 1e3], [-180 -180], 'k:', 'LineWidth', 0.8); hold off
xlabel('Frequency (rad/s)'); ylabel('Phase (deg)'); xlim([1e-3 1e3]); ylim([-280 -60]);
save_fig(f, 'Q9b_bode_loop', P.plots, [6.4 5.2]);

R.Q9b = struct('design', rmfield(F, 'C'), 'metrics_hand', rh.m, 'metrics_refined', rf.m, ...
               'metrics_uncomp', ru.m, 'Kv_hand', rh.Kv, 'Kv_refined', rf.Kv, 'Kv_uncomp', ru.Kv, ...
               'PM_hand', PMh, 'GM_hand_dB', 20*log10(GMh), 'Wcp_hand', Wph, 'Wcg_hand', Wgh, ...
               'PM_refined', PMf, 'GM_refined_dB', 20*log10(GMf), 'Wcp_refined', Wpf, 'Wcg_refined', Wgf, ...
               'poles_refined', rf.poles, 'zeros_refined', zero(rf.T));
