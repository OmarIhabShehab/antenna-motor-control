%% Q9c - Closed-loop simulation: set point, control signal and output
% Set point: step of 1 rad in the desired azimuth angle theta_i.
% Control signal: u(t) = vp(t), the compensator output that drives the
% power amplifier. The armature voltage ea(t) is also computed.

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
D = compensator_designs(p);

fprintf('\n================ Q9c: Closed-loop simulation ================\n');
theta_ref = 1;                              % rad
t  = (0:0.0005:6)';
rh = loop_responses(p, D.hand.C, t, theta_ref);
rf = loop_responses(p, D.refined.C, t, theta_ref);
[K8, ~] = find_zeta_gain(p, D.spec.zeta);
ru = loop_responses(p, K8*tf(1, 1), t, theta_ref);

fprintf('Final design: OS = %.2f %%, Tp = %.3f s, Ts = %.3f s, Tr = %.3f s\n', rf.m.OS, rf.m.Tp, rf.m.Ts, rf.m.Tr);
fprintf('Control signal vp: initial %.2f V, max |vp| = %.2f V, final %.4f V\n', rf.u(2), max(abs(rf.u)), rf.u(end));
fprintf('Armature voltage ea: max |ea| = %.2f V\n', max(abs(rf.ea)));
fprintf('Hand design: max |vp| = %.2f V, max |ea| = %.2f V\n', max(abs(rh.u)), max(abs(rh.ea)));
fprintf('Uncompensated (K = %.3f): max |vp| = %.2f V\n', K8, max(abs(ru.u)));

% ---- Figure 1: set point, output and control signal (final design)
f = new_fig();
subplot(2, 1, 1); set(gca, 'Position', [0.14 0.56 0.81 0.33]);
h1 = plot(t, rf.r, 'k--', t, rf.y, 'b-', t, rh.y, 'r:'); hold on
plot([0 6], theta_ref*[1.25 1.25], 'Color', [0.5 0.5 0.5], 'LineStyle', ':', 'LineWidth', 0.8);
plot([2 2], [0 1.4], 'Color', [0.5 0.5 0.5], 'LineStyle', '-.', 'LineWidth', 0.8); hold off
ylabel('Angle (rad)'); ylim([0 1.4]);
title('Set point, output and control signal (unit step)');
hl = legend(h1, {'Set point \theta_i', 'Output \theta_o, final design', 'Output \theta_o, hand design'}, ...
       'Location', 'southeast');
set(hl, 'FontSize', 8);
subplot(2, 1, 2); set(gca, 'Position', [0.14 0.13 0.81 0.33]);
plot(t, rf.u, 'b-', t, rf.ea, 'm--');
xlabel('Time (s)'); ylabel('Voltage (V)');
hl = legend('Control signal v_p(t)', 'Armature voltage e_a(t)', 'Location', 'northeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q9c_setpoint_control_output', P.plots, [6.4 5.4]);

% ---- Figure 2: zoom of the control signal (first 0.3 s)
f = new_fig();
plot(t, rf.u, 'b-', t, rf.ea, 'm--', t, ru.u, 'k:');
xlim([0 0.3]); ylim([-80 150]);
xlabel('Time (s)'); ylabel('Voltage (V)');
title('Control effort during the first 0.3 s');
hl = legend('v_p(t), lag-lead', 'e_a(t), lag-lead', ...
       sprintf('v_p(t), uncompensated K = %.2f', K8), 'Location', 'southwest');
set(hl, 'FontSize', 8);
save_fig(f, 'Q9c_control_signal_zoom', P.plots);

% ---- Figure 3: comparison of step responses
f = new_fig();
plot(t, ru.y, 'k--', t, rh.y, 'r-', t, rf.y, 'b-');
xlabel('Time (s)'); ylabel('\theta_o (rad)'); ylim([0 1.4]);
title('Step response before and after compensation');
hl = legend(sprintf('Uncompensated, K = %.2f', K8), 'Hand lag-lead (9a)', ...
       'sisotool lag-lead (9b)', 'Location', 'southeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q9_step_comparison', P.plots);

% ---- Figure 4: ramp test of Kv = 20
tr = (0:0.002:150)';          % long window: the lag pole gives a slow tail (tau ~ 20 s)
yr_f = lsim(rf.T, tr, tr);  yr_u = lsim(ru.T, tr, tr);
er_f = tr - yr_f;  er_u = tr - yr_u;
fprintf('Ramp error at t = 150 s: compensated %.4f rad (1/Kv = %.4f), uncompensated %.4f rad (1/Kv = %.4f)\n', ...
        er_f(end), 1/rf.Kv, er_u(end), 1/ru.Kv);
fprintf('Compensated ramp error at t = 20, 40, 80 s: %.4f, %.4f, %.4f rad\n', ...
        interp1(tr, er_f, [20 40 80]));
f = new_fig();
plot(tr, er_u, 'k--', tr, er_f, 'b-'); hold on
plot([0 150], [0.05 0.05], 'r:', 'LineWidth', 1.0); hold off
xlabel('Time (s)'); ylabel('Ramp error e(t) (rad)'); ylim([0 0.6]); xlim([0 150]);
title('Unit-ramp tracking error (K_v check)');
hl = legend(sprintf('Uncompensated, K_v = %.2f', ru.Kv), sprintf('Lag-lead, K_v = %.2f', rf.Kv), ...
       'Required 1/K_v = 0.05 rad', 'Location', 'northeast');
set(hl, 'FontSize', 8);
save_fig(f, 'Q9_ramp_error_Kv', P.plots);

% ---- save numerical results of the final design as CSV
csvFile = fullfile(P.perf, 'Q9c_closed_loop_response.csv');
fid = fopen(csvFile, 'w');
fprintf(fid, 'time_s,setpoint_rad,theta_o_rad,vp_V,ea_V\n');
idx = 1:20:numel(t);
fprintf(fid, '%.4f,%.4f,%.6f,%.6f,%.6f\n', [t(idx) rf.r(idx) rf.y(idx) rf.u(idx) rf.ea(idx)].');
fclose(fid);
fprintf('   data saved: %s\n', csvFile);

R.Q9c = struct('theta_ref', theta_ref, 'metrics_refined', rf.m, 'metrics_hand', rh.m, ...
               'u0', rf.u(2), 'umax', max(abs(rf.u)), 'eamax', max(abs(rf.ea)), ...
               'umax_hand', max(abs(rh.u)), 'umax_uncomp', max(abs(ru.u)), ...
               'ramp_err_refined', er_f(end), 'ramp_err_uncomp', er_u(end), ...
               'ramp_err_refined_20_40_80', interp1(tr, er_f, [20 40 80]));
