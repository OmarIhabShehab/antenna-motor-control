function R = step8_simulink_hw(P, runHardware)
%STEP8_SIMULINK_HW  Lab 4 set-up in Simulink (Arduino support package,
%   Connected IO): open-loop square wave and PI loop on the real motor.
%   runHardware = true runs both models (about 3 min including two IO
%   server uploads); false only re-plots the saved runs in data/.
if nargin < 1, P = bonus_params(); end
if nargin < 2, runHardware = false; end
fprintf('\n===== Step 8: Simulink with Connected IO (Lab 4 set-up) =====\n');
if runHardware
    build_lab4_hw_models(P);
    run_lab4_hw(P, 'OpenLoop');
    run_lab4_hw(P, 'PI', 18);
end
A = load(fullfile(P.data, 'simulink_OpenLoop.mat')); A = A.D;
B = load(fullfile(P.data, 'simulink_PI.mat'));       B = B.D;
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
V = A.V;

% ---- open loop: speed, filtered speed, real step time
hi = A.u > 200 & mod(A.t, P.olPeriod) > 3;              % steady part of the high window
R.olSpeed = mean(A.rpmReal(hi)); R.olSpeedNom = mean(A.rpm(hi)); R.olSketch = S.wmax_meas;
R.dtMean = mean(A.dtwall(2:end)); R.dtMin = min(A.dtwall(2:end)); R.dtMax = max(A.dtwall(2:end));
R.Ts = V.Ts; R.Tf = V.Tf;
fig = figure('Color','w','Position',[100 100 950 600]);
subplot(2,1,1);
plot(A.t, A.rpmReal, 'Color', [0 0.45 0.74], 'LineWidth', 1.1); hold on
plot(A.t, A.rpm1, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.6);
yline(S.wmax_meas, 'k:', 'sketch, PWM 255');
grid on; ylabel('speed [rpm]');
legend('\omega (encoder block)', sprintf('\\omega_f, filter G(z), T = %.1f s', V.Tf), 'Location', 'east');
title(sprintf('Simulink + Connected IO, open loop (Lab 4 diagram), T_s = %.1f s', V.Ts));
subplot(2,1,2);
stairs(A.t, A.u, 'LineWidth', 1.2); grid on; ylabel('PWM'); xlabel('time [s]'); ylim([-10 270]);
save_png(fig, P, 'step8_simulink_openloop');

% ---- PI loop
q = 60/(V.CPR*V.Ts);
M = edge_metrics(B.t, B.rpmReal, B.ref, max(0.02, q/max(B.ref)));
R.piTs = M.Ts; R.piOS = M.OS; R.piEss = abs(M.ess); R.piRef = max(B.ref);
R.Kp = V.Kp; R.Ki = V.Ki; R.KpSketch = V.KpSketch; R.KiSketch = V.KiSketch; R.uff = V.uffHi;
R.piDtMax = max(B.dtwall(2:end));
fig = figure('Color','w','Position',[100 100 950 600]);
subplot(2,1,1);
stairs(B.t, B.ref, 'k--', 'LineWidth', 1.2); hold on
plot(B.t, B.rpmReal, 'o-', 'MarkerSize', 3, 'LineWidth', 1.2, 'Color', [0 0.45 0.74]);
grid on; ylabel('speed [rpm]'); legend('reference', '\omega (encoder block)', 'Location', 'best');
title(sprintf('Simulink + Connected IO, PI (K_p = %.2f, K_i = %.1f, T_s = %.1f s): T_s = %.1f s, OS = %.1f %%', ...
    V.Kp, V.Ki, V.Ts, M.Ts, M.OS));
subplot(2,1,2);
stairs(B.t, B.u, 'LineWidth', 1.2); grid on; ylabel('u [PWM]'); xlabel('time [s]');
save_png(fig, P, 'step8_simulink_pi');

fig = figure('Color','w','Position',[100 100 800 320]);
plot(A.t(2:end), 1000*A.dtwall(2:end), '.-'); hold on; plot(B.t(2:end), 1000*B.dtwall(2:end), '.-');
yline(1000*V.Ts, 'k--'); grid on; xlabel('simulation time [s]'); ylabel('real step time [ms]');
legend('open loop', 'PI', 'nominal', 'Location', 'best');
title('Real time between steps (Simulation Pacing = 1)');
save_png(fig, P, 'step8_simulink_steptime');

fprintf('   open loop at PWM 255: %.1f rpm (sketch %.1f rpm); step time %.3f s (%.3f to %.3f)\n', ...
    R.olSpeed, R.olSketch, R.dtMean, R.dtMin, R.dtMax);
fprintf('   PI: Ts = %.2f s, OS = %.1f %%, ess = %.2f %%\n', R.piTs, R.piOS, R.piEss);
save(res_file(P, 'simulink_hw_results.mat'), 'R');

% pictures of the two block diagrams for the report
for m = {'Lab4_OpenLoop_HW', 'Lab4_PI_HW'}
    load_system(fullfile(P.root, 'simulink', [m{1} '.slx']));
    print(['-s' m{1}], '-dpng', '-r200', res_file(P, ['step8_diagram_' m{1} '.png']));
    close_system(m{1}, 0);
end
end
