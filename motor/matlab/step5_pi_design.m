function C = step5_pi_design(P)
%STEP5_PI_DESIGN  PI design on the first-order model G(s) = K/(tau s + 1).
%
%   C(s) = Kp + Ki/s = Kp (s + Ki/Kp)/s.  Put the PI zero on the motor pole
%   (Ki/Kp = 1/tau). The loop becomes L(s) = Kp K/(tau s), so
%       T(s) = 1/(tau_c s + 1),   tau_c = tau/(Kp K).
%   Requirement: Ts_cl = 0.8 Ts_ol with Ts_ol = 4 tau
%       -> tau_c = 0.8 tau,  Kp = 1/(0.8 K),  Ki = Kp/tau
%   Discrete form (backward transformation 1/s -> T z/(z-1)):
%       C(z) = Kp + Ki T z/(z - 1)
%
%   The same gains are simulated in three variants (pi_variant.m):
%   A (PWM 0..255), Ab (+ reverse-drive braking), C (+ feedforward and
%   conditional integration), on the linear model and on the motor model
%   of plant_model.m. The anti-windup comparison uses variant A.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 5: PI controller design =====\n');
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
T = P.Ts; plant = plant_model(P, S); lin = struct('K', S.K, 'taus', S.tau);

[C.Kp, C.Ki] = pi_gains(S, P.tsRatio, 'large');
C.Ts_ol     = S.Ts_ol;
C.Ts_target = P.tsRatio*S.Ts_ol;
C.tau_c     = P.tsRatio*S.tau;
C.wmax      = S.wmax_meas;
C.ref       = P.refRatio*C.wmax;
C.Tf        = P.Tf;
C.Cs        = tf([C.Kp C.Ki], [1 0]);
C.Cz        = C.Kp + C.Ki*tf([T 0], [1 -1], T);
[nz, dz] = tfdata(C.Cz, 'v');
fprintf('   G(s) = %.4f/(%.4f s + 1), Ts_ol = %.3f s -> target Ts_cl = %.3f s, tau_c = %.4f s\n', ...
    S.K, S.tau, C.Ts_ol, C.Ts_target, C.tau_c);
fprintf('   Kp = %.4f PWM/rpm, Ki = %.3f PWM/(rpm s), C(z) = (%.4f z %+.4f)/(z %+.0f)\n', C.Kp, C.Ki, nz(1), nz(2), dz(2));
fprintf('   reference: 70 %% of wmax = 0.7 x %.1f = %.1f rpm\n', C.wmax, C.ref);
C.cont = stepinfo(feedback(C.Cs*S.G1, 1), 'SettlingTimeThreshold', 0.02);
fprintf('   continuous closed loop: Ts = %.3f s, OS = %.2f %%\n', C.cont.SettlingTime, C.cont.Overshoot);

vars = {'A','Ab','C'}; Dp = cell(1,3);
for i = 1:3
    cmd = pi_variant(P, S, P.refRatio, P.tsRatio, vars{i});
    Dl = arduino_sim(P, cmd, lin);  Dp{i} = arduino_sim(P, cmd, plant);
    C.simLin.(vars{i})   = edge_metrics(Dl.t, Dl.rpm, Dl.ref);
    C.simPlant.(vars{i}) = edge_metrics(Dp{i}.t, Dp{i}.rpm, Dp{i}.ref);
    fprintf('   variant %-2s: linear model Ts = %.3f s OS = %5.2f %% | motor model Ts = %.3f s OS = %5.2f %%\n', vars{i}, ...
        C.simLin.(vars{i}).Ts, C.simLin.(vars{i}).OS, C.simPlant.(vars{i}).Ts, C.simPlant.(vars{i}).OS);
end
C.uff = pi_variant(P, S, P.refRatio, P.tsRatio, 'C'); C.uff = C.uff.uffHi;

% anti-windup comparison (variant A, linear model)
cmd = pi_variant(P, S, P.refRatio, P.tsRatio, 'A');
cA = cmd; cA.aw = 'clamp'; DA = arduino_sim(P, cA, lin); DB = arduino_sim(P, cmd, lin);
C.simClamp = edge_metrics(DA.t, DA.rpm, DA.ref);
C.simLimit = edge_metrics(DB.t, DB.rpm, DB.ref);
fprintf('   anti-windup, clamping        : Ts = %.3f s, OS = %.2f %%\n', C.simClamp.Ts, C.simClamp.OS);
fprintf('   anti-windup, integrator limit: Ts = %.3f s, OS = %.2f %%\n', C.simLimit.Ts, C.simLimit.OS);

% figures
fig = figure('Color','w','Position',[100 100 950 600]);
k = Dp{1}.t >= P.sqPeriod - 0.05 & Dp{1}.t < P.sqPeriod + P.sqHigh + 0.6;
tt = Dp{1}.t(k) - P.sqPeriod;
subplot(2,1,1); stairs(tt, Dp{1}.ref(k), 'k--', 'LineWidth', 1.2); hold on
cl = lines(3); for i = 1:3, plot(tt, Dp{i}.rpm(k), 'LineWidth', 1.4, 'Color', cl(i,:)); end
grid on; ylabel('speed [rpm]'); xlim([-0.05 P.sqHigh + 0.6]);
legend('reference', sprintf('A (Ts = %.2f s)', C.simPlant.A.Ts), sprintf('Ab (Ts = %.2f s)', C.simPlant.Ab.Ts), ...
    sprintf('C (Ts = %.2f s)', C.simPlant.C.Ts), 'Location', 'northeast');
title('Simulation on the motor model (static curve + asymmetric lag)');
subplot(2,1,2);
for i = 1:3, stairs(tt, Dp{i}.u(k), 'LineWidth', 1.1, 'Color', cl(i,:)); hold on; end
yline(255, 'r:'); yline(0, 'k:'); grid on; xlabel('time after the rising edge [s]'); ylabel('u [PWM]');
xlim([-0.05 P.sqHigh + 0.6]); legend('A', 'Ab', 'C', 'Location', 'northeast');
save_png(fig, P, 'step5_pi_design_sim');

fig = figure('Color','w','Position',[100 100 950 550]);
k = DA.t < 0.5;
subplot(2,1,1); stairs(DA.t(k), DA.ref(k), 'k--', 'LineWidth', 1.2); hold on
cl = lines(2); plot(DA.t(k), DA.rpm(k), 'LineWidth', 1.4, 'Color', cl(1,:)); plot(DB.t(k), DB.rpm(k), 'LineWidth', 1.4, 'Color', cl(2,:));
grid on; ylabel('speed [rpm]');
legend('reference', sprintf('clamping (Ts = %.2f s)', C.simClamp.Ts), sprintf('integrator limit (Ts = %.2f s)', C.simLimit.Ts), 'Location', 'southeast');
title('Anti-windup comparison (simulation, linear model, 70 % reference)');
subplot(2,1,2); stairs(DA.t(k), DA.u(k), 'LineWidth', 1.2, 'Color', cl(1,:)); hold on; stairs(DB.t(k), DB.u(k), 'LineWidth', 1.2, 'Color', cl(2,:));
yline(255, 'r:'); grid on; xlabel('time [s]'); ylabel('u [PWM]'); legend('clamping', 'integrator limit', 'Location', 'east');
save_png(fig, P, 'step5_antiwindup');

save(res_file(P, 'pi_design.mat'), 'C');
end
