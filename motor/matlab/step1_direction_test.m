function step1_direction_test(P)
%STEP1_DIRECTION_TEST  Run the motor forward then reverse using IN1/IN2.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 1: forward / reverse test =====\n');
cmd = struct('mode','O','hi',200,'lo',200,'period',1,'high',1,'dur',4);
cmd.dir = 1; F = get_run(P, cmd, 'dir_forward');
cmd.dir = 0; R = get_run(P, cmd, 'dir_reverse');
if P.demo, R.rpm = -R.rpm; end            % the demo model has no direction

fig = figure('Color','w','Position',[100 100 800 350]);
plot(F.t, F.rpm, 'LineWidth', 1.2); hold on
plot(R.t, R.rpm, 'LineWidth', 1.2); yline(0,'k:');
grid on; xlabel('time [s]'); ylabel('speed [rpm]');
legend('forward (IN1 = H, IN2 = L)', 'reverse (IN1 = L, IN2 = H)', 'Location','best');
title('Direction test at PWM = 200');
save_png(fig, P, 'step1_direction_test');

mf = mean(F.rpm(end-20:end)); mr = mean(R.rpm(end-20:end));
fprintf('Forward speed %.1f rpm, reverse speed %.1f rpm\n', mf, mr);
if mf < 0
    fprintf('Forward speed is negative: set P.encSign = -1 in bonus_params.m (or swap yellow/green).\n');
end
end
