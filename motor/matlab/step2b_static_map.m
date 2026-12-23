function M = step2b_static_map(P)
%STEP2B_STATIC_MAP  Steady-state speed for constant PWM levels.
%   Shows the dead zone at low PWM and how the speed curve flattens near
%   PWM 255. The slope of this curve is the local gain the PI really sees.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 2b: static speed-PWM map =====\n');
lv = [30 40 50 60 70 80 90 100 120 140 160 190 220 255];
w  = zeros(size(lv));
for i = 1:numel(lv)
    cmd = struct('mode','O','hi',lv(i),'lo',lv(i),'period',1,'high',1,'dir',1,'dur',1.5);
    D = get_run(P, cmd, sprintf('map_pwm%03d', lv(i)));
    w(i) = mean(D.rpm(D.t > 0.8));
    fprintf('   PWM %3d -> %6.1f rpm\n', lv(i), w(i));
end
M.pwm = lv; M.rpm = w;
save(res_file(P, 'static_map.mat'), 'M');

fig = figure('Color','w','Position',[100 100 800 420]);
plot(lv, w, 'o-', 'LineWidth', 1.4); hold on
plot([0 255], [0 255]*w(end)/255, '--', 'LineWidth', 1.1);
grid on; xlabel('PWM'); ylabel('steady-state speed [rpm]'); xlim([0 260]);
legend('measured', 'straight line through PWM 255 (linear model)', 'Location', 'southeast');
title('Static characteristic of motor + L298N');
save_png(fig, P, 'step2b_static_map');
end
