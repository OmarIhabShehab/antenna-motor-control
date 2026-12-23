function step2_openloop_record(P)
%STEP2_OPENLOOP_RECORD  Open-loop square-wave PWM (0 <-> 255), as in Lab 4.
%   The data is used by step 3 (filter), step 4 (identification) and gives
%   the open-loop maximum speed and settling time for the PI design.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 2: open-loop square-wave record =====\n');
cmd = struct('mode','O','hi',P.pwmMax,'lo',0,'period',P.olPeriod, ...
             'high',P.olHigh,'dir',1,'dur',P.olCycles*P.olPeriod);
D = get_run(P, cmd, 'openloop_square');

fig = figure('Color','w','Position',[100 100 900 450]);
yyaxis left;  plot(D.t, D.rpm, 'LineWidth', 1); ylabel('speed [rpm]');
yyaxis right; stairs(D.t, D.u, 'LineWidth', 1.2); ylabel('PWM'); ylim([-10 270]);
grid on; xlabel('time [s]'); title('Open-loop response to a 0/255 PWM square wave');
save_png(fig, P, 'step2_openloop_square');
end
