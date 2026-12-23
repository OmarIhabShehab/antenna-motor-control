function step2c_oppoint_record(P)
%STEP2C_OPPOINT_RECORD  Small open-loop steps around the 70 % operating point.
%   PWM steps between the levels that give about 55 % and 85 % of wmax
%   (found from the static map). The motor stays driven the whole time, so
%   these steps show the local gain and time constant at the operating point.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 2c: open-loop steps around the operating point =====\n');
M = load(res_file(P, 'static_map.mat')); M = M.M;
wmax = M.rpm(end);
[r, k] = unique(M.rpm); p = M.pwm(k);
lo = round(interp1(r, p, (P.refRatio - 0.15)*wmax));
hi = round(interp1(r, p, (P.refRatio + 0.15)*wmax));
fprintf('   PWM %d <-> %d (about %.0f and %.0f rpm)\n', lo, hi, (P.refRatio-0.15)*wmax, (P.refRatio+0.15)*wmax);
cmd = struct('mode','O','hi',hi,'lo',lo,'period',2,'high',1,'dir',1,'dur',10);
D = get_run(P, cmd, 'openloop_oppoint');

fig = figure('Color','w','Position',[100 100 900 420]);
yyaxis left;  plot(D.t, D.rpm, 'LineWidth', 1); ylabel('speed [rpm]');
yyaxis right; stairs(D.t, D.u, 'LineWidth', 1.2); ylabel('PWM');
grid on; xlabel('time [s]'); title(sprintf('Open-loop steps PWM %d \\leftrightarrow %d around the operating point', lo, hi));
save_png(fig, P, 'step2c_openloop_oppoint');
end
