%% Q4 - Open-loop angular velocity response (feedback broken)
% Input : step voltage at the power amplifier input, vp(t) = Vstep*u(t)
% Output: load angular velocity omega_o(t) = d(theta_o)/dt

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
s = tf('s');
Vstep = 1;                                   % 1 V step (response scales linearly)

fprintf('\n================ Q4: Open-loop velocity response ================\n');
% Omega_o(s)/Vp(s) = K1/(s+a) * Km/(s+am) * Kg
b0  = p.K1*p.Km*p.Kg;
Gw  = b0/((s + p.a)*(s + p.am));
den = [1 (p.a + p.am) p.a*p.am];

% ---- (a) prediction from the pole locations
tau = 1/p.am;
wss = b0/(p.a*p.am)*Vstep;
fprintf('(a) poles at -%g and -%.2f; ratio = %.1f -> first-order like response\n', p.a, p.am, p.a/p.am);
fprintf('    tau = 1/am = %.4f s, Ts ~ 4 tau = %.4f s, Tr ~ 2.2 tau = %.4f s\n', tau, 4*tau, 2.2*tau);
fprintf('    final value = K1 Km Kg/(a am) = %.5f rad/s per volt\n', wss);

% ---- (b) natural frequency and damping ratio
wn   = sqrt(den(3));
zeta = den(2)/(2*wn);
fprintf('(b) s^2 + %.2f s + %.2f :  wn = %.4f rad/s,  zeta = %.4f (overdamped)\n', den(2), den(3), wn, zeta);

% ---- (c) analytical expression by partial fractions
[res, pol] = residue(b0*Vstep, conv(den, [1 0]));
A0 = res(abs(pol) < 1e-9);
B0 = res(abs(pol + p.a)  < 1e-6);
C0 = res(abs(pol + p.am) < 1e-6);
fprintf('(c) omega_o(t) = %.5f + %.6f e^(-%g t) %+.5f e^(-%.2f t)  rad/s\n', A0, B0, p.a, C0, p.am);

% ---- (d) open-loop state and output equations, x = [omega_m; ea]
Aol = [-p.am  p.Km;  0  -p.a];
Bol = [0; p.K1];
Col = [p.Kg 0];
Dol = 0;
sysOL = ss(Aol, Bol, Col, Dol);
fprintf('(d) x = [omega_m; ea]:  A = [%.2f %.2f; %g %g],  B = [%g; %g],  C = [%g %g],  D = 0\n', ...
        Aol(1,1), Aol(1,2), Aol(2,1), Aol(2,2), Bol(1), Bol(2), Col(1), Col(2));

% ---- (e) simulation
t  = (0:0.0005:5)';
w_tf = Vstep*step(Gw, t);
w_ss = Vstep*step(sysOL, t);
w_an = A0 + B0*exp(-p.a*t) + C0*exp(-p.am*t);
w_1st = wss*(1 - exp(-t/tau));               % first-order prediction of part (a)
m  = step_metrics(t, w_tf, wss);
fprintf('(e) simulation: final %.5f rad/s, Tr = %.4f s, Ts(2%%) = %.4f s\n', m.yfinal, m.Tr, m.Ts);
fprintf('    max |tf - analytical| = %.2e, max |tf - state space| = %.2e\n', ...
        max(abs(w_tf - w_an)), max(abs(w_tf - w_ss)));
fprintf('    max |tf - first-order prediction| = %.2e rad/s\n', max(abs(w_tf - w_1st)));

f = new_fig();
plot(t, w_tf, 'b-', 'LineWidth', 1.8); hold on
plot(t(1:400:end), w_an(1:400:end), 'ko', 'MarkerSize', 5, 'LineWidth', 1.0);
plot(t, w_1st, 'r--', 'LineWidth', 1.2);
plot([0 5], [wss wss], 'k:', 'LineWidth', 1.0);
plot([m.Ts m.Ts], [0 wss], 'm:', 'LineWidth', 1.0);
hold off
xlabel('Time (s)'); ylabel('\omega_o (rad/s)');
title('Open-loop load velocity, 1 V step input');
hl = legend('MATLAB step response', 'Analytical expression (Q4c)', ...
       'First-order prediction (Q4a)', 'Final value 0.1081 rad/s', ...
       sprintf('T_s = %.2f s (2%%)', m.Ts), 'Location', 'southeast');
set(hl, 'FontSize', 8);
ylim([0 0.12]);
save_fig(f, 'Q4e_open_loop_velocity', P.plots);

R.Q4 = struct('tau', tau, 'wss', wss, 'wn', wn, 'zeta', zeta, 'A0', A0, 'B0', B0, 'C0', C0, ...
              'A', Aol, 'B', Bol, 'C', Col, 'metrics', m, ...
              'err_analytical', max(abs(w_tf - w_an)), 'err_ss', max(abs(w_tf - w_ss)));
