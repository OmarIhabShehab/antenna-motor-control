%% Q3 - Phase-variable state-space model of each dynamic subsystem
% Dynamic subsystems: power amplifier (1st order) and motor + load (2nd order).
% The potentiometers, preamplifier and gears are static gains (no states).

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();

fprintf('\n================ Q3: Phase-variable state-space models ================\n');

% ---- Power amplifier Ea/Vp = K1/(s+a)
[Aa, Ba, Ca, Da] = phase_variable_ss(p.K1, [1 p.a]);
fprintf('Power amplifier  Ea(s)/Vp(s) = %g/(s+%g)\n', p.K1, p.a);
fprintf('  A = %g,  B = %g,  C = %g,  D = %g\n', Aa, Ba, Ca, Da);

% ---- Motor and load Theta_m/Ea = Km/(s^2 + am s)
[Am, Bm, Cm, Dmm] = phase_variable_ss(p.Km, [1 p.am 0]);
fprintf('Motor and load   Theta_m(s)/Ea(s) = %.4f/(s^2 + %.4f s)\n', p.Km, p.am);
fprintf('  A = [%g %g; %g %g],  B = [%g; %g],  C = [%g %g],  D = %g\n', ...
        Am(1,1), Am(1,2), Am(2,1), Am(2,2), Bm(1), Bm(2), Cm(1), Cm(2), Dmm);

% ---- Check: the state-space models give back the original transfer functions
sysA = ss(Aa, Ba, Ca, Da);
sysM = ss(Am, Bm, Cm, Dmm);
t = (0:0.001:3)';
eA = max(abs(step(sysA, t) - step(p.Ga, t)));
eM = max(abs(step(sysM, t) - step(p.Gm, t)));
fprintf('Check (max step difference ss vs tf): amplifier %.2e, motor %.2e\n', eA, eM);

R.Q3 = struct('Aa', Aa, 'Ba', Ba, 'Ca', Ca, 'Am', Am, 'Bm', Bm, 'Cm', Cm, ...
              'errA', eA, 'errM', eM);
