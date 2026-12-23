%% Q2 - Transfer function parameters of each subsystem (Fig. 2-b)
% Computes Kpot, the power amplifier, the motor-and-load model with the
% load reflected to the motor shaft, and the gear ratio.

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();

fprintf('\n================ Q2: Subsystem transfer functions ================\n');
fprintf('Potentiometer      Kpot = V/(n*pi)          = %.4f V/rad\n', p.Kpot);
fprintf('Feedback pot gain  Kfb  = Kpot*N2/N3         = %.4f V/rad\n', p.Kfb);
fprintf('Preamplifier       K    = design variable\n');
fprintf('Power amplifier    Ga(s) = K1/(s+a)          = %g/(s+%g)\n', p.K1, p.a);
fprintf('Reflected inertia  Jm = Ja + JL(N1/N2)^2     = %.4f kg m^2\n', p.Jm);
fprintf('Reflected damping  Dm = Da + DL(N1/N2)^2     = %.4f N m s/rad\n', p.Dm);
fprintf('Motor gain         Km = Kt/(Ra Jm)           = %.4f\n', p.Km);
fprintf('Motor pole         am = (Dm + Kt Kb/Ra)/Jm   = %.4f rad/s\n', p.am);
fprintf('Motor and load     Gm(s) = Km/(s(s+am))      = %.4f/(s(s+%.4f))\n', p.Km, p.am);
fprintf('Gears              Kg = N1/N2                = %.4f\n', p.Kg);
fprintf('Open-loop TF       G(s) = Kpot*K*Ga*Gm*Kg    = %.4f K/(s(s+%.2f)(s+%g))\n', p.c, p.am, p.a);

R.Q2 = struct('Kpot', p.Kpot, 'K1', p.K1, 'a', p.a, 'Jm', p.Jm, 'Dm', p.Dm, ...
              'Km', p.Km, 'am', p.am, 'Kg', p.Kg, 'c', p.c);
