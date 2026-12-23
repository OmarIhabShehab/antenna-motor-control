%% Q9a - Lag-lead cascade compensator, hand calculation
% Requirements: 25 % overshoot, Ts = 2 s (2 % criterion), Kv = 20.
% The script repeats each hand-calculation step and then checks the
% design by simulation of the full third-order model.

thisDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisDir, 'Supporting_Functions'));
env_setup();
if ~exist('R', 'var'), R = struct(); end
p = antenna_params();
P = project_paths();
D = compensator_designs(p);
H = D.hand;  S = D.spec;

fprintf('\n================ Q9a: Lag-lead design by hand ================\n');
% ---- Step 1: uncompensated system at 25 % OS (from Q8)
[K8, sp8] = find_zeta_gain(p, S.zeta);
Kv8 = p.c*K8/(p.a*p.am);
fprintf('Step 1  uncompensated (25%% OS): K = %.3f, poles %.3f +/- j%.3f, Ts = %.2f s, Kv = %.3f\n', ...
        K8, real(sp8), imag(sp8), 4/abs(real(sp8)), Kv8);

% ---- Step 2: desired dominant poles
fprintf('Step 2  zeta = %.4f, sigma = 4/Ts = %.2f, wd = sigma*tan(acos(zeta)) = %.4f, wn = %.4f\n', ...
        S.zeta, S.sigma, S.wd, S.wn);
fprintf('        desired poles s_d = %.2f +/- j%.4f\n', real(S.sd), imag(S.sd));
fprintf('        required improvement: speed x%.2f, Kv x%.2f -> lag-lead compensator\n', ...
        S.sigma/abs(real(sp8)), S.Kv/Kv8);

% ---- Step 3: angle contributions at s_d
a0 = (angle(S.sd))*180/pi;  a1 = (angle(S.sd + p.am))*180/pi;  a2 = (angle(S.sd + p.a))*180/pi;
fprintf('Step 3  pole angles at s_d: from 0: %.3f deg, from -%.2f: %.3f deg, from -%g: %.3f deg\n', ...
        a0, p.am, a1, p.a, a2);
fprintf('        sum = %.3f deg -> the lead network must add %.3f deg\n', a0 + a1 + a2, a0 + a1 + a2 - 180);

% ---- Step 4: lead compensator
fprintf('Step 4  lead zero at -%.2f (cancels motor pole); lead pole angle = 180 - (%.3f + %.3f) = %.3f deg\n', ...
        H.zc, a0, a2, H.theta_p*180/pi);
fprintf('        lead pole: pc = sigma + wd/tan(theta_p) = %.4f\n', H.pc);
fprintf('        gain from magnitude condition: K = |s_d||s_d+%.4f||s_d+%g|/%.4f = %.4f\n', H.pc, p.a, p.c, H.K);
fprintf('        Kv after lead = c K/(a pc) = %.4f\n', H.Kv_lead);

% ---- Step 5: lag compensator
fprintf('Step 5  Kv ratio needed = %.1f/%.4f = %.4f\n', S.Kv, H.Kv_lead, H.ratio);
fprintf('        lag zero at -%.2f, lag pole at -%.5f\n', H.zl, H.pl);
lagAng = (angle(S.sd + H.zl) - angle(S.sd + H.pl))*180/pi;
lagMag = abs(S.sd + H.zl)/abs(S.sd + H.pl);
fprintf('        lag effect at s_d: angle %.3f deg, magnitude %.4f (small)\n', lagAng, lagMag);
fprintf('Result  Gc(s) = %.3f (s+%.2f)(s+%.2f) / ((s+%.4f)(s+%.5f))\n', H.K, H.zc, H.zl, H.pc, H.pl);

% ---- Step 6: check by simulation (full model)
t  = (0:0.0005:15)';
rh = loop_responses(p, H.C, t, 1);
fprintf('Check   closed-loop poles: %s\n', mat2str(rh.poles.', 4));
fprintf('        OS = %.2f %%, Tp = %.3f s, Ts = %.3f s, Tr = %.3f s, Kv = %.3f\n', ...
        rh.m.OS, rh.m.Tp, rh.m.Ts, rh.m.Tr, rh.Kv);

R.Q9a = struct('K8', K8, 'Kv8', Kv8, 'spec', S, 'design', rmfield(H, 'C'), ...
               'angles', [a0 a1 a2], 'lagAng', lagAng, 'lagMag', lagMag, ...
               'metrics', rh.m, 'Kv', rh.Kv, 'poles', rh.poles);
