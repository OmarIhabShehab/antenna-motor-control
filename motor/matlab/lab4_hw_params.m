function V = lab4_hw_params(P)
%LAB4_HW_PARAMS  Parameters of the Connected IO Simulink models, written to
%   the base workspace (the models read them by name).
%   Ts = 0.1 s (as in Lab 4): in Connected IO every I/O block exchanges a
%   message with the board over USB in each step. At 0.02 s one step took
%   about 0.12 s, so the model fell behind real time.
if nargin < 1, P = bonus_params(); end
here = fileparts(mfilename('fullpath')); addpath(here);
V.Ts      = 0.2;              % at 0.1 s one step still took ~0.12 s (measured)
V.CPR     = P.CPR;           % counts per output-shaft rev (x4 decoding)
V.encSign = P.encSign;
V.Tf      = 0.4;              % display filter, Lab 4 example: G(z) = (0.111z+0.111)/(z-0.778)
Gz = c2d(tf(1, [V.Tf 1]), V.Ts, 'tustin'); [V.filtNum, V.filtDen] = tfdata(Gz, 'v');
V.olPeriodN = round(P.olPeriod/V.Ts); V.olWidthN = round(P.olHigh/V.Ts);
V.piPeriodN = round(P.sqPeriod/V.Ts); V.piWidthN = round(P.sqHigh/V.Ts);
V.Tstop   = 2*P.olPeriod;
f = res_file(P, 'sysid_models.mat');
if isfile(f)
    S = load(f); S = S.S;
    [V.KpSketch, V.KiSketch] = pi_gains(S, P.tsRatio, 'large');   % T = 0.01 s design
    % With T = 0.2 s = 5 tau the motor settles within one sample, so the
    % pole-zero cancellation gains (Kp K = 1.25) oscillate. Gains chosen by
    % simulation on the motor model at T = 0.2 s (see report):
    V.Kp = 0.05; V.Ki = 1;
    V.refHi = P.refRatio*S.wmax_meas;
    M = load(res_file(P, 'static_map.mat')); M = M.M; [r, ix] = unique(M.rpm);
    V.uffHi = interp1(r, M.pwm(ix), V.refHi);
else
    V.Kp = 1; V.Ki = 10; V.refHi = 50; V.uffHi = 0;
end
fn = fieldnames(V);
for k = 1:numel(fn), assignin('base', fn{k}, V.(fn{k})); end
end
