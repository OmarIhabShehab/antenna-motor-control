function [Kp, Ki, G] = pi_gains(S, tsRatio, which)
%PI_GAINS  PI gains by pole-zero cancellation for a target Ts = tsRatio*Ts_ol.
%   Ts_ol = 4*S.tau is the open-loop settling time at rated voltage (step 2),
%   so the closed-loop time constant is tau_c = tsRatio*S.tau for both models.
%   which = 'large' : model from the 0/255 square wave   G = S.K/(S.tau s + 1)
%   which = 'op'    : model around the operating point   G = K_op/(tau_op s + 1)
%   Kp = tau_m/(K_m tau_c),  Ki = Kp/tau_m
if nargin < 3, which = 'op'; end
tau_c = tsRatio*S.tau;
if strcmp(which, 'op'), Km = S.op.K; tm = S.op.tau; else, Km = S.K; tm = S.tau; end
Kp = tm/(Km*tau_c); Ki = Kp/tm;
G = tf(Km, [tm 1]);
end
