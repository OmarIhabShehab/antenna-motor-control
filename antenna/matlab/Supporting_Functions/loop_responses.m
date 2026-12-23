function r = loop_responses(p, C, t, theta_ref)
%LOOP_RESPONSES  Closed-loop step response with a cascade controller C(s).
%   r = loop_responses(p, C, t, theta_ref) simulates the loop
%       theta_i -> Kpot -> (+) -> C(s) -> P(s) -> theta_o, feedback Kfb
%   for a step of size theta_ref (rad) and returns the time vector, output
%   theta_o, control signal u = vp (compensator output), armature voltage
%   ea, error voltage, closed-loop TFs, metrics and the velocity constant.

if nargin < 4, theta_ref = 1; end
t = t(:);
L   = p.Kpot*C*p.P;                       % loop gain (Kfb = Kpot here)
T   = minreal(feedback(L, 1), 1e-6);      % theta_o / theta_i
Tu  = minreal(p.Kpot*C/(1 + L), 1e-6);    % u / theta_i  (control signal vp)
Tea = minreal(p.Kpot*C*p.Ga/(1 + L), 1e-6); % ea / theta_i (armature voltage)

r.t   = t;
r.r   = theta_ref*ones(size(t));
r.y   = theta_ref*step(T, t);
r.u   = theta_ref*step(Tu, t);
r.ea  = theta_ref*step(Tea, t);
r.T   = T;  r.Tu = Tu;  r.L = L;
r.m   = step_metrics(t, r.y, theta_ref);
r.poles = pole(T);

% velocity error constant Kv = lim s->0 s*L(s)
% L(s) has one pole at the origin, so den(end) = 0 and Kv = num(end)/den(end-1)
[nL, dL] = tfdata(L, 'v');
r.Kv = nL(end)/dL(end-1);
end
