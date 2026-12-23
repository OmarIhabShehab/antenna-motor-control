function D = compensator_designs(p)
%COMPENSATOR_DESIGNS  Lag-lead cascade compensators of Question 9.
%   D = compensator_designs(p) returns
%     D.spec    : requirements (25 % OS, Ts = 2 s, Kv = 20) and target poles
%     D.hand    : design from hand calculations (Question 9a)
%     D.refined : design after root-locus tuning in sisotool (Question 9b)
%   Each design has the fields K, zc, pc, zl, pl and the transfer function
%   C(s) = K (s+zc)(s+zl) / ((s+pc)(s+pl)), placed in cascade after the
%   error detector (it replaces the preamplifier gain K).

s = tf('s');

% ---------------- Requirements ----------------
D.spec.OS = 25;  D.spec.Ts = 2;  D.spec.Kv = 20;
zeta  = zeta_from_OS(D.spec.OS);
sigma = 4/D.spec.Ts;                    % real part from Ts = 4/(zeta*wn)
wd    = sigma*tan(acos(zeta));          % imaginary part on the zeta line
sd    = -sigma + 1j*wd;                 % desired dominant pole (upper)
D.spec.zeta = zeta;  D.spec.sigma = sigma;  D.spec.wd = wd;
D.spec.wn = abs(sd);  D.spec.sd = sd;

% ---------------- Hand design (Question 9a) ----------------
% Lead part: zero cancels the motor pole at -am.
zc = p.am;
theta_p = pi - (angle(sd) + angle(sd + p.a));   % angle needed from the lead pole
pc = sigma + wd/tan(theta_p);                   % lead pole location
K  = abs(sd)*abs(sd + p.a)*abs(sd + pc)/p.c;    % magnitude condition at sd
Kv_lead = p.c*K/(p.a*pc);                       % Kv after lead (zc cancels am)
% Lag part: improve Kv by Kv_req/Kv_lead, zero close to the origin.
ratio = D.spec.Kv/Kv_lead;
zl = 0.1;
pl = zl/ratio;

D.hand.K = K;  D.hand.zc = zc;  D.hand.pc = pc;  D.hand.zl = zl;  D.hand.pl = pl;
D.hand.theta_p = theta_p;  D.hand.Kv_lead = Kv_lead;  D.hand.ratio = ratio;
D.hand.C = K*(s + zc)*(s + zl)/((s + pc)*(s + pl));

% ---------------- Refined design (Question 9b, sisotool) ----------------
% Starting from the hand design, the lead pole, lag zero/pole and gain were
% moved on the root locus until the step response met all requirements
% with a small margin (see Q9b_sisotool_design.m).
D.refined.K  = 42;
D.refined.zc = p.am;
D.refined.pc = 4.2;
D.refined.zl = 0.05;
D.refined.pl = 0.0127;
D.refined.C  = D.refined.K*(s + D.refined.zc)*(s + D.refined.zl)/ ...
               ((s + D.refined.pc)*(s + D.refined.pl));
end
