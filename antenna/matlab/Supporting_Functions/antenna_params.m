function p = antenna_params()
%ANTENNA_PARAMS  Parameters of the antenna azimuth position control system.
%   p = antenna_params() returns a structure with the given project data
%   (CIE 318 Project 2026, table on page 1) and the derived subsystem
%   parameters. All values are in SI (MKS) units.
%
%   Block diagram (Fig. 2-b):
%   theta_i -> Kpot -> (+) -> K -> K1/(s+a) -> Km/(s(s+am)) -> Kg -> theta_o
%                       ^-------------- Kpot <-----------------------|

% ---------------- Given data ----------------
p.V   = 10;     % potentiometer supply voltage (+V and -V)      [V]
p.n   = 1;      % number of potentiometer turns                 [-]
p.K1  = 150;    % power amplifier gain constant                 [V/(V s)]
p.a   = 150;    % power amplifier pole                          [rad/s]
p.Ra  = 5;      % armature resistance                           [ohm]
p.Ja  = 0.05;   % armature inertia                              [kg m^2]
p.Da  = 0.05;   % armature viscous damping                      [N m s/rad]
p.Kb  = 1;      % back-emf constant                             [V s/rad]
p.Kt  = 1;      % motor torque constant                         [N m/A]
p.N1  = 50;     % motor-side gear teeth                         [-]
p.N2  = 250;    % load-side gear teeth                          [-]
p.N3  = 250;    % feedback-potentiometer gear teeth             [-]
p.JL  = 5;      % load (antenna) inertia                        [kg m^2]
p.DL  = 3;      % load viscous damping                          [N m s/rad]

% ---------------- Derived parameters ----------------
p.Kpot = p.V/(p.n*pi);              % potentiometer gain: 2V volts over 2*pi*n rad [V/rad]
p.Kfb  = p.Kpot*p.N2/p.N3;          % feedback pot gain (pot shaft geared to load by N2/N3)
p.Kg   = p.N1/p.N2;                 % gear ratio theta_o/theta_m
p.Jm   = p.Ja + p.JL*p.Kg^2;        % total inertia reflected to motor shaft [kg m^2]
p.Dm   = p.Da + p.DL*p.Kg^2;        % total damping reflected to motor shaft [N m s/rad]
p.Km   = p.Kt/(p.Ra*p.Jm);          % motor gain                               [rad/(V s^2)]
p.am   = (p.Dm + p.Kt*p.Kb/p.Ra)/p.Jm;  % motor pole                          [rad/s]

% Open-loop gain coefficient: G(s) = c*K / ( s (s+am) (s+a) )
p.c    = p.Kpot*p.K1*p.Km*p.Kg;
% Coefficient of the simplified model (power amplifier replaced by unit gain):
% G2(s) = c2*K / ( s (s+am) )
p.c2   = p.Kpot*p.Km*p.Kg;

% ---------------- Transfer functions ----------------
s = tf('s');
p.Ga = p.K1/(s + p.a);              % power amplifier  Ea(s)/Vp(s)
p.Gm = p.Km/(s*(s + p.am));         % motor and load   Theta_m(s)/Ea(s)
p.P  = p.Ga*p.Gm*p.Kg;              % plant            Theta_o(s)/Vp(s)
p.Gloop = p.Kpot*p.P;               % plant seen by the controller (unity feedback form)
end
