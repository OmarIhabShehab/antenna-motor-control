function P = bonus_params()
%BONUS_PARAMS  All settings of the bonus experiment in one place.
%   Edit the values marked  <-- before the lab.

% --- serial link to the Arduino -------------------------------------
P.port    = "COM5";      % <-- Arduino COM port
P.baud    = 115200;

% --- sampling ---------------------------------------------------------
P.Ts      = 0.01;        % sample period [s]. Lab 4 uses 0.1 s, but our motor has
                         % tau ~ 0.05 s when driven, so 0.1 s (or even 0.02 s) adds too
                         % much delay for a loop that must be faster than the open loop.

% --- motor and encoder (GA25-370) ------------------------------------
P.PPR     = 11;          % encoder pulses per motor-shaft rev (one channel)
P.edges   = 4;           % x4 decoding in the sketch (both edges of A and B)
P.gear    = 44.3;        % gear ratio N, measured 29-Nov-2026: 1749.8 motor revs / 39.5
                         % output turns in 30 s at PWM 100 (label: 130 rpm at 12 V)
P.CPR     = P.PPR * P.edges * P.gear;   % counts per output-shaft rev
P.encSign = -1;          % forward rotation counts down on our motor (found in step 1)
P.pwmMax  = 255;         % rated voltage (12 V) applied directly = PWM 255

% --- open-loop square-wave test (lab sheet: period 150, width 80 samples of 0.1 s)
P.olPeriod = 15;         % [s]
P.olHigh   = 8;          % [s]
P.olCycles = 2;

% --- low-pass filter  G(s) = 1/(T s + 1) -----------------------------
P.Tf_list = [0.02 0.05 0.1 0.2 0.4 0.8];   % values compared in step 3
P.Tf      = 0;           % filter inside the PI loop: none. With tau_c ~ 0.03 s even
                         % T = 0.02 s gave 27 % overshoot in simulation (step 5).

% --- PI requirements (bonus sheet) -----------------------------------
P.tsRatio  = 0.8;        % closed-loop Ts = 0.8 x open-loop Ts
P.refRatio = 0.7;        % square-wave reference = 70 % of open-loop max speed
P.sqPeriod = 6;          % reference square-wave period [s]
P.sqHigh   = 3;          % reference high time [s]
P.sqCycles = 3;

% --- folders ----------------------------------------------------------
here    = fileparts(mfilename('fullpath'));
P.root  = fileparts(here);
P.data  = fullfile(P.root, 'data');
P.res   = fullfile(P.root, 'results');
P.demo  = false;         % true -> use synthetic data (no hardware)
end
