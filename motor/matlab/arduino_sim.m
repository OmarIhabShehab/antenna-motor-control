function D = arduino_sim(P, cmd, plant)
%ARDUINO_SIM  Simulate speed_lab.ino sample by sample on a motor model.
%   Same command struct as run_experiment, same output struct D.
%   plant.K     : steady-state gain [rpm per PWM count]
%   plant.taus  : time constants of the lags [s]  (1, 2 or 3 of them)
%   plant.dz    : dead zone in PWM counts (0 = none)
%   plant.quant : true -> integer encoder counts (quantisation noise)
%   plant.noise : extra encoder jitter in counts (std), only with quant
%   plant.map   : optional [PWM; rpm] static curve (used instead of K*u)
%   plant.tauCoast : optional time constant while PWM = 0 (motor coasting)
%   plant.tauDown  : optional time constant when a forward PWM asks for a
%                    lower speed (the PWM OFF slices do not brake)
%   The PI law, anti-windup and filter are written exactly as in the sketch,
%   so this is also the discrete closed-loop simulation used for the design.

if ~isfield(cmd,'Kp'), cmd.Kp = 0; cmd.Ki = 0; cmd.Tf = 0; end
if ~isfield(cmd,'bip'), cmd.bip = 0; end
uMin = 0; if cmd.bip, uMin = -255; end
if ~isfield(plant,'dz'), plant.dz = 0; end
if ~isfield(plant,'quant'), plant.quant = false; end
if ~isfield(plant,'noise'), plant.noise = 0; end      % encoder jitter [counts, std]
Ts = P.Ts; N = round(cmd.dur/Ts); sub = 20; h = Ts/sub;
tau = plant.taus(:); x = zeros(size(tau));          % lag states (rpm)

a = 0; b = 1;
if cmd.Tf > 0, a = (2*cmd.Tf - Ts)/(2*cmd.Tf + Ts); b = Ts/(2*cmd.Tf + Ts); end

t = (0:N-1)'*Ts; ref = zeros(N,1); u = ref; cnt = ref; yfL = ref;
pos = 0; cPrev = 0; I = 0; yf = 0; yPrev = 0; uk = 0;
for k = 1:N
    tk = t(k);
    if mod(tk + 1e-9, cmd.period) < cmd.high, r = cmd.hi; else, r = cmd.lo; end
    c = pos; if plant.quant, c = floor(pos + plant.noise*randn); end
    if cmd.mode == 'P'
        y = (c - cPrev)*60/(P.CPR*Ts); if ~cmd.bip, y = abs(y); end
        if cmd.Tf > 0, yf = a*yf + b*(y + yPrev); else, yf = y; end
        yPrev = y;
        e = r - yf;
        if isfield(cmd,'aw') && strcmp(cmd.aw, 'clamp')   % alternative (tested, not used):
            In = I + Ts*e; uk = cmd.Kp*e + cmd.Ki*In;     % stop integrating while
            if uk > 255,   uk = 255; if e < 0, I = In; end % saturated in the same
            elseif uk < 0, uk = 0;   if e > 0, I = In; end % direction as the error
            else,          I = In;
            end
        else                                               % used in speed_lab.ino:
            uff = 0; iband = 0;
            if isfield(cmd,'uffHi'), if r == cmd.hi, uff = cmd.uffHi; else, uff = cmd.uffLo; end, end
            if isfield(cmd,'iband'), iband = cmd.iband; end
            if iband <= 0 || abs(e) < iband                % conditional integration
                I = min(max(I + Ts*e, (uMin-uff)/cmd.Ki), (255-uff)/cmd.Ki);
            end
            uk = min(max(uff + cmd.Kp*e + cmd.Ki*I, uMin), 255);   % PWM limits
        end
    else
        uk = r;
    end
    cPrev = c;
    ref(k) = r; u(k) = uk; cnt(k) = c; yfL(k) = yf;
    ueff = round(abs(uk)); sg = sign(uk);             % analogWrite takes integers; u < 0 = reverse
    if ueff <= plant.dz, ueff = 0; end                % motor does not turn
    if isfield(plant,'map'), inSS = sg*interp1(plant.map(1,:), plant.map(2,:), ueff, 'linear', 'extrap');
    else, inSS = sg*plant.K*ueff; end                 % static speed for this PWM
    tauNow = tau;
    if ueff == 0 && isfield(plant,'tauCoast'), tauNow(1) = plant.tauCoast;          % coasting
    elseif sg > 0 && inSS < x(1) && isfield(plant,'tauDown'), tauNow(1) = plant.tauDown; % slowing down
    end                                               % with forward PWM: no braking in the OFF slices
    for j = 1:sub                                     % motor between samples
        in = inSS;
        for i = 1:numel(tauNow)
            if tauNow(i) <= h, x(i) = in;                % lag far faster than the step: static
            else, x(i) = x(i) + h*(in - x(i))/tauNow(i); end
            in = x(i);
        end
        pos = pos + h*x(end)*P.CPR/60;
    end
end
D.t = t; D.ref = ref; D.u = u; D.count = cnt; D.yf = yfL;
D.rpm = [0; diff(cnt)]*60/(P.CPR*Ts);
D.cmd = cmd; D.P = P; D.simulated = true;
end
