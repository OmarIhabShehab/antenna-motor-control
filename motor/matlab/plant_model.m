function m = plant_model(P, S)
%PLANT_MODEL  Simulation model of the real motor for arduino_sim:
%   measured static speed-PWM curve (step 2b) followed by a lag whose time
%   constant depends on what the bridge does:
%     speeding up, or reverse drive (braking) : tau     (0/255 rising edges, step 4)
%     slowing down with a forward PWM        : tau_op  (small steps, step 4b)
%     PWM = 0 (bridge off, coasting)         : tau_coast (falling edges, step 4)
%   Falls back to the linear first-order model if the map is missing.
m = struct('K', S.K, 'taus', S.tau);
f = res_file(P, 'static_map.mat');
if isfile(f)
    M = load(f); M = M.M;
    m.map = [0 M.pwm; 0 max(M.rpm, 0)];
end
if isfield(S, 'op'), m.tauDown = S.op.tau; end
if isfield(S, 'tauCoast') && ~isnan(S.tauCoast), m.tauCoast = S.tauCoast; end
end
