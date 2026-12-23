function out = build_pi_simulink(P)
%BUILD_PI_SIMULINK  Build and run Bonus_PI_Sim.slx: the discrete PI speed loop
%   on the motor model (no hardware needed), with the step 5 gains (variant A).
%   Blocks: square-wave reference -> Discrete PID (PI, backward Euler,
%   output limits 0..255 with clamping anti-windup) -> 1-D lookup table
%   (measured static speed-PWM curve) -> ZOH lag 1/(tau s + 1)
%   -> Tustin low-pass filter -> feedback.
%   The hardware version is the same diagram with the motor block replaced
%   by the Arduino PWM (pin 9) and Encoder (pins 2, 3) blocks, see README.
if nargin < 1, P = bonus_params(); end
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
C = load(res_file(P, 'pi_design.mat'));    C = C.C;
mdl = 'Bonus_PI_Sim';
here = fileparts(mfilename('fullpath'));
simDir = fullfile(P.root, 'simulink'); if ~exist(simDir,'dir'), mkdir(simDir); end
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
Ts = P.Ts;
pm = plant_model(P, S);
d = C;                                  % PI gains of step 5 (variant A: PWM 0..255)
if ~isfield(pm, 'map'), pm.map = [0 255; 0 255*S.K]; end
Gd = c2d(tf(1, [pm.taus(1) 1]), Ts, 'zoh');  [gn, gd] = tfdata(Gd, 'v');
[~, Fz] = lp_filter(0, max(P.Tf, 1e-6), Ts); [fn, fd] = tfdata(Fz, 'v');
period = round(P.sqPeriod/Ts); width = round(P.sqHigh/Ts);

add_block('simulink/Sources/Pulse Generator', [mdl '/Reference'], 'PulseType', 'Sample based', ...
    'Amplitude', num2str(C.ref), 'Period', num2str(period), 'PulseWidth', num2str(width), ...
    'SampleTime', num2str(Ts), 'Position', [30 80 80 120]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum'], 'Inputs', '+-', 'Position', [130 90 150 110]);
add_block('simulink/Discrete/Discrete PID Controller', [mdl '/PI'], 'Controller', 'PI', ...
    'P', num2str(d.Kp, 10), 'I', num2str(d.Ki, 10), 'IntegratorMethod', 'Backward Euler', ...
    'SampleTime', num2str(Ts), 'LimitOutput', 'on', 'UpperSaturationLimit', '255', ...
    'LowerSaturationLimit', '0', 'AntiWindupMode', 'clamping', 'Position', [190 80 260 120]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [mdl '/Static map'], ...
    'Table', mat2str(pm.map(2,:), 8), 'BreakpointsForDimension1', mat2str(pm.map(1,:), 8), ...
    'Position', [290 140 340 170]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Motor (ZOH model)'], ...
    'Numerator', mat2str(gn, 10), 'Denominator', mat2str(gd, 10), 'SampleTime', num2str(Ts), ...
    'Position', [310 80 400 120]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Filter G(z)'], ...
    'Numerator', mat2str(fn, 10), 'Denominator', mat2str(fd, 10), 'SampleTime', num2str(Ts), ...
    'Position', [310 170 400 210], 'Orientation', 'left');
add_block('simulink/Sinks/To Workspace', [mdl '/ref'], 'VariableName', 'ref', 'SaveFormat', 'Array', 'Position', [130 20 190 40]);
add_block('simulink/Sinks/To Workspace', [mdl '/u'],   'VariableName', 'u',   'SaveFormat', 'Array', 'Position', [300 20 360 40]);
add_block('simulink/Sinks/To Workspace', [mdl '/rpm'], 'VariableName', 'rpm', 'SaveFormat', 'Array', 'Position', [470 90 530 110]);
add_block('simulink/Sinks/To Workspace', [mdl '/rpmf'],'VariableName', 'rpmf','SaveFormat', 'Array', 'Position', [470 180 530 200]);
add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'NumInputPorts', '3', 'Position', [470 240 510 300]);

add_line(mdl, 'Reference/1', 'Sum/1');
add_line(mdl, 'Sum/1', 'PI/1');
add_line(mdl, 'PI/1', 'Static map/1');
add_line(mdl, 'Static map/1', 'Motor (ZOH model)/1');
add_line(mdl, 'Motor (ZOH model)/1', 'Filter G(z)/1');
add_line(mdl, 'Filter G(z)/1', 'Sum/2');
add_line(mdl, 'Reference/1', 'ref/1');
add_line(mdl, 'PI/1', 'u/1');
add_line(mdl, 'Motor (ZOH model)/1', 'rpm/1');
add_line(mdl, 'Filter G(z)/1', 'rpmf/1');
add_line(mdl, 'Reference/1', 'Scope/1');
add_line(mdl, 'Motor (ZOH model)/1', 'Scope/2');
add_line(mdl, 'PI/1', 'Scope/3');

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', num2str(Ts), ...
    'StopTime', num2str(P.sqCycles*P.sqPeriod), 'ReturnWorkspaceOutputs', 'on');
f = fullfile(simDir, [mdl '.slx']);
save_system(mdl, f);
so = sim(mdl);
close_system(mdl, 0);
t = (0:numel(so.rpm)-1)'*Ts;
out.t = t; out.ref = so.ref(:); out.u = so.u(:); out.rpm = so.rpm(:); out.rpmf = so.rpmf(:);
m = edge_metrics(t, out.rpm, out.ref);
save(res_file(P, 'simulink_metrics.mat'), 'm');
fprintf('   Simulink model saved to Simulink/%s.slx\n', mdl);
fprintf('   Simulink: Ts = %.3f s, OS = %.2f %%, ess = %.2f %% (target Ts %.3f s)\n', m.Ts, m.OS, m.ess, C.Ts_target);

fig = figure('Color','w','Position',[100 100 950 450]);
stairs(t, out.ref, 'k--', 'LineWidth', 1.2); hold on
plot(t, out.rpm, 'LineWidth', 1.4); plot(t, out.rpmf, 'LineWidth', 1.1);
grid on; xlabel('time [s]'); ylabel('speed [rpm]');
legend('reference', '\omega (model)', '\omega_f (filtered)', 'Location', 'best');
title('Simulink: discrete PI loop (Discrete PID block, backward Euler)');
save_png(fig, P, 'step5_simulink_pi');
end
