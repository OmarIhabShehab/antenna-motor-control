function build_lab4_hw_models(P)
%BUILD_LAB4_HW_MODELS  Simulink models that drive the real motor through the
%   Simulink Support Package for Arduino Hardware in Connected IO mode
%   (Lab 4 set-up). Creates in motor/simulink:
%     Lab4_OpenLoop_HW.slx : Lab 4 diagram - pulse generator -> PWM pin 9,
%                            pins 8/7 = 1/0, encoder (pins 2, 3) ->
%                            difference / Ts / CPR * 60 -> rpm, filter G(z)
%     Lab4_PI_HW.slx       : same measurement chain + PI controller
%                            (variant C of the report) in a MATLAB Function
%                            block that also sets IN1/IN2 for braking.
%   Parameters are put in the base workspace by lab4_hw_params.
if nargin < 1, P = bonus_params(); end
V = lab4_hw_params(P);
simDir = fullfile(P.root, 'simulink'); if ~exist(simDir, 'dir'), mkdir(simDir); end
load_system('arduinolib'); load_system('arduinosensorlib');

% ===================== open loop (Lab 4) =====================
m = 'Lab4_OpenLoop_HW'; newModel(m, V);
add_block('simulink/Sources/Pulse Generator', [m '/Pulse Generator'], 'PulseType', 'Sample based', ...
    'Amplitude', '1', 'Period', 'olPeriodN', 'PulseWidth', 'olWidthN', 'SampleTime', 'Ts', 'Position', [30 40 80 80]);
add_block('simulink/Math Operations/Gain', [m '/x255'], 'Gain', '255', 'Position', [120 45 160 75]);
add_block('arduinolib/PWM', [m '/ENA (pin 9)'], 'pinNumber', '9', 'Position', [210 40 290 80]);
addDirection(m, 'one', 'zero');
measurement(m, [m '/x255'], 'u');
add_line(m, 'Pulse Generator/1', 'x255/1');
add_line(m, 'x255/1', 'ENA (pin 9)/1');
Simulink.BlockDiagram.arrangeSystem(m); save_system(m, fullfile(simDir, [m '.slx'])); close_system(m, 0);

% ===================== PI loop (variant C) =====================
m = 'Lab4_PI_HW'; newModel(m, V);
add_block('simulink/Sources/Pulse Generator', [m '/Reference'], 'PulseType', 'Sample based', ...
    'Amplitude', 'refHi', 'Period', 'piPeriodN', 'PulseWidth', 'piWidthN', 'SampleTime', 'Ts', 'Position', [30 40 80 80]);
add_block('simulink/User-Defined Functions/MATLAB Function', [m '/PI controller'], 'Position', [160 30 300 130]);
sf = sfroot; ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', [m '/PI controller']);
ch.Script = piCode();
add_block('arduinolib/PWM', [m '/ENA (pin 9)'], 'pinNumber', '9', 'Position', [380 30 460 70]);
% IN1/IN2 are written only when the direction changes (enabled subsystem),
% so each step has as few USB messages as possible
sub = [m '/direction pins'];
add_block('simulink/Ports & Subsystems/Enabled Subsystem', sub, 'Position', [380 100 470 190]);
delete_line(sub, 'In1/1', 'Out1/1'); delete_block([sub '/Out1']);
add_block('simulink/Sources/In1', [sub '/in2'], 'Position', [40 120 70 134]);
add_block('arduinolib/Digital Output', [sub '/IN1 (pin 8)'], 'pinNumber', '8', 'Position', [150 40 230 80]);
add_block('arduinolib/Digital Output', [sub '/IN2 (pin 7)'], 'pinNumber', '7', 'Position', [150 110 230 150]);
add_line(sub, 'In1/1', 'IN1 (pin 8)/1'); add_line(sub, 'in2/1', 'IN2 (pin 7)/1');
add_line(m, 'Reference/1', 'PI controller/1');
add_line(m, 'PI controller/1', 'ENA (pin 9)/1');
add_line(m, 'PI controller/2', 'direction pins/1');
add_line(m, 'PI controller/3', 'direction pins/2');
add_line(m, 'PI controller/5', 'direction pins/Enable');
measurement(m, [m '/PI controller'], 'u', 4);
add_line(m, 'rpm gain/1', 'PI controller/2', 'autorouting', 'on');
add_block('simulink/Sinks/To Workspace', [m '/ref'], 'VariableName', 'ref', 'SaveFormat', 'Array', 'Position', [160 -40 220 -20]);
add_line(m, 'Reference/1', 'ref/1');
Simulink.BlockDiagram.arrangeSystem(m); save_system(m, fullfile(simDir, [m '.slx'])); close_system(m, 0);
fprintf('   Simulink HW models saved in %s\n', simDir);
end

% ---------------------------------------------------------------------
function newModel(m, V)
if bdIsLoaded(m), close_system(m, 0); end
new_system(m);
set_param(m, 'HardwareBoard', 'Arduino Uno');
cs = getActiveConfigSet(m);
codertarget.data.setParameterValue(cs, 'HostBoardConnection.ConnectedIO_port_source1', 'Automatically');
codertarget.data.setParameterValue(cs, 'HostBoardConnection.ConnectedIO_baud', '57600');   % 921600 (default) did not connect
set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'Ts', ...
    'StopTime', 'Tstop', 'EnablePacing', 'on', 'PacingRate', '1', 'ReturnWorkspaceOutputs', 'off');
set_param(m, 'PreLoadFcn', 'lab4_hw_params;');            % parameters on open
codertarget.data.setIOBlocksMode(cs, 'connected');
assert(V.Ts > 0);
end

function addDirection(m, a, b)
% constant direction: sample time inf -> the pins are written once at start
add_block('simulink/Sources/Constant', [m '/' a], 'Value', '1', 'SampleTime', 'inf', 'Position', [210 110 240 130]);
add_block('simulink/Sources/Constant', [m '/' b], 'Value', '0', 'SampleTime', 'inf', 'Position', [210 160 240 180]);
add_block('arduinolib/Digital Output', [m '/IN1 (pin 8)'], 'pinNumber', '8', 'Position', [290 100 370 140]);
add_block('arduinolib/Digital Output', [m '/IN2 (pin 7)'], 'pinNumber', '7', 'Position', [290 150 370 190]);
add_line(m, [a '/1'], 'IN1 (pin 8)/1'); add_line(m, [b '/1'], 'IN2 (pin 7)/1');
end

function measurement(m, uSrc, uName, uPort)
% encoder -> counts -> rpm (Lab 4 chain) + logging
if nargin < 4, uPort = 1; end
y0 = 260;
add_block('arduinosensorlib/Encoder', [m '/Encoder (pins 2, 3)'], 'InputA', '2', 'InputB', '3', ...
    'SampleTime', 'Ts', 'Position', [30 y0 110 y0+50]);
add_block('simulink/Signal Attributes/Data Type Conversion', [m '/double'], 'OutDataTypeStr', 'double', 'Position', [140 y0+10 180 y0+40]);
add_block('simulink/Discrete/Unit Delay', [m '/z^-1'], 'SampleTime', 'Ts', 'Position', [210 y0+60 240 y0+90]);
add_block('simulink/Math Operations/Sum', [m '/diff'], 'Inputs', '+-', 'Position', [270 y0+15 290 y0+35]);
add_block('simulink/Math Operations/Gain', [m '/divide by Ts'], 'Gain', '1/Ts', 'Position', [320 y0+10 370 y0+40]);
add_block('simulink/Math Operations/Gain', [m '/rpm gain'], 'Gain', 'encSign*60/CPR', 'Position', [400 y0+10 470 y0+40]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [m '/filter G(z)'], 'Numerator', 'filtNum', ...
    'Denominator', 'filtDen', 'SampleTime', 'Ts', 'Position', [510 y0+70 580 y0+100]);
add_line(m, 'Encoder (pins 2, 3)/1', 'double/1');
add_line(m, 'double/1', 'diff/1'); add_line(m, 'double/1', 'z^-1/1'); add_line(m, 'z^-1/1', 'diff/2');
add_line(m, 'diff/1', 'divide by Ts/1'); add_line(m, 'divide by Ts/1', 'rpm gain/1');
add_line(m, 'rpm gain/1', 'filter G(z)/1');
logs = {'double', 'count'; 'rpm gain', 'rpm'; 'filter G(z)', 'rpm1'};
for k = 1:3
    blk = [m '/log ' logs{k,2}];
    add_block('simulink/Sinks/To Workspace', blk, 'VariableName', logs{k,2}, 'SaveFormat', 'Array', ...
        'Position', [620 y0+40*k 680 y0+40*k+20]);
    add_line(m, [logs{k,1} '/1'], ['log ' logs{k,2} '/1']);
end
add_block('simulink/Sinks/To Workspace', [m '/log u'], 'VariableName', uName, 'SaveFormat', 'Array', 'Position', [620 y0-60 680 y0-40]);
[~, srcName] = fileparts(uSrc); add_line(m, sprintf('%s/%d', srcName, uPort), 'log u/1', 'autorouting', 'on');
% wall-clock time of each step (to check whether Connected IO keeps real time)
add_block('simulink/User-Defined Functions/MATLAB Function', [m '/wall clock'], 'Position', [210 y0+120 290 y0+160]);
sf = sfroot; ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', [m '/wall clock']);
ch.Script = sprintf(['function w = wallclock(c)\n%% seconds of the computer clock when this step runs\n' ...
    'coder.extrinsic(''now'');\nd = 0; d = now;\nw = d*86400 + 0*c;\n']);
add_line(m, 'double/1', 'wall clock/1');
add_block('simulink/Sinks/To Workspace', [m '/log wall'], 'VariableName', 'wall', 'SaveFormat', 'Array', 'Position', [620 y0+130 680 y0+150]);
add_line(m, 'wall clock/1', 'log wall/1');
add_block('simulink/Sinks/Scope', [m '/speed'], 'NumInputPorts', '2', 'Position', [620 y0+170 650 y0+210]);
add_line(m, 'rpm gain/1', 'speed/1'); add_line(m, 'filter G(z)/1', 'speed/2');
end

function s = piCode()
s = sprintf([ ...
'function [pwm, in1, in2, u, wr] = PI(r, y)\n' ...
'%% Discrete PI, same law as speed_lab.ino (variant C):\n' ...
'%% backward Euler integrator, feedforward from the static map,\n' ...
'%% conditional integration, output -255..255 (u < 0 = reverse drive = braking)\n' ...
'%% wr = 1 when IN1/IN2 must be written (first step or direction change)\n' ...
'persistent I lastIn1\n' ...
'if isempty(I), I = 0; lastIn1 = -1; end\n' ...
'Kp = %.6f; Ki = %.6f; T = %.4f; uffHi = %.3f; rHi = %.4f;\n' ...
'uff = 0; if r > 0.5*rHi, uff = uffHi; end\n' ...
'e = r - y;\n' ...
'if abs(e) < 0.1*max(r, 1e-6)\n' ...
'    I = min(max(I + T*e, (-255 - uff)/Ki), (255 - uff)/Ki);\n' ...
'end\n' ...
'u = min(max(uff + Kp*e + Ki*I, -255), 255);\n' ...
'if u >= 0, in1 = 1; in2 = 0; pwm = u; else, in1 = 0; in2 = 1; pwm = -u; end\n' ...
'wr = double(in1 ~= lastIn1); lastIn1 = in1;\n'], ...
    evalin('base', 'Kp'), evalin('base', 'Ki'), evalin('base', 'Ts'), evalin('base', 'uffHi'), evalin('base', 'refHi'));
end
