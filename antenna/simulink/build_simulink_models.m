%% BUILD_SIMULINK_MODELS - creates the Simulink models of the project
% Creates and saves two models in this folder:
%   Antenna_OL_Velocity.slx : open-loop velocity model (Question 4e)
%       vp step -> K1/(s+a) -> Km/(s+am) -> Kg -> omega_o
%   Antenna_CL_Model.slx    : closed-loop position model (Questions 5-9)
%       theta_i -> Kpot -> (+) -> Gc(s) -> K1/(s+a) -> Km/(s+am) -> 1/s -> Kg -> theta_o
%                           (-) <-------------- Kfb <-----------------------------|
% The blocks use workspace variable names (Kpot, Kfb, K1, a, Km, am, Kg,
% numC, denC, theta_ref, Vstep), so the same model is used for every
% question: only numC/denC change (numC = K, denC = 1 for a pure gain).
% Requirements: MATLAB with Simulink (R2017a or newer).

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'matlab', 'Supporting_Functions'));

% Default values so that the models can be opened and run directly
p = antenna_params();
D = compensator_designs(p);
[numC, denC] = tfdata(D.refined.C, 'v');
Kpot = p.Kpot;  Kfb = p.Kfb;  K1 = p.K1;  a = p.a;  Km = p.Km;  am = p.am;  Kg = p.Kg;
theta_ref = 1;  Vstep = 1;
vars = {'Kpot', 'Kfb', 'K1', 'a', 'Km', 'am', 'Kg', 'numC', 'denC', 'theta_ref', 'Vstep'};
for k = 1:numel(vars)
    assignin('base', vars{k}, eval(vars{k}));
end

%% ======================= Model 1: open loop =======================
mdl = 'Antenna_OL_Velocity';
if bdIsLoaded(mdl), close_system(mdl, 0); end
file1 = fullfile(here, [mdl '.slx']);
if exist(file1, 'file'), delete(file1); end
new_system(mdl);

add_block('simulink/Sources/Step', [mdl '/Vp step'], 'Time', '0', 'Before', '0', ...
          'After', 'Vstep', 'Position', [40 95 70 125]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Power amplifier'], ...
          'Numerator', 'K1', 'Denominator', '[1 a]', 'Position', [120 85 210 135]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor velocity'], ...
          'Numerator', 'Km', 'Denominator', '[1 am]', 'Position', [260 85 350 135]);
add_block('simulink/Math Operations/Gain', [mdl '/Gear Kg'], 'Gain', 'Kg', ...
          'Position', [400 95 440 125]);
add_block('simulink/Sinks/To Workspace', [mdl '/omega_o log'], 'VariableName', 'omega_o_sl', ...
          'SaveFormat', 'Structure With Time', 'Position', [510 95 590 125]);
add_block('simulink/Sinks/Scope', [mdl '/Scope omega_o'], 'Position', [510 160 540 190]);

add_line(mdl, 'Vp step/1', 'Power amplifier/1', 'autorouting', 'on');
add_line(mdl, 'Power amplifier/1', 'Motor velocity/1', 'autorouting', 'on');
add_line(mdl, 'Motor velocity/1', 'Gear Kg/1', 'autorouting', 'on');
add_line(mdl, 'Gear Kg/1', 'omega_o log/1', 'autorouting', 'on');
add_line(mdl, 'Gear Kg/1', 'Scope omega_o/1', 'autorouting', 'on');

set_param(mdl, 'StopTime', '5', 'Solver', 'ode45', 'RelTol', '1e-6', ...
          'AbsTol', '1e-8', 'MaxStep', '1e-3');
save_system(mdl, file1);
close_system(mdl, 0);
fprintf('Saved %s\n', file1);

%% ======================= Model 2: closed loop =======================
mdl = 'Antenna_CL_Model';
if bdIsLoaded(mdl), close_system(mdl, 0); end
file2 = fullfile(here, [mdl '.slx']);
if exist(file2, 'file'), delete(file2); end
new_system(mdl);

add_block('simulink/Sources/Step', [mdl '/Set point theta_i'], 'Time', '0', 'Before', '0', ...
          'After', 'theta_ref', 'Position', [30 95 60 125]);
add_block('simulink/Math Operations/Gain', [mdl '/Input pot Kpot'], 'Gain', 'Kpot', ...
          'Position', [100 95 140 125]);
add_block('simulink/Math Operations/Sum', [mdl '/Error detector'], 'Inputs', '|+-', ...
          'IconShape', 'round', 'Position', [180 100 200 120]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Compensator Gc'], ...
          'Numerator', 'numC', 'Denominator', 'denC', 'Position', [240 85 340 135]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Power amplifier'], ...
          'Numerator', 'K1', 'Denominator', '[1 a]', 'Position', [400 85 480 135]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor velocity'], ...
          'Numerator', 'Km', 'Denominator', '[1 am]', 'Position', [530 85 610 135]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrator'], ...
          'InitialCondition', '0', 'Position', [650 95 680 125]);
add_block('simulink/Math Operations/Gain', [mdl '/Gear Kg'], 'Gain', 'Kg', ...
          'Position', [720 95 760 125]);
add_block('simulink/Math Operations/Gain', [mdl '/Feedback pot Kfb'], 'Gain', 'Kfb', ...
          'Orientation', 'left', 'Position', [450 200 490 230]);

add_block('simulink/Sinks/To Workspace', [mdl '/theta_i log'], 'VariableName', 'theta_i_sl', ...
          'SaveFormat', 'Structure With Time', 'Position', [100 20 180 50]);
add_block('simulink/Sinks/To Workspace', [mdl '/u log'], 'VariableName', 'u_sl', ...
          'SaveFormat', 'Structure With Time', 'Position', [400 20 480 50]);
add_block('simulink/Sinks/To Workspace', [mdl '/ea log'], 'VariableName', 'ea_sl', ...
          'SaveFormat', 'Structure With Time', 'Position', [530 20 610 50]);
add_block('simulink/Sinks/To Workspace', [mdl '/theta_o log'], 'VariableName', 'theta_o_sl', ...
          'SaveFormat', 'Structure With Time', 'Position', [820 95 900 125]);
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', '2', ...
          'Position', [820 160 825 200]);
add_block('simulink/Sinks/Scope', [mdl '/Scope set point and output'], ...
          'Position', [870 165 900 195]);

add_line(mdl, 'Set point theta_i/1', 'Input pot Kpot/1', 'autorouting', 'on');
add_line(mdl, 'Set point theta_i/1', 'theta_i log/1', 'autorouting', 'on');
add_line(mdl, 'Set point theta_i/1', 'Mux/1', 'autorouting', 'on');
add_line(mdl, 'Input pot Kpot/1', 'Error detector/1', 'autorouting', 'on');
add_line(mdl, 'Error detector/1', 'Compensator Gc/1', 'autorouting', 'on');
add_line(mdl, 'Compensator Gc/1', 'Power amplifier/1', 'autorouting', 'on');
add_line(mdl, 'Compensator Gc/1', 'u log/1', 'autorouting', 'on');
add_line(mdl, 'Power amplifier/1', 'Motor velocity/1', 'autorouting', 'on');
add_line(mdl, 'Power amplifier/1', 'ea log/1', 'autorouting', 'on');
add_line(mdl, 'Motor velocity/1', 'Integrator/1', 'autorouting', 'on');
add_line(mdl, 'Integrator/1', 'Gear Kg/1', 'autorouting', 'on');
add_line(mdl, 'Gear Kg/1', 'theta_o log/1', 'autorouting', 'on');
add_line(mdl, 'Gear Kg/1', 'Mux/2', 'autorouting', 'on');
add_line(mdl, 'Gear Kg/1', 'Feedback pot Kfb/1', 'autorouting', 'on');
add_line(mdl, 'Feedback pot Kfb/1', 'Error detector/2', 'autorouting', 'on');
add_line(mdl, 'Mux/1', 'Scope set point and output/1', 'autorouting', 'on');

set_param(mdl, 'StopTime', '6', 'Solver', 'ode45', 'RelTol', '1e-6', ...
          'AbsTol', '1e-8', 'MaxStep', '1e-3');
save_system(mdl, file2);
close_system(mdl, 0);
fprintf('Saved %s\n', file2);
