%MAIN_BONUS  CIE 318 bonus - PI speed control of a DC motor.
%
%   DEMO = true  : no hardware. A made-up motor is simulated so every step
%                  can be checked. Results go to data/demo and results/demo.
%   DEMO = false : real lab. Upload arduino/speed_lab/speed_lab.ino first,
%                  close the Arduino Serial Monitor, check bonus_params.m.
%
%   The steps can also be run one at a time, e.g.  step4_system_id
clear; close all; clc
DEMO = false;

P = bonus_params();
P.demo = DEMO;
diary(res_file(P, 'bonus_log.txt')); diary on
fprintf('CIE 318 bonus - DC motor PI speed control   %s   (demo = %d)\n', datetime, DEMO);

if ~DEMO
    % step0_gear_calibration(P);   % only if the gear ratio is unknown
end
step1_direction_test(P);   % hardware: forward / reverse
step2_openloop_record(P);  % hardware: open-loop square wave 0/255
step2b_static_map(P);      % hardware: steady speed for constant PWM levels
step2c_oppoint_record(P);  % hardware: small steps around the 70 % point
step3_filter_study(P);     % offline : raw vs filtered speed, several T
step4_system_id(P);        % offline : models of order 1, 2, 3 (0/255 data)
step4b_oppoint_id(P);      % offline : first-order model at the operating point
step5_pi_design(P);        % offline : designs A and B, C(z), simulation
try
    build_pi_simulink(P);  % offline : Simulink model of the PI loop
catch err
    fprintf('   Simulink step skipped: %s\n', err.message);
end
step6_pi_hardware(P, [], [], 'A');      % hardware: PWM 0..255, 70 % square wave
step6_pi_hardware(P, 0.5, [], 'A');
step6_pi_hardware(P, 0.9, [], 'A');
step6_pi_hardware(P, [], [], 'Ab');     % hardware: + reverse-drive braking
step6_pi_hardware(P, [], [], 'C');      % hardware: + feedforward, conditional integration
step7_sweep(P, true);      % sim + hardware: other setpoints and Ts targets
if ~DEMO, step8_simulink_hw(P,true); end % hardware: Lab 4 Simulink models, Connected IO (needs the Arduino support package)

diary off
fprintf('\nDone. Figures and tables are in %s\n', fileparts(res_file(P, 'x')));

