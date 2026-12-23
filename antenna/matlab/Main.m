%% MAIN - CIE 318 Project 2026: Antenna azimuth position control system
% Runs all project calculations in order (Questions 2 to 9), saves every
% figure to results/plots, writes the full numerical log to
% results/data/results_log.txt and stores all results in
% results/data/all_results.mat.
% If Simulink is installed, it also builds the Simulink models and compares
% them with the MATLAB results (simulink).
%
% Usage: open MATLAB in the folder matlab and type  Main
% Works in MATLAB (Control System Toolbox) and in GNU Octave (control pkg).

clc; close all;
mainDir = fileparts(mfilename('fullpath'));
addpath(mainDir);
addpath(fullfile(mainDir, 'Supporting_Functions'));
env_setup();
P = project_paths();

logFile = fullfile(P.perf, 'results_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile);
fprintf('CIE 318 Project 2026 - Antenna azimuth position control system\n');
if exist('OCTAVE_VERSION', 'builtin')
    fprintf('Run with GNU Octave %s on %s\n', OCTAVE_VERSION, datestr(now));
else
    fprintf('Run with MATLAB %s on %s\n', version, datestr(now));
end

R = struct();
Q2_subsystem_tfs;      close all;
Q3_state_space;        close all;
Q4_open_loop;          close all;
Q5_closed_loop;        close all;
Q6_stability;          close all;
Q7_steady_state;       close all;
Q8_root_locus;         close all;
Q9a_hand_design;       close all;
Q9b_sisotool_design;   % sisotool window (MATLAB only) stays open
Q9c_closed_loop_sim;

save(fullfile(P.perf, 'all_results.mat'), 'R');
fprintf('\nAll results saved to %s\n', fullfile(P.perf, 'all_results.mat'));

% ---- Simulink part (MATLAB with Simulink only)
hasSimulink = ~exist('OCTAVE_VERSION', 'builtin') && ~isempty(ver('simulink')) && license('test', 'Simulink');
if hasSimulink
    addpath(P.simulink);
    build_simulink_models;
    run_simulink_validation;
else
    fprintf('\nSimulink is not available in this environment: Simulink part skipped.\n');
end
diary off;
