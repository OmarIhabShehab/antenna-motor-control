function check_results(part)
%CHECK_RESULTS  Run the project and compare it with the numbers in the reports.
%   check_results            both parts
%   check_results antenna    antenna design and its Simulink models
%   check_results motor      motor analysis from the recorded runs
%   Stops with an error if any number is off by more than its tolerance.
if nargin < 1, part = 'both'; end
root = fileparts(fileparts(mfilename('fullpath')));
old = pwd; back = onCleanup(@() cd(old));
n = 0;

if ~strcmp(part, 'motor')
    R = run_antenna(fullfile(root, 'antenna', 'matlab'));
    fprintf('\n--- antenna against Antenna_Report.pdf\n');
    near('open-loop constant c',      R.Q2.c,                       76.39,  0.005);
    near('gain for 10 % overshoot',   R.Q5.K10,                     3.077,  0.0005);
    near('largest stable gain',       R.Q6.Kmax,                    440.2,  0.05);
    near('gain for 10 % ramp error',  R.Q7.K7,                      29.06,  0.005);
    near('gain for 25 % overshoot',   R.Q8.K8,                      6.404,  0.0005);
    near('Ts before compensation',    R.Q8.metrics.Ts,              4.66,   0.005);
    near('final overshoot [%]',       R.Q9b.metrics_refined.OS,     22.7,   0.05);
    near('final settling time [s]',   R.Q9b.metrics_refined.Ts,     1.77,   0.005);
    near('final Kv [1/s]',            R.Q9b.Kv_refined,             20.05,  0.005);
    near('phase margin [deg]',        R.Q9b.PM_refined,             46.0,   0.05);
    near('gain margin [dB]',          R.Q9b.GM_refined_dB,          29.5,   0.05);
    near('peak control signal [V]',   R.Q9c.umax,                   133.7,  0.05);
    log = fileread(fullfile(root, 'antenna', 'results', 'validation', 'simulink_validation.txt'));
    d = str2double(regexp(log, 'theta_o Simulink - MATLAB\| = (\S+)', 'tokens', 'once'));
    near('Simulink - MATLAB [rad]',   d,                            0,      1e-5);
end

if ~strcmp(part, 'antenna')
    cd(fullfile(root, 'motor', 'matlab'));
    T = Replay_Recorded(false);
    S = load(fullfile(root, 'motor', 'results', 'sysid_models.mat')); S = S.S;
    fprintf('\n--- motor against Motor_Report.pdf\n');
    near('model gain K',              S.K,                          0.4439, 0.00005);
    near('time constant [s]',         S.tau,                        0.0401, 0.00005);
    near('fastest speed [rpm]',       S.wmax_meas,                  113.3,  0.05);
    Ts = [0.230 0.195 0.297 0.225 0.116 0.100 0.127 0.070 0.083];   % Table 6
    OS = [10.4 13.0 5.8 8.0 3.3 2.7 2.3 3.1 3.2];
    for i = 1:9
        near(char(T.run(i) + " Ts [s]"), T.Ts(i), Ts(i), 0.0006);
        near(char(T.run(i) + " OS [%]"), T.OS(i), OS(i), 0.06);
    end
    each = [0.23 0.24 0.22; 0.21 0.10 0.13];                       % README, every step at 70 %
    near('plain PI, step times [s]',  norm(T.Ts_each(1,:) - each(1,:)), 0, 0.003);
    near('final PI, step times [s]',  norm(T.Ts_each(5,:) - each(2,:)), 0, 0.003);
end
fprintf('\n%d numbers match the reports.\n', n);

    function near(name, got, want, tol)
        fprintf('   %-26s %10.4f   report %8.4f\n', name, got, want);
        assert(abs(got - want) <= tol, '%s: got %g, the report has %g', name, got, want);
        n = n + 1;
    end
end

function R = run_antenna(folder)
cd(folder);
R = struct();
Main;
end
