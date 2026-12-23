function T = Replay_Recorded(withSimulink)
%REPLAY_RECORDED  Recompute every motor result from the recorded runs.
%   No Arduino needed. Reads data/*.mat, repeats the analysis of steps 2b,
%   3, 4, 4b, 5 and 7 (simulation) and measures the nine PI runs again.
%   T : table of the PI runs. Ts and OS are the averages in the report (Table 6);
%       Ts_each and OS_each list every step of the run (see each_step.m).
%   Replay_Recorded(true) also builds and runs simulink/Bonus_PI_Sim.slx.
if nargin < 1, withSimulink = false; end
P = bonus_params();

fprintf('\n===== Step 2b: static speed-PWM map (recorded) =====\n');
f = dir(fullfile(P.data, 'map_pwm*.mat'));
M.pwm = zeros(1, numel(f)); M.rpm = M.pwm;
for i = 1:numel(f)
    D = load_run(P, f(i).name(1:end-4));
    M.pwm(i) = str2double(f(i).name(8:10));
    M.rpm(i) = mean(D.rpm(D.t > 0.8));              % same window as step 2b
    fprintf('   PWM %3d -> %6.1f rpm\n', M.pwm(i), M.rpm(i));
end
save(res_file(P, 'static_map.mat'), 'M');

step3_filter_study(P);
step4_system_id(P);
step4b_oppoint_id(P);
step5_pi_design(P);
if withSimulink, build_pi_simulink(P); end
step7_sweep(P, false);

fprintf('\n===== Step 6: PI runs on the motor (recorded) =====\n');
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
run = ["piA_ref70_ts80";"piA_ref50_ts80";"piA_ref90_ts80";"piAb_ref70_ts80"; ...
       "piC_ref70_ts80";"piC_ref50_ts80";"piC_ref90_ts80";"piC_ref70_ts50";"piC_ref70_ts30"];
target = zeros(9,1); Ts = target; OS = target; ess = target; Ts_each = zeros(9,3); OS_each = Ts_each;
for i = 1:9
    rho = str2double(extractAfter(run(i), "_ts"))/100;
    D = load_run(P, char(run(i)));
    m = hw_metrics(P, D, rho*S.Ts_ol);
    [Ts_each(i,:), OS_each(i,:)] = each_step(P, D);
    target(i) = m.target; Ts(i) = m.Ts; OS(i) = m.OS; ess(i) = abs(m.ess);
end
T = table(run, target, Ts, OS, ess, Ts_each, OS_each);
disp(T);
end
