function T = step7_sweep(P, runHardware)
%STEP7_SWEEP  Different setpoints and settling-time targets (variant C).
%   Always simulates the full grid on the motor model (plant_model.m).
%   With runHardware = true it also runs a few cases on the motor.
if nargin < 1, P = bonus_params(); end
if nargin < 2, runHardware = P.demo; end
fprintf('\n===== Step 7: setpoint and settling-time sweep =====\n');
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
plant = plant_model(P, S);
variant = 'C';

refs = [0.3 0.5 0.7 0.9];  tss = [1.0 0.8 0.5 0.3];
rows = {};
fig = figure('Color','w','Position',[100 100 1000 650]);
for i = 1:numel(refs)
    for j = 1:numel(tss)
        cmd = pi_variant(P, S, refs(i), tss(j), variant); cmd.dur = P.sqPeriod; ref = cmd.hi;
        D = arduino_sim(P, cmd, plant);
        m = edge_metrics(D.t, D.rpm, D.ref);
        rows(end+1,:) = {100*refs(i), tss(j), tss(j)*S.Ts_ol, m.Ts, m.OS, max(D.u), ...
                         100*mean(D.u >= 254.5)}; %#ok<AGROW>
        if refs(i) == 0.7
            subplot(2,1,1); plot(D.t, D.rpm, 'LineWidth', 1.2, 'DisplayName', sprintf('Ts ratio %.2f', tss(j))); hold on
        end
        if tss(j) == 0.8
            subplot(2,1,2); plot(D.t, D.rpm/ref, 'LineWidth', 1.2, 'DisplayName', sprintf('ref %.0f %%', 100*refs(i))); hold on
        end
    end
end
subplot(2,1,1); grid on; ylabel('rpm'); legend('Location','eastoutside'); xlim([0 0.8]);
title('Simulation: 70 % reference, different settling-time targets');
subplot(2,1,2); grid on; ylabel('\omega / \omega_{ref}'); xlabel('time [s]'); legend('Location','eastoutside'); xlim([0 0.8]);
title('Simulation: Ts = 0.8 Ts_{ol}, different setpoints');
save_png(fig, P, 'step7_sweep_sim');

T = cell2table(rows, 'VariableNames', {'ref_pct','Ts_ratio','Ts_target','Ts_sim','OS_pct','u_max','sat_pct'});
disp(T);
writetable(T, res_file(P, 'step7_sweep_sim.csv'));

if runHardware
    cases = [0.5 0.8; 0.9 0.8; 0.7 0.5; 0.7 0.3];
    H = zeros(size(cases,1), 7);
    for k = 1:size(cases,1)
        m = step6_pi_hardware(P, cases(k,1), cases(k,2), variant);
        H(k,:) = [100*cases(k,1), cases(k,2), m.target, m.Ts, m.OS, m.ess, m.sat];
    end
    TH = array2table(H, 'VariableNames', {'ref_pct','Ts_ratio','Ts_target','Ts_meas','OS_pct','ess_pct','sat_pct'});
    disp(TH); writetable(TH, res_file(P, 'step7_sweep_hardware.csv'));
end
end
