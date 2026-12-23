function D = get_run(P, cmd, name)
%GET_RUN  Run a hardware experiment, or simulate it in demo mode.
%   Real mode : runs speed_lab.ino through run_experiment (data/<name>.mat).
%   Demo mode : simulates a made-up motor (data/demo/<name>.mat) so the
%               whole chain can be tested without hardware.
if ~P.demo
    D = run_experiment(P, cmd, name);
    return
end
true_motor = struct('K', 1.30, 'taus', [0.16 0.012], 'dz', 25, 'quant', true, 'noise', 2);
rng(1);
D = arduino_sim(P, cmd, true_motor);
d = fullfile(P.data, 'demo'); if ~exist(d,'dir'), mkdir(d); end
save(fullfile(d, [name '.mat']), 'D');
fprintf('   [demo] simulated run saved: data/demo/%s.mat\n', name);
end
