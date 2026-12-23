function step3_filter_study(P)
%STEP3_FILTER_STUDY  Raw speed vs. filtered speed for several filter time constants T.
if nargin < 1, P = bonus_params(); end
fprintf('\n===== Step 3: low-pass filter study =====\n');
D = load_run(P, 'openloop_square');
k0 = find(D.u > 0, 1); kE = k0 - 1 + find(D.u(k0:end) == 0, 1) - 1;
hiIdx = (kE - round(0.3*(kE - k0))):kE;          % last 30 % of the first high window (steady)

fig = figure('Color','w','Position',[100 100 950 650]);
nT = numel(P.Tf_list);
fprintf('   T [s]   G(z)                                  noise std [rpm]   63%% rise [s]\n');
F = zeros(nT, 6);                     % T, b0, b1, a1, noise std, 63 % rise
for i = 1:nT
    T = P.Tf_list(i);
    [yf, Gz] = lp_filter(D.rpm, T, P.Ts);
    [b, a] = tfdata(Gz, 'v');
    fin = mean(yf(hiIdx));
    k63 = find(yf(k0:end) >= 0.63*fin, 1);
    fprintf('   %4.2f   (%.3f z + %.3f)/(z - %.3f)        %8.2f        %6.3f\n', ...
        T, b(1), b(2), -a(2), std(yf(hiIdx)), (k63-1)*P.Ts);
    F(i,:) = [T, b(1), b(2), -a(2), std(yf(hiIdx)), (k63-1)*P.Ts];
    subplot(nT, 1, i);
    plot(D.t, D.rpm, 'Color', [0 0.45 0.74]); hold on
    plot(D.t, yf, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.4); grid on
    ylabel('rpm'); title(sprintf('T = %.2f s', T));
    if i == 1, legend('\omega (raw)', '\omega_f (filtered)', 'Location', 'east'); end
end
xlabel('time [s]');
fprintf('   raw speed noise std = %.2f rpm\n', std(D.rpm(hiIdx)));
rawStd = std(D.rpm(hiIdx)); k63 = find(D.rpm(k0:end) >= 0.63*mean(D.rpm(hiIdx)), 1);
rawRise = (k63-1)*P.Ts;
save(res_file(P, 'filter_table.mat'), 'F', 'rawStd', 'rawRise');
save_png(fig, P, 'step3_filter_study');
end
