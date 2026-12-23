%% RUN_SIMULINK_VALIDATION - runs the Simulink models and compares them
% with the MATLAB (Control System Toolbox) results.
%   1) Open-loop model, 1 V step  -> compared with Q4 step response
%   2) Closed-loop model, final lag-lead design, 1 rad step -> compared
%      with Q9c (output theta_o and control signal vp)
%   3) Closed-loop model, uncompensated gain K for 25 % OS (Q8)
% Results: results/validation/simulink_validation.txt and .png
% Requirements: MATLAB with Simulink and Control System Toolbox.

here = fileparts(mfilename('fullpath'));
addpath(here);
addpath(fullfile(here, '..', 'matlab', 'Supporting_Functions'));
env_setup();
P = project_paths();
p = antenna_params();
D = compensator_designs(p);
s = tf('s');

if ~exist(fullfile(here, 'Antenna_OL_Velocity.slx'), 'file') || ...
   ~exist(fullfile(here, 'Antenna_CL_Model.slx'), 'file')
    build_simulink_models;
end

logFile = fullfile(P.valid, 'simulink_validation.txt');
fid = fopen(logFile, 'w');
say = @(varargin) fprintf_both(fid, varargin{:});
say('Simulink validation run on %s, MATLAB %s\n\n', datestr(now), version);

common = {'Kpot', p.Kpot; 'Kfb', p.Kfb; 'K1', p.K1; 'a', p.a; 'Km', p.Km; ...
          'am', p.am; 'Kg', p.Kg; 'theta_ref', 1; 'Vstep', 1};

%% 1) open loop
in = Simulink.SimulationInput('Antenna_OL_Velocity');
for k = 1:size(common, 1)
    in = in.setVariable(common{k, 1}, common{k, 2});
end
out = sim(in);
w   = out.get('omega_o_sl');
tq  = (0:0.001:5)';
w_sl  = resample_log(w, tq);
w_ref = step(p.K1*p.Km*p.Kg/((s + p.a)*(s + p.am)), tq);
say('Open loop (Q4e): max |Simulink - MATLAB| = %.3e rad/s (final %.5f vs %.5f)\n', ...
    max(abs(w_sl - w_ref)), w_sl(end), w_ref(end));

%% 2) and 3) closed loop
cases = {'Final lag-lead design (Q9b/c)', D.refined.C; ...
         'Uncompensated K for 25% OS (Q8)', find_zeta_gain(p, D.spec.zeta)*tf(1, 1)};
tq = (0:0.0005:6)';
f = new_fig();
for c = 1:size(cases, 1)
    [numC, denC] = tfdata(cases{c, 2}, 'v');
    if numel(denC) == 1
        % pure gain: written as K(s+1)/(s+1) so the Transfer Fcn block is first order
        numC = numC*[1 1];  denC = denC*[1 1];
    end
    in = Simulink.SimulationInput('Antenna_CL_Model');
    for k = 1:size(common, 1)
        in = in.setVariable(common{k, 1}, common{k, 2});
    end
    in = in.setVariable('numC', numC);
    in = in.setVariable('denC', denC);
    out = sim(in);
    yo = out.get('theta_o_sl');  uo = out.get('u_sl');
    y_sl = resample_log(yo, tq);
    u_sl = resample_log(uo, tq);
    r = loop_responses(p, cases{c, 2}, tq, 1);
    m_sl = step_metrics(tq, y_sl, 1);
    say('%s:\n', cases{c, 1});
    say('   max |theta_o Simulink - MATLAB| = %.3e rad\n', max(abs(y_sl - r.y)));
    say('   max |vp Simulink - MATLAB|      = %.3e V (after t = 1 ms)\n', ...
        max(abs(u_sl(tq > 1e-3) - r.u(tq > 1e-3))));
    say('   Simulink: OS = %.2f %%, Tp = %.3f s, Ts = %.3f s\n', m_sl.OS, m_sl.Tp, m_sl.Ts);
    say('   MATLAB  : OS = %.2f %%, Tp = %.3f s, Ts = %.3f s\n\n', r.m.OS, r.m.Tp, r.m.Ts);
    subplot(2, 1, c);
    plot(tq, r.y, 'b-', tq, y_sl, 'r--');
    ylabel('\theta_o (rad)'); title(cases{c, 1});
    legend('MATLAB (lsim/step)', 'Simulink model', 'Location', 'southeast');
end
xlabel('Time (s)');
save_fig(f, 'simulink_vs_matlab', P.valid, [6.4 5.2]);
fclose(fid);
fprintf('Validation log: %s\n', logFile);

function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

function y = resample_log(sig, tq)
% To Workspace data (Structure With Time) on the time grid tq.
% Repeated time stamps (logged at the step instant) are removed first.
[tu, iu] = unique(sig.time(:), 'last');
v = sig.signals.values(:);
y = interp1(tu, v(iu), tq);
end
