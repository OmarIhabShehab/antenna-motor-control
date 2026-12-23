function D = run_lab4_hw(P, which, Tstop)
%RUN_LAB4_HW  Run Lab4_OpenLoop_HW or Lab4_PI_HW on the motor in Connected IO
%   mode (same as Hardware tab > Run with IO) and save the logged signals to
%   data/simulink_<which>.mat in the same format as run_experiment.
%   which = 'OpenLoop' or 'PI'.
if nargin < 1, P = bonus_params(); end
V = lab4_hw_params(P);
if nargin >= 3, assignin('base', 'Tstop', Tstop); V.Tstop = Tstop; end
m = ['Lab4_' which '_HW'];
f = fullfile(P.root, 'simulink', [m '.slx']);
load_system(f);
if nargin >= 3, set_param(m, 'StopTime', num2str(Tstop)); end   % PreLoadFcn resets Tstop
cs = getActiveConfigSet(m);
% Workaround: on a new connection the IO client checks the server info twice
% (IOClient.m, lines 68 and 75) and with our Uno the second request times
% out ("Unable to receive data"). Right after the server is flashed this
% check is skipped, so the baud rate is alternated between runs, which makes
% every run rebuild/flash the IO server (about 1 min) and then connect.
bf = fullfile(P.data, 'cio_last_baud.txt'); last = '57600';
if isfile(bf), last = strtrim(fileread(bf)); end
if strcmp(last, '57600'), baud = '115200'; else, baud = '57600'; end
codertarget.data.setParameterValue(cs, 'HostBoardConnection.ConnectedIO_baud', baud);
fid = fopen(bf, 'w'); fprintf(fid, '%s', baud); fclose(fid);
fprintf('   Connected IO baud %s (alternated to force an IO server update)\n', baud);
codertarget.data.setIOBlocksMode(cs, 'connected');
configset.internal.setParam(cs, 'ConnectedIO', 'on', 'Apply', 'off');   % = Run with IO
vars = {'count','rpm','rpm1','u','ref','wall'};
evalin('base', ['clear ' strjoin(vars, ' ')]);
logf = fullfile(tempdir, ['diag_' m '.txt']); if isfile(logf), delete(logf); end
sldiagviewer.diary(logf);
fprintf('Running %s with Connected IO for %.0f s ...\n', m, V.Tstop);
t0 = tic; set_param(m, 'SimulationCommand', 'start');
while ~strcmp(get_param(m, 'SimulationStatus'), 'stopped')
    pause(0.2);
    if toc(t0) > V.Tstop + 300, set_param(m, 'SimulationCommand', 'stop'); end
end
sldiagviewer.diary('off');
configset.internal.setParam(cs, 'ConnectedIO', 'off', 'Apply', 'off');
close_system(m, 0);
txt = fileread(logf);
if contains(txt, 'Error'), error('Simulink run failed:\n%s', txt); end
g = @(n) evalin('base', n);
D.count = g('count'); D.count = D.count(:);
D.rpm   = g('rpm');   D.rpm   = D.rpm(:);
D.rpm1  = g('rpm1');  D.rpm1  = D.rpm1(:);
D.u     = g('u');     D.u     = D.u(:);
n = numel(D.rpm);
D.t = (0:n-1)'*V.Ts;
if strcmp(which, 'PI'), D.ref = g('ref'); D.ref = D.ref(:); else, D.ref = D.u; end
w = g('wall'); w = w(:) - w(1);                        % wall-clock time of each step
D.twall = w;
D.dtwall = [V.Ts; diff(w)];
D.rpmReal = [0; diff(D.count)]*V.encSign*60/V.CPR ./ max(D.dtwall, 1e-3);   % speed with the real step time
D.yf = D.rpm1; D.V = V; D.P = P; D.wall = toc(t0); D.source = 'Simulink Connected IO';
fprintf('   real step time: mean %.3f s, min %.3f s, max %.3f s (nominal %.3f s)\n', ...
    mean(D.dtwall(2:end)), min(D.dtwall(2:end)), max(D.dtwall(2:end)), V.Ts);
save(fullfile(P.data, ['simulink_' which '.mat']), 'D');
fprintf('   %d samples (%.1f s simulated) in %.1f s wall time, saved data/simulink_%s.mat\n', n, D.t(end), D.wall, which);
end
