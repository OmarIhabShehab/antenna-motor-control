function D = run_experiment(P, cmd, name)
%RUN_EXPERIMENT  Send one command to speed_lab.ino, log the data, save it.
%   cmd fields: mode ('O' or 'P'), hi, lo, period, high, dir, dur (seconds),
%               and for 'P': Kp, Ki, Tf.
%   The data is saved to data/<name>.mat and returned as struct D.

if ~isfield(cmd,'Kp'), cmd.Kp = 0; cmd.Ki = 0; cmd.Tf = 0; end
if ~isfield(cmd,'bip'), cmd.bip = 0; end         % 1: PI output may be negative (reverse drive)
if ~isfield(cmd,'uffHi'), cmd.uffHi = 0; cmd.uffLo = 0; end   % feedforward PWM
if ~isfield(cmd,'iband'), cmd.iband = 0; end     % conditional-integration band [rpm]
line = sprintf('%c,%.3f,%.3f,%d,%d,%d,%d,%d,%.6f,%.6f,%.3f,%.4f,%d,%d,%.2f,%.2f,%.3f', cmd.mode, ...
    cmd.hi, cmd.lo, round(1000*cmd.period), round(1000*cmd.high), cmd.dir, ...
    round(1000*cmd.dur), round(1000*P.Ts), cmd.Kp, cmd.Ki, P.CPR, cmd.Tf, cmd.bip, P.encSign, ...
    cmd.uffHi, cmd.uffLo, cmd.iband);

s = serialport(P.port, P.baud, "Timeout", 5);
cleanup = onCleanup(@() delete(s));
configureTerminator(s, "LF");
pause(2.5);                         % the UNO resets when the port opens
flush(s);
writeline(s, line);
fprintf('Running "%s" for %.1f s ...\n', name, cmd.dur);

rows = zeros(ceil(cmd.dur/P.Ts)+50, 5); n = 0;
while true
    txt = strtrim(readline(s));
    if txt == "END", break; end
    if txt == "ERR", error('Arduino rejected the command: %s', line); end
    if txt == "FAULT"
        error(['Encoder fault: PWM was high but no counts for 0.5 s, motor stopped. ' ...
               'Check the encoder wires (blue 5V, black GND, yellow pin 2, green pin 3).']);
    end
    v = sscanf(txt, '%f,%f,%f,%f,%f');
    if numel(v) == 5, n = n + 1; rows(n,:) = v.'; end
end
rows = rows(1:n,:);

D.t     = rows(:,1)/1000;
D.ref   = rows(:,2);
D.u     = rows(:,3);
D.count = P.encSign * rows(:,4);
D.yf    = rows(:,5);                                  % filtered speed (PI mode)
D.rpm   = [0; diff(D.count)] * 60 / (P.CPR * P.Ts);   % raw output-shaft speed
D.cmd   = cmd; D.line = line; D.P = P; D.date = datetime;

if ~exist(P.data,'dir'), mkdir(P.data); end
save(fullfile(P.data, [name '.mat']), 'D');
fprintf('Saved %d samples to data/%s.mat\n', n, name);
end
