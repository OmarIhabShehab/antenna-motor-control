function cmd = pi_variant(P, S, refRatio, tsRatio, variant)
%PI_VARIANT  Command for one PI test. The PI gains always come from the
%   first-order model of the 0/255 test by pole-zero cancellation
%   (Kp = 1/(rho K), Ki = Kp/tau, rho = Ts_cl/Ts_ol). The variants differ
%   only in how the PI output reaches the motor:
%   'A'  : PWM 0..255 (as in the sheet); at PWM 0 the motor coasts
%   'Ab' : output -255..255; u < 0 drives in reverse = active braking
%   'C'  : as 'Ab' + feedforward PWM from the measured static map
%          + conditional integration (|e| < 10 % of the reference)
[Kp, Ki] = pi_gains(S, tsRatio, 'large');
ref = refRatio*S.wmax_meas;
cmd = struct('mode','P','hi',ref,'lo',0,'period',P.sqPeriod,'high',P.sqHigh, ...
             'dir',1,'dur',P.sqCycles*P.sqPeriod,'Kp',Kp,'Ki',Ki,'Tf',P.Tf, ...
             'bip',0,'uffHi',0,'uffLo',0,'iband',0);
if any(strcmp(variant, {'Ab','C'})), cmd.bip = 1; end
if strcmp(variant, 'C')
    M = load(res_file(P, 'static_map.mat')); M = M.M;
    [r, ix] = unique(M.rpm);
    cmd.uffHi = interp1(r, M.pwm(ix), ref);
    cmd.iband = 0.1*ref;
end
end
