function M = step6_pi_hardware(P, refRatio, tsRatio, variant)
%STEP6_PI_HARDWARE  Run the PI controller on the motor with a square-wave reference.
%   variant 'A', 'Ab' or 'C' (see pi_variant.m). Default: 'C', reference =
%   70 % of the open-loop max speed, Ts_cl = 0.8 Ts_ol.
%   Example (used by step 7):  step6_pi_hardware(P, 0.5, 0.8, 'C')
if nargin < 1, P = bonus_params(); end
if nargin < 2 || isempty(refRatio), refRatio = P.refRatio; end
if nargin < 3 || isempty(tsRatio),  tsRatio  = P.tsRatio;  end
if nargin < 4 || isempty(variant),  variant  = 'C'; end
S = load(res_file(P, 'sysid_models.mat')); S = S.S;
name = sprintf('pi%s_ref%02d_ts%02d', variant, round(100*refRatio), round(100*tsRatio));
fprintf('\n===== Step 6: PI on hardware (variant %s, ref %.0f %%, Ts ratio %.2f) =====\n', variant, 100*refRatio, tsRatio);
cmd = pi_variant(P, S, refRatio, tsRatio, variant);
D = get_run(P, cmd, name);
M = hw_metrics(P, D, tsRatio*S.Ts_ol);
M.Kp = cmd.Kp; M.Ki = cmd.Ki; M.ref = cmd.hi; M.name = name;
fprintf('   Kp = %.4f, Ki = %.3f, ref = %.1f rpm, feedforward %.1f PWM\n', cmd.Kp, cmd.Ki, cmd.hi, cmd.uffHi);
fprintf('   measured: Ts = %.3f s (target %.3f s), OS = %.2f %%, ess = %.2f %%, PWM at 255 for %.1f %% of the time\n', ...
    M.Ts, M.target, M.OS, M.ess, M.sat);
plot_pi_run(P, D, M, sprintf('variant %s, ref %.0f %% of \\omega_{max}', variant, 100*refRatio), name);
end
