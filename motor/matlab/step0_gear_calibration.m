function N = step0_gear_calibration(P)
%STEP0_GEAR_CALIBRATION  Measure the gear ratio N (only if it is not on the motor label).
%   Put a tape mark on the output shaft. The motor runs slowly for 30 s;
%   count the output-shaft turns, then type the number.
%   N = counts / (PPR * 4 * turns). Put the result in bonus_params.m (P.gear).
if nargin < 1, P = bonus_params(); end
if P.demo, N = P.gear; fprintf('[demo] gear calibration skipped (N = %g)\n', N); return; end
cmd = struct('mode','O','hi',90,'lo',90,'period',1,'high',1,'dir',1,'dur',30);
D = run_experiment(P, cmd, 'gear_calibration');
turns = input('How many output-shaft turns did you count? ');
N = abs(D.count(end)) / (P.PPR * P.edges * turns);
fprintf('Total counts = %d  ->  gear ratio N = %.2f\n', abs(D.count(end)), N);
fprintf('Set  P.gear = %.1f  in bonus_params.m\n', N);
end
