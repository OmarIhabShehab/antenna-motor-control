function [A, B, C, D] = phase_variable_ss(num, den)
%PHASE_VARIABLE_SS  Phase-variable state-space form of a transfer function.
%   [A,B,C,D] = phase_variable_ss(num, den) for
%       G(s) = (b_n s^n + ... + b_1 s + b_0)/(s^n + a_(n-1) s^(n-1) + ... + a_0)
%   with states x1 = y_hat, x2 = dx1/dt, ..., xn = d^(n-1)x1/dt^(n-1)
%   (Nise, Ch. 3). A is the companion matrix with the last row
%   [-a_0 -a_1 ... -a_(n-1)], B = [0 ... 0 1]', and C holds the numerator
%   coefficients in ascending powers of s.

num = num(:).';  den = den(:).';
num = num/den(1);  den = den/den(1);          % make the denominator monic
n   = numel(den) - 1;
num = [zeros(1, n + 1 - numel(num)) num];     % pad numerator to length n+1

A = [zeros(n-1, 1) eye(n-1); -fliplr(den(2:end))];
B = [zeros(n-1, 1); 1];
D = num(1);                                   % direct term (zero if strictly proper)
C = fliplr(num(2:end) - D*den(2:end));        % ascending powers: [b0 b1 ... b_(n-1)]
A(A == 0) = 0;  C(C == 0) = 0;               % remove negative zeros (display only)
end
