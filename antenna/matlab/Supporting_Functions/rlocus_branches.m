function R = rlocus_branches(num, den, Kvec)
%RLOCUS_BRANCHES  Closed-loop poles of 1 + K*num(s)/den(s) = 0 for a gain vector.
%   R = rlocus_branches(num, den, Kvec) returns an n-by-numel(Kvec) matrix.
%   Each row is one branch of the root locus. The roots are matched to the
%   previous gain by nearest distance, so each row can be plotted as a line.

num = num(:).';  den = den(:).';
n   = numel(den) - 1;
num = [zeros(1, numel(den) - numel(num)) num];
R    = zeros(n, numel(Kvec));
prev = roots(den);
for i = 1:numel(Kvec)
    r = roots(den + Kvec(i)*num);
    ord  = zeros(n, 1);
    used = false(n, 1);
    for j = 1:n
        d = abs(r - prev(j));
        d(used) = inf;
        [~, k] = min(d);
        ord(j)  = k;
        used(k) = true;
    end
    r = r(ord);
    R(:, i) = r;
    prev = r;
end
end
