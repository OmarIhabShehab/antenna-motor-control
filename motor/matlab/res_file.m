function f = res_file(P, name)
%RES_FILE  Path of a result file in results/ (or results/demo).
d = P.res; if P.demo, d = fullfile(P.res, 'demo'); end
if ~exist(d,'dir'), mkdir(d); end
f = fullfile(d, name);
end
