function D = load_run(P, name)
%LOAD_RUN  Load a saved run from data/ (or data/demo in demo mode).
d = P.data; if P.demo, d = fullfile(P.data, 'demo'); end
f = fullfile(d, [name '.mat']);
if ~isfile(f)
    error('Missing %s - run the step that records "%s" first.', f, name);
end
S = load(f); D = S.D;
end
