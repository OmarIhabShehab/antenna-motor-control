function save_png(fig, P, name)
%SAVE_PNG  Save a figure to results/ (or results/demo when P.demo is true).
d = P.res; if P.demo, d = fullfile(P.res, 'demo'); end
if ~exist(d,'dir'), mkdir(d); end
if exist('theme', 'file'), theme(fig, 'light'); end   % R2025a+ may default to dark
ax = findall(fig, 'Type', 'axes');
for k = 1:numel(ax), ax(k).Toolbar.Visible = 'off'; end % no axes toolbar in the PNG
exportgraphics(fig, fullfile(d, [name '.png']), 'Resolution', 200);
fprintf('   figure saved: %s.png\n', name);
end
