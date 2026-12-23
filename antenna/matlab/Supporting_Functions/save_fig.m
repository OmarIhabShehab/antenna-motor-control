function save_fig(f, name, folder, sizeIn)
%SAVE_FIG  Saves a figure as a 200 dpi PNG file.
%   save_fig(f, name, folder)          default size 6.4 x 3.9 inch
%   save_fig(f, name, folder, [w h])   size in inches

if nargin < 4 || isempty(sizeIn)
    sizeIn = [6.4 3.9];
end
set(f, 'PaperUnits', 'inches', 'PaperPosition', [0 0 sizeIn(1) sizeIn(2)]);
if ~exist(folder, 'dir')
    mkdir(folder);
end
file = fullfile(folder, [name '.png']);
if exist('OCTAVE_VERSION', 'builtin')
    print(f, '-dpngcairo', '-r200', file);
else
    if exist('theme', 'file'), theme(f, 'light'); end      % no dark theme in the report
    ax = findall(f, 'Type', 'axes');
    for k = 1:numel(ax), ax(k).Toolbar.Visible = 'off'; end % no axes toolbar in the PNG
    print(f, '-dpng', '-r200', file);
end
fprintf('   figure saved: %s\n', file);
end
