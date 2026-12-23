function f = new_fig()
%NEW_FIG  Creates a white figure. The figure is hidden when Octave runs
%   without a display (batch mode), otherwise it is visible.

vis = 'on';
if exist('OCTAVE_VERSION', 'builtin') && isempty(getenv('DISPLAY'))
    vis = 'off';
end
f = figure('Color', 'w', 'Visible', vis);
if ~exist('OCTAVE_VERSION', 'builtin') && exist('theme', 'file')
    theme(f, 'light');         % MATLAB R2025a+ may default to a dark theme
end
end
