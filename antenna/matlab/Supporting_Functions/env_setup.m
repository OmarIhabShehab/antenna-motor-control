function env_setup()
%ENV_SETUP  Prepares MATLAB or GNU Octave for the project scripts.
%   Loads the Octave control package (Octave only) and sets plot defaults
%   so that all figures have the same style.

if exist('OCTAVE_VERSION', 'builtin')
    pkg load control
    graphics_toolkit('gnuplot');
    set(0, 'defaultaxesfontname', 'DejaVu Sans');
    set(0, 'defaulttextfontname', 'DejaVu Sans');
end
set(0, 'defaultaxesfontsize', 10);
set(0, 'defaultlinelinewidth', 1.4);
set(0, 'defaultaxesxgrid', 'on');
set(0, 'defaultaxesygrid', 'on');
set(0, 'defaultfigurecolor', 'w');
end
