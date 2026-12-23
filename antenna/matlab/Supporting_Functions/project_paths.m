function P = project_paths()
%PROJECT_PATHS  Absolute paths of the project folders.
%   The paths are found from the location of this file, so the project
%   folder can be copied anywhere.

here     = fileparts(mfilename('fullpath'));   % .../matlab/Supporting_Functions
P.matlab = fileparts(here);                    % .../matlab
P.root   = fileparts(P.matlab);                % project root
P.funcs  = here;
P.simulink = fullfile(P.root, 'simulink');
P.plots  = fullfile(P.root, 'results', 'plots');
P.perf   = fullfile(P.root, 'results', 'data');
P.valid  = fullfile(P.root, 'results', 'validation');

folders = {P.plots, P.perf, P.valid};
for k = 1:numel(folders)
    if ~exist(folders{k}, 'dir')
        mkdir(folders{k});
    end
end
end
