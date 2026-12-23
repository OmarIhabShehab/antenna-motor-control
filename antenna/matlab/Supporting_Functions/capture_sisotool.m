function capture_sisotool(waitSec)
%CAPTURE_SISOTOOL  Open sisotool with the final Q9b compensator and save a
%   screenshot of the screen to results/plots/Q9b_sisotool_screen.png.
%   Must run in the MATLAB desktop (not -batch), e.g.
%       matlab -r "capture_sisotool; exit"
if nargin < 1, waitSec = 25; end
thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
p = antenna_params(); D = compensator_designs(p); P = project_paths();
sisotool({'rlocus', 'bode'}, p.Gloop, D.refined.C);
pause(waitSec); drawnow;
robot = java.awt.Robot;
sz = java.awt.Toolkit.getDefaultToolkit.getScreenSize;
img = robot.createScreenCapture(java.awt.Rectangle(0, 0, sz.width, sz.height));
w = img.getWidth; h = img.getHeight;
px = img.getRGB(0, 0, w, h, [], 0, w);                     % ARGB int32, row by row
b = reshape(typecast(int32(px(:)), 'uint8'), 4, w, h);     % [B G R A] per pixel
rgb = permute(b([3 2 1], :, :), [3 2 1]);                  % h x w x 3
f = fullfile(P.plots, 'Q9b_sisotool_screen.png');
imwrite(rgb, f);
fprintf('screenshot saved: %s (%d x %d)\n', f, w, h);
end
