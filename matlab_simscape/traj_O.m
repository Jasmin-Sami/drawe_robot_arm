function p = traj_O(xb, y0, h, w, zDraw, zUp)
% Letter O: 4 points: top > left > bottom > right > back to top
% The first and last columns are the same spots as their neighbours, with the pen up.
x = xb - h*[   1    1  0.5    0  0.5    1    1];    % 0 = bottom of letter, 1 = top
y = y0 + w*[ 0.5  0.5    0  0.5    1  0.5  0.5];    % 0 = left edge,        1 = right edge
z = [zUp zDraw zDraw zDraw zDraw zDraw zUp];
p = [x; y; z];
end